/** @file Optional blocking buses for MCU+ SDK 10.01 SysConfig HLD.
 * Select each bus in xplt.config.h. Serialize transactions per handle. */
#include <gmp_core.h>

#if defined GMP_AM243X_ENABLE_MCSPI
#include <drivers/mcspi.h>

/* SysConfig owns these values. MCSPI_transfer() copies transferTimeout
 * from the open parameters, overwriting any per-transaction timeout. */
extern MCSPI_OpenParams gMcspiOpenParams[];

ec_gt gmp_hal_spi_bus_transfer(spi_halt bus, const byte_gt *tx, byte_gt *rx, size_gt length, time_gt timeout)
{
    MCSPI_Config *cfg = (MCSPI_Config *)bus;
    const MCSPI_OpenParams *params;
    MCSPI_Transaction txn;
    uint32_t index;
    int32_t status;

    if (!cfg || (!tx && !rx) || length == 0U || length > UINT16_MAX)
        return GMP_EC_INVALID_PARAM;
    for (index = 0; index < gMcspiConfigNum; ++index)
        if (MCSPI_getHandle(index) == bus)
            break;
    if (index == gMcspiConfigNum)
        return GMP_EC_NOT_READY;

    params = &gMcspiOpenParams[index];
    if (params->transferMode != MCSPI_TRANSFER_MODE_BLOCKING || cfg->attrs->operMode != MCSPI_OPER_MODE_POLLED)
        return GMP_EC_NOT_IMPL;
    if (!timeout)
        return GMP_EC_TIMEOUT;
    if (!params->transferTimeout || params->transferTimeout > gmp_am243x_timeout_ticks(timeout))
        return GMP_EC_INVALID_PARAM;

    /* Channel 0, 8-bit frames. Any software chip select is owned by the
     * device-level functions in peripheral_port.h. */
    MCSPI_Transaction_init(&txn);
    txn.txBuf = (void *)tx;
    txn.rxBuf = rx;
    txn.count = length;
    status = MCSPI_transfer(bus, &txn);
    if (status == SystemP_SUCCESS && txn.status == MCSPI_TRANSFER_COMPLETED)
        return GMP_EC_OK;
    if (txn.status == MCSPI_TRANSFER_TIMEOUT)
        return GMP_EC_TIMEOUT;
    return txn.status == MCSPI_TRANSFER_CANCELLED ? GMP_EC_BUSY : GMP_EC_GENERAL_ERROR;
}

ec_gt gmp_hal_spi_bus_write(spi_halt bus, const byte_gt *tx, size_gt length, time_gt timeout)
{
    return gmp_hal_spi_bus_transfer(bus, tx, NULL, length, timeout);
}

ec_gt gmp_hal_spi_bus_read(spi_halt bus, byte_gt *rx, size_gt length, time_gt timeout)
{
    return gmp_hal_spi_bus_transfer(bus, NULL, rx, length, timeout);
}
#endif

#if defined GMP_AM243X_ENABLE_I2C
#include <drivers/i2c.h>
#include <string.h>

/* Generated for HLD instances. Use the public handle lookup and
 * SysConfig parameters instead of dereferencing a private I2C_Object. */
extern uint32_t gI2cConfigNum;
extern I2C_Params gI2cParams[];

static ec_gt i2c_transfer(I2C_Handle bus, addr16_gt device, byte_gt *tx, size_gt tx_len, byte_gt *rx,
                          size_gt rx_len, time_gt timeout)
{
    I2C_Transaction txn;
    uint32_t index;
    int32_t status;

    if (!bus || device > 0x7FU)
        return GMP_EC_INVALID_PARAM;
    for (index = 0; index < gI2cConfigNum; ++index)
        if (I2C_getHandle(index) == bus)
            break;
    if (index == gI2cConfigNum)
        return GMP_EC_NOT_READY;
    if (gI2cParams[index].transferMode != I2C_MODE_BLOCKING || bus->hwAttrs->enableIntr)
        return GMP_EC_NOT_IMPL;

    /* HLD maps zero to WAIT_FOREVER. Polling LLD uses microseconds, unlike
     * the semaphore timeout used by interrupt-driven I2C. */
    if (!timeout)
        return GMP_EC_TIMEOUT;
    if (timeout != UINT32_MAX && timeout > UINT32_MAX / 1000U)
        return GMP_EC_INVALID_PARAM;

    I2C_Transaction_init(&txn);
    txn.targetAddress = device;
    txn.writeBuf = tx;
    txn.writeCount = tx_len;
    txn.readBuf = rx;
    txn.readCount = rx_len;
    txn.timeout = timeout == UINT32_MAX ? I2C_WAIT_FOREVER : timeout * 1000U;
    status = I2C_transfer(bus, &txn);
    if (status == SystemP_SUCCESS && txn.status == I2C_STS_SUCCESS)
        return GMP_EC_OK;
    if (status == SystemP_TIMEOUT || txn.status == I2C_STS_ERR_TIMEOUT)
        return GMP_EC_TIMEOUT;
    if (txn.status == I2C_STS_ERR_NO_ACK)
        return GMP_EC_NACK;
    if (txn.status == I2C_STS_ERR_BUS_BUSY || txn.status == I2C_STS_ERR_ARBITRATION_LOST)
        return GMP_EC_BUSY;
    return GMP_EC_GENERAL_ERROR;
}

static void pack_be(byte_gt *dst, uint32_t value, size_gt length)
{
    while (length)
    {
        dst[--length] = (byte_gt)value;
        value >>= 8;
    }
}

ec_gt gmp_hal_iic_write_cmd(iic_halt bus, addr16_gt device, uint32_t cmd, size_gt length, time_gt timeout)
{
    byte_gt tx[4];
    if (!length || length > sizeof(tx))
        return GMP_EC_INVALID_PARAM;
    pack_be(tx, cmd, length);
    return i2c_transfer(bus, device, tx, length, NULL, 0, timeout);
}

ec_gt gmp_hal_iic_write_reg(iic_halt bus, addr16_gt device, addr32_gt addr, size_gt addr_len,
                            uint32_t value, size_gt length, time_gt timeout)
{
    byte_gt tx[8];
    if (!addr_len || addr_len > 4U || !length || length > 4U)
        return GMP_EC_INVALID_PARAM;
    pack_be(tx, addr, addr_len);
    pack_be(tx + addr_len, value, length);
    return i2c_transfer(bus, device, tx, addr_len + length, NULL, 0, timeout);
}

ec_gt gmp_hal_iic_write_mem(iic_halt bus, addr16_gt device, addr32_gt addr, size_gt addr_len,
                            const byte_gt *mem, size_gt length, time_gt timeout)
{
    /* One transaction preserves device page boundaries and STOP behavior.
     * Do not split or silently truncate longer writes. */
    byte_gt tx[4U + 256U];
    if (!mem || !length || addr_len > 4U)
        return GMP_EC_INVALID_PARAM;
    if (length > sizeof(tx) - 4U)
        return GMP_EC_OVERFLOW;
    pack_be(tx, addr, addr_len);
    memcpy(tx + addr_len, mem, length);
    return i2c_transfer(bus, device, tx, addr_len + length, NULL, 0, timeout);
}

ec_gt gmp_hal_iic_read_mem(iic_halt bus, addr16_gt device, addr32_gt addr, size_gt addr_len,
                           byte_gt *mem, size_gt length, time_gt timeout)
{
    byte_gt tx[4];
    if (!mem || !length || length > UINT16_MAX || addr_len > sizeof(tx))
        return GMP_EC_INVALID_PARAM;
    pack_be(tx, addr, addr_len);
    return i2c_transfer(bus, device, addr_len ? tx : NULL, addr_len, mem, length, timeout);
}

ec_gt gmp_hal_iic_read_reg(iic_halt bus, addr16_gt device, addr32_gt addr, size_gt addr_len,
                           uint32_t *value, size_gt length, time_gt timeout)
{
    byte_gt rx[4];
    size_gt i;
    uint32_t result = 0;
    ec_gt status;

    if (!value || !addr_len || !length || length > sizeof(rx))
        return GMP_EC_INVALID_PARAM;
    status = gmp_hal_iic_read_mem(bus, device, addr, addr_len, rx, length, timeout);
    if (status == GMP_EC_OK)
    {
        for (i = 0; i < length; ++i)
            result = (result << 8) | rx[i];
        *value = result;
    }
    return status;
}
#endif
