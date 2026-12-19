/** @file Blocking UART and bounded logging for MCU+ SDK 10.01. */
#include <gmp_core.h>
#include <drivers/uart.h>
#include <drivers/hw_include/hw_types.h>
#include <drivers/uart/v0/hw_uart.h>
#include <stdarg.h>
#include <stdio.h>

static uart_halt console_uart;

static UART_Object *uart_object(uart_halt uart)
{
    UART_Config *cfg = (UART_Config *)uart;
    return cfg && cfg->object && cfg->object->isOpen && cfg->object->uartLld_handle ? cfg->object : NULL;
}

/* A callback could outlive our stack transaction. DMA also requires extra
 * cache maintenance and alignment not provided by a generic byte buffer. */
static ec_gt check_uart(UART_Object *obj, int writing)
{
    if (!obj)
        return GMP_EC_NOT_READY;
    if ((writing ? obj->prms.writeMode : obj->prms.readMode) != UART_TRANSFER_MODE_BLOCKING ||
        obj->prms.skipIntrReg ||
        (obj->prms.transferMode != UART_CONFIG_MODE_POLLED &&
         obj->prms.transferMode != UART_CONFIG_MODE_INTERRUPT))
        return GMP_EC_NOT_IMPL;
    return GMP_EC_OK;
}

static ec_gt uart_transfer(uart_halt uart, void *data, size_gt length, uint32_t timeout,
                           int writing, size_gt *bytes_read)
{
    UART_Object *obj = uart_object(uart);
    UART_Transaction txn;
    int32_t status;
    ec_gt result = check_uart(obj, writing);

    if (bytes_read)
        *bytes_read = 0;
    if (result != GMP_EC_OK)
        return result;
    if (!length)
        return GMP_EC_OK;
    if (!data)
        return GMP_EC_INVALID_PARAM;

    UART_Transaction_init(&txn);
    txn.buf = data;
    txn.count = length;
    txn.timeout = gmp_am243x_timeout_ticks(timeout);
    status = writing ? UART_write(uart, &txn) : UART_read(uart, &txn);
    if (status == SystemP_SUCCESS)
    {
        if (bytes_read)
            *bytes_read = txn.count;
        return txn.count == length ? GMP_EC_OK : GMP_EC_TIMEOUT;
    }
    if (status == UART_TRANSFER_TIMEOUT || txn.status == (uint32_t)UART_TRANSFER_TIMEOUT ||
        txn.status == UART_TRANSFER_STATUS_TIMEOUT || txn.status == UART_TRANSFER_STATUS_READ_TIMEOUT)
    {
        /* SDK 10.01 may leave the caller's count equal to the requested
         * length on timeout. The LLD retains the actual read count. */
        if (bytes_read)
            *bytes_read = obj->uartLld_handle->readCount;
        return GMP_EC_TIMEOUT;
    }
    return status == UART_TRANSFER_BUSY ? GMP_EC_BUSY : GMP_EC_GENERAL_ERROR;
}

ec_gt gmp_hal_uart_write(uart_halt uart, const byte_gt *data, size_gt length, uint32_t timeout)
{
    /* TI shares a mutable transaction buffer field between RX and TX.
     * UART_write only reads the TX buffer. */
    return uart_transfer(uart, (void *)data, length, timeout, 1, NULL);
}

ec_gt gmp_hal_uart_read(uart_halt uart, byte_gt *data, size_gt length, uint32_t timeout, size_gt *bytes_read)
{
    return uart_transfer(uart, data, length, timeout, 0, bytes_read);
}

fast_gt gmp_hal_uart_is_tx_busy(uart_halt uart)
{
    UART_Object *obj = uart_object(uart);
    return obj && (obj->uartLld_handle->writeTrans.buf != NULL || !UART_spaceAvail(UART_getBaseAddr(uart)));
}

size_gt gmp_hal_uart_get_rx_available(uart_halt uart)
{
    if (!uart_object(uart))
        return 0;
    return HW_RD_FIELD32(UART_getBaseAddr(uart) + UART_RXFIFO_LVL, UART_RXFIFO_LVL_RXFIFO_LVL);
}

fast_gt gmp_hal_uart_is_busy(uart_halt uart)
{
    UART_Object *obj = uart_object(uart);
    /* In interrupt mode the LLD moves back to READY once it has armed
     * the interrupt. The transaction remains live until completion. */
    return obj && (obj->uartLld_handle->readTrans.buf != NULL ||
                   obj->uartLld_handle->state == UART_STATE_BUSY || gmp_hal_uart_is_tx_busy(uart));
}

ec_gt gmp_am243x_set_console(uart_halt uart)
{
    if (uart)
    {
        ec_gt result = check_uart(uart_object(uart), 1);
        if (result != GMP_EC_OK)
            return result;
    }
    console_uart = uart;
    return GMP_EC_OK;
}

ec_gt gmp_hal_uart_send(GMP_BASE_PRINT_DEFAULT_HANDLE_TYPE handle, gmp_print_buffer_t *buffer)
{
    if (!buffer || buffer->length > buffer->capacity)
        return GMP_EC_INVALID_PARAM;
    return gmp_hal_uart_write(handle, buffer->buf, buffer->length, GMP_AM243X_CONSOLE_TIMEOUT_MS);
}

size_gt gmp_am243x_print(const char *format, ...)
{
    char buffer[GMP_BASE_PRINT_CHAR_EXT];
    va_list args;
    int count;
    size_gt length;
    if (!format || !console_uart)
        return 0;

    va_start(args, format);
    count = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (count <= 0)
        return 0;

    length = (size_t)count < sizeof(buffer) ? (size_gt)count : (size_gt)(sizeof(buffer) - 1U);
    if (gmp_hal_uart_write(console_uart, (const byte_gt *)buffer, length, GMP_AM243X_CONSOLE_TIMEOUT_MS) != GMP_EC_OK)
        return 0;
    return length;
}
