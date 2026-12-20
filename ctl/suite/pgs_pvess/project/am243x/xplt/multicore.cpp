// The network task owns the wire sequence, ADC, PWM and this single-slot
// rendezvous. The two workers own independent private controller state.
#include "multicore.hpp"
#include <drivers/ipc_notify.h>
#include <drivers/soc.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/CycleCounterP.h>
#include <kernel/dpl/HwiP.h>

namespace pvess::pil
{
namespace
{
constexpr uint16_t client = 4;
[[maybe_unused]] constexpr uint32_t coordinator = CSL_CORE_ID_R5FSS0_0;
constexpr uint32_t cores[] = {CSL_CORE_ID_R5FSS0_1, CSL_CORE_ID_R5FSS1_0};
constexpr uint32_t precision = PVESS_CENTERED_F32 ? 32u : 64u;
struct alignas(128) Dispatch
{
    uint32_t sequence, operation, bits;
    Setup cfg[2];
    Sample adc[2];
};
struct alignas(128) Completion
{
    uint32_t sequence, valid, cycles, hz;
    Reply value;
};
struct Shared
{
    Dispatch command;
    Completion done[2];
};
static_assert(sizeof(Shared) <= 0x4000 && std::is_trivially_copyable_v<Shared>);
// All three generated MPUs set the enclosing region to shared non-cacheable
// normal memory. No linked section from any image may overlap this region.
Shared& area = *reinterpret_cast<Shared*>(0x701D0000u);
inline void fence()
{
    __asm__ volatile("dsb sy\n\tdmb sy" ::: "memory");
}
volatile uint32_t arrival[2];
void notify(uint32_t remote, uint16_t, uint32_t id, int32_t crc, void*)
{
    if (crc != SystemP_SUCCESS || id == 0)
        return;
#if defined(PVESS_COORDINATOR)
    if (remote == cores[0])
        arrival[0] = id;
    if (remote == cores[1])
        arrival[1] = id;
#else
    if (remote == coordinator)
        arrival[0] = id;
#endif
}

bool sync()
{
    return IpcNotify_registerClient(client, notify, nullptr) == SystemP_SUCCESS &&
           IpcNotify_syncAll(15000u) == SystemP_SUCCESS;
}

#if defined(PVESS_COORDINATOR)
uint32_t sequence;
bool synchronized;
uint32_t hz;

bool transact(uint32_t op)
{
    if (!synchronized)
        return false;
    if (++sequence >= IPC_NOTIFY_MSG_VALUE_MAX)
        sequence = 1;
    area.command.sequence = sequence;
    area.command.operation = op;
    area.command.bits = precision;
    arrival[0] = 0;
    arrival[1] = 0;
    fence();
    const uint32_t start = CycleCounterP_getCount32();
    if (IpcNotify_sendMsg(cores[0], client, sequence, 0) != SystemP_SUCCESS ||
        IpcNotify_sendMsg(cores[1], client, sequence, 0) != SystemP_SUCCESS)
    {
        synchronized = false;
        return false;
    }
    while (arrival[0] != sequence || arrival[1] != sequence)
    {
        if (CycleCounterP_getCount32() - start > hz / 100u)
        {
            // An unknown half-step requires joint image restart. Never
            // reuse a slot which a worker could still be writing.
            synchronized = false;
            return false;
        }
    }
    fence();
    for (const auto& slot : area.done)
        if (!slot.valid || slot.sequence != sequence || slot.hz != hz)
            return false;
    return true;
}
#endif
} // namespace

#if defined(PVESS_COORDINATOR)
extern "C" int pvess_multi_start(uint32_t cpu_hz)
{
    hz = cpu_hz;
    synchronized = sync();
    return synchronized;
}

bool multi_init(const Settings& settings)
{
    if (!synchronized)
        return false;
    area.command.cfg[0] = settings.pv;
    area.command.cfg[1] = settings.ess;
    return transact(init);
}

bool multi_step(const Sample& b, const Sample& p, Result& result)
{
    if (!synchronized)
        return false;
    uint32_t t0 = CycleCounterP_getCount32();
    area.command.adc[0] = p;
    area.command.adc[1] = b;
    if (!transact(step))
        return false;
    result.p = area.done[0].value;
    result.b = area.done[1].value;
    result.cycles_p = area.done[0].cycles;
    result.cycles_b = area.done[1].cycles;
    // Residual on the critical path, including copying, skew and any
    // coordinator preemption. This is not pure mailbox latency.
    uint32_t elapsed = CycleCounterP_getCount32() - t0;
    uint32_t work = std::max(result.cycles_p, result.cycles_b);
    result.ipc = elapsed > work ? elapsed - work : 0U;
    return result.cycles_p && result.cycles_b;
}
#else
// This hook is called from the SDK no-RTOS example's main after System_init.
// The SDK opens IPC and starts the independent core clock before this point.
extern "C" void ipc_notify_echo_main(void*)
{
#if defined(PVESS_PV_WORKER)
    constexpr uint32_t self = 0;
    static Node<PV> control;
#elif defined(PVESS_ESS_WORKER)
    constexpr uint32_t self = 1;
    static Node<ESS> control;
#else
#error "Define a PVESS core role"
#endif
    const uint32_t hz = static_cast<uint32_t>(SOC_getSelfCpuClk());
    CycleCounterP_init(hz);
    if (!hz || IpcNotify_getSelfCoreId() != cores[self] || !sync())
        return;

    uint32_t last = 0;
    int next = 0;
    bool ready = false;
    for (;;)
    {
        uint32_t id;
        do
        {
            id = arrival[0];
        } while (id == last || !id);
        fence();
        const auto& cmd = area.command;
        auto& out = area.done[self];
        bool ok = cmd.sequence == id && cmd.bits == precision;
        uint32_t cycles = 0;
        if (ok && cmd.operation == init)
        {
            ready = control.init(cmd.cfg[self]);
            next = 0;
            ok = ready;
        }
        else if (ok && cmd.operation == step && ready && cmd.adc[self].k == next)
        {
            Sample sample = cmd.adc[self];
            // No other task runs on this no-RTOS worker. Exclude the SDK
            // tick ISR from the pure controller PMU interval.
            uintptr_t key = HwiP_disable();
            const auto t0 = CycleCounterP_getCount32();
            Reply value = control.step(sample);
            cycles = CycleCounterP_getCount32() - t0;
            HwiP_restore(key);
            out.value = value;
            ++next;
        }
        else
        {
            ready = false;
            ok = false;
        }
        last = id;
        out.sequence = id;
        out.valid = ok;
        out.cycles = cycles;
        out.hz = hz;
        fence();
        if (IpcNotify_sendMsg(coordinator, client, id, 0) != SystemP_SUCCESS)
            return;
    }
}
#endif
} // namespace pvess::pil
