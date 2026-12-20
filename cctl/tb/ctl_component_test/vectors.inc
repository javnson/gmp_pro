/**
 * @file vectors.inc
 * @brief Compile shared behavioral checks against each public controller API.
 */
// Compile the same stimuli and physical checks as C and as C++17.
// Each test has one component alias. Types, function calls and state belong
// to the backend under test, never to the trace collector.
#ifdef __cplusplus
/** @brief Declare a case that receives the common observation sink. */
#define BENCH_CASE(name) template <class Real> static void exercise_##name(bench_trace_t trace)
/** @brief Select the module for each typed case. C uses unqualified names. */
#define BIND(name) using Module = cctl::ctl_component::name<Real>
/** @brief Select a controller type from the active module. */
#define DATA(type) typename Module::type
/** @brief Resolve a public API or enum member of the active module. */
#define OP(method) Module::method
/** @brief Invoke an object method or the corresponding state-first C function. */
#define CALL(object, member, fn, ...) object.member(__VA_ARGS__)
/** @brief Invoke a state-only operation. */
#define CALL0(object, member, fn) object.member()
/** @brief Value-initialize a test fixture with zero state. */
#define EMPTY                                                                                                          \
    {                                                                                                                  \
    }
/** @brief Invoke the case in the active precision. */
#define RUN(name) exercise_##name<Real>(trace)
#else
typedef ctrl_gt Real;
/** @brief Declare a case that receives the common observation sink. */
#define BENCH_CASE(name) static void exercise_##name(bench_trace_t trace)
/** @brief Select the module for each typed case. C uses unqualified names. */
#define BIND(name)
/** @brief Select a controller type from the active module. */
#define DATA(type) type
/** @brief Resolve a public API or enum member of the active module. */
#define OP(method) method
/** @brief Invoke an object method or the corresponding state-first C function. */
#define CALL(object, member, fn, ...) fn(&object, __VA_ARGS__)
/** @brief Invoke a state-only operation. */
#define CALL0(object, member, fn) fn(&object)
/** @brief Value-initialize a test fixture with zero state. */
#define EMPTY      {0}
/** @brief Invoke the case in the active precision. */
#define RUN(name)  exercise_##name(trace)
#endif

/** @brief Record one observed value and an independent reference. */
#define POINT(label, result, expected) trace.point(trace.context, label, (double)(result), (double)(expected))

/**
 * @brief Clamp the independent reference model to an inclusive interval.
 * @param[in] x Scalar input.
 * @param[in] lo Lower limit.
 * @param[in] hi Upper limit.
 * @return Bounded scalar in the input unit.
 */
static double limit(double x, double lo, double hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

#include "intrinsic.inc"
#include "power.inc"
#include "signals.inc"
#include "motor.inc"

#ifdef __cplusplus
template <class Real> static int bench_run_template(const char* test, bench_trace_t trace)
#else
int bench_run_native(const char* test, bench_trace_t trace)
#endif
{
/** @brief Run a named test when the input matches its registered identifier. */
#define DISPATCH(name)                                                                                                 \
    if (strcmp(test, #name) == 0)                                                                                      \
    {                                                                                                                  \
        RUN(name);                                                                                                     \
        return 1;                                                                                                      \
    }
    DISPATCH(dq_pi)
    DISPATCH(continuous_pid)
    DISPATCH(direct_form)
    DISPATCH(paired_lut1d)
    DISPATCH(slope_limiter)
    DISPATCH(protection_slot)
    DISPATCH(lms_filter)
    DISPATCH(pole_zero)
    DISPATCH(biquad_filter)
    DISPATCH(dtc_svm_core)
    DISPATCH(spm_fw_distributor)
    DISPATCH(lut_fw_distributor)
    DISPATCH(trapezoidal_traj)
    DISPATCH(pmsm_rs_est_mras)
    DISPATCH(pmsm_offline_id_sm)
    DISPATCH(acm_sensored_ctrl)
    DISPATCH(pmsm_ctrl)
    DISPATCH(knob_pos_loop)
    DISPATCH(ipm_fw_distributor)
    DISPATCH(gfl_core)
    DISPATCH(gfl_pq_droop_ctrl)
    DISPATCH(gfm_droop)
    DISPATCH(inv_gfm_virtual_impedance)
    DISPATCH(inv_gfm_handover)
    DISPATCH(virtual_imp)
    DISPATCH(PnO_algorithm)
    DISPATCH(boost)
    DISPATCH(sinv_ref_gen)
    DISPATCH(spfc)
    DISPATCH(dsa_trigger)
    DISPATCH(dsa_scope)
    DISPATCH(gain_model)
    DISPATCH(adc_channel)
    DISPATCH(decouple)
    DISPATCH(encoder_switcher)
    DISPATCH(pmsm_consultant)
    DISPATCH(mit_mech_ctrl)
    DISPATCH(acim_pos_calc)
    DISPATCH(dac_channel)
    DISPATCH(dlog_4ch_f)
    DISPATCH(harmonia_lc)
    DISPATCH(quad_sensor)
    DISPATCH(lvfb)
    DISPATCH(acm_preset)
    DISPATCH(pmsm_preset)
    DISPATCH(pmasrm_lut)
    DISPATCH(helios)
    return 0;
}
#undef DISPATCH
#undef POINT
#undef RUN
#undef EMPTY
#undef CALL0
#undef CALL
#undef OP
#undef DATA
#undef BIND
#undef BENCH_CASE
