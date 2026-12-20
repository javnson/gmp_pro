/**
 * @file capture.inc
 * @brief Exercise DataLink registration, capture, rearming, decimation and removal.
 */
/** @brief Stop this capture on failure and report the implementation and assertion. */
#define CHECK_SCOPE(condition)                                                                                         \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(condition))                                                                                              \
        {                                                                                                              \
            fprintf(stderr, "%s:%d (%s): %s\n", __FILE__, __LINE__, backend, #condition);                              \
            return 0;                                                                                                  \
        }                                                                                                              \
    } while (0)

#ifdef __cplusplus
/** @brief Resolve a DataLink Scope operation in the selected language. */
#define SCOPE_OP(name) Scope::name
template <class Sample> static int exercise_scope()
{
    using Scope = cctl::ctl_component::dsa_dl_scope<Sample>;
    typename Scope::ctl_dsa_dl_scope_t scope{};
    const char* backend = sizeof(Sample) == 4 ? "C++ float" : "C++ double";
#else
/** @brief Resolve a DataLink Scope operation in the selected language. */
#define SCOPE_OP(name) name
int exercise_native_scope(void)
{
    typedef ctrl_gt Sample;
    ctl_dsa_dl_scope_t scope = {0};
    const char* backend = "C float";
#endif
    gmp_datalink_t dl = {0};
    Sample storage[16] = {0};
    const Sample x[4] = {-2., -1., 1., 2.};
    uint32_t generation = 0;
    gmp_dev_dl_init(&dl);
    CHECK_SCOPE(!SCOPE_OP(ctl_init_dsa_dl_scope_workspace)(&scope, &dl, 0x60U, "Invalid", storage, 15, 2, 20000));
    CHECK_SCOPE(!SCOPE_OP(ctl_init_dsa_dl_scope_workspace)(&scope, &dl, 0x60U, "Invalid", storage, 16, 5, 20000));
    CHECK_SCOPE(SCOPE_OP(ctl_init_dsa_dl_scope_workspace)(&scope, &dl, 0x60U, "Hosted", storage, 16, 2, 20000));
    CHECK_SCOPE(scope.service.dl_ctx == &dl && scope.service.resource_count == 1);
    const gmp_scope_resource_t* resource = scope.service.resources;
    gmp_dl_facility_t* facility = SCOPE_OP(ctl_dsa_dl_scope_facility)(&scope);
    CHECK_SCOPE(facility && facility->type == GMP_DL_FACILITY_SCOPE && facility->base_cmd == 0x60U);
    CHECK_SCOPE(facility->owner == &scope.service && facility->dispatch != NULL);
    CHECK_SCOPE(gmp_dev_dl_append_facility(&dl, facility));
    CHECK_SCOPE(dl.facility_count == 1 && !gmp_dev_dl_append_facility(&dl, facility));
    CHECK_SCOPE(resource && resource->channels == 2 && resource->depth == 4);
    CHECK_SCOPE(resource->byte_length == 8 * sizeof(Sample));
    CHECK_SCOPE(resource->sample_type == (sizeof(Sample) == 4 ? GMP_SCOPE_SAMPLE_F32 : GMP_SCOPE_SAMPLE_F64));
    CHECK_SCOPE(resource->layout == GMP_SCOPE_LAYOUT_SOA && resource->sample_rate_hz == 20000);
    CHECK_SCOPE(resource->buffer == storage && scope.history == storage + 8);
    CHECK_SCOPE(scope.recorder.mem.capacity == 8 && scope.recorder.depth == 4);
    CHECK_SCOPE(resource->configure && resource->get_status && resource->arm);
    gmp_scope_config_t config = {0};
    config.mode = (fast16_gt)scope.trigger_mode;
    config.channel = 2;
    config.position_permille = 500;
    CHECK_SCOPE(!resource->configure(resource->user_context, &config));
    config.channel = 0;
    for (unsigned capture = 0; capture < 2; ++capture)
    {
        config.sample_divider = (uint16_t)capture;
        CHECK_SCOPE(resource->configure(resource->user_context, &config));
        CHECK_SCOPE(resource->arm(resource->user_context));
        CHECK_SCOPE(resource->get_status(resource->user_context, &generation) == GMP_SCOPE_STATE_WAITING);
        CHECK_SCOPE(generation == capture);
        for (int k = 0; k < 4; ++k)
        {
            if (capture)
                SCOPE_OP(ctl_step_dsa_dl_scope_2ch)(&scope, 99, 99);
            SCOPE_OP(ctl_step_dsa_dl_scope_2ch)(&scope, x[k], (Sample)(20 + 4 * capture + k));
        }
        CHECK_SCOPE(resource->get_status(resource->user_context, &generation) == GMP_SCOPE_STATE_READY);
        CHECK_SCOPE(generation == capture + 1);
        for (int k = 0; k < 4; ++k)
        {
            CHECK_SCOPE(storage[k] == x[k]);
            CHECK_SCOPE(storage[4 + k] == (Sample)(20 + 4 * capture + k));
        }
    }
    CHECK_SCOPE(gmp_dev_dl_remove_facility(&dl, facility));
    CHECK_SCOPE(dl.facility_count == 0 && !gmp_dev_dl_remove_facility(&dl, facility));
    printf("%s: two independent 2-channel captures, %u wire octets\n", backend, (unsigned)resource->byte_length);
    return 1;
}

#undef SCOPE_OP
#undef CHECK_SCOPE
