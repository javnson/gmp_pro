# Compare the entire ordered native float trace, including status and internal state.
foreach(kind IN ITEMS REFERENCE CANDIDATE)
    execute_process(COMMAND "${${kind}}" "${CASE}" --samples
        RESULT_VARIABLE status OUTPUT_VARIABLE ${kind}_log ERROR_VARIABLE diagnostic)
    if(NOT status STREQUAL "0")
        message(FATAL_ERROR "${kind} failed for ${CASE} (${status})\n${diagnostic}")
    endif()
endforeach()
if(NOT REFERENCE_log STREQUAL CANDIDATE_log)
    message(FATAL_ERROR "Float trace mismatch for ${CASE}. Compare both programs with '${CASE} --samples'.")
endif()
