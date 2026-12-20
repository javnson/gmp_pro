/**
 * @file scope.cpp
 * @brief Run native C and both C++ DataLink Scope adapters in a single process.
 */
#include <stdio.h>
#include <cctl/ctl_component/dsa/dsa_dl_scope.hpp>
#include <core/dev/datalink/datalink.h>

/**
 * @brief Exercise the linked C DataLink Scope implementation.
 * @return 1 if all C assertions passed, otherwise 0.
 */
extern "C" int exercise_native_scope(void);

#include "capture.inc"

/**
 * @brief Exercise both C++ precisions and the configured C Scope API.
 * @return 0 if all capture and registration checks passed, otherwise 1.
 */
int main()
{
    if (!exercise_native_scope() || !exercise_scope<float>() || !exercise_scope<double>())
        return 1;
    return 0;
}
