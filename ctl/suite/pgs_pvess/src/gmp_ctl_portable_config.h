#pragma once
// Both the controller implementation and its consumers must select the same variant.
#ifndef PVESS_CENTERED_F32
#define PVESS_CENTERED_F32 0
#endif
#if PVESS_CENTERED_F32
#define SPECIFY_CTRL_GT_TYPE      USING_FLOAT_FPU
#define SPECIFY_PARAMETER_GT_TYPE USING_FLOAT_FPU
#define SPECIFY_REAL_GT_TYPE      USING_FLOAT_FPU
#else
#define SPECIFY_CTRL_GT_TYPE      USING_DOUBLE_FPU
#define SPECIFY_PARAMETER_GT_TYPE USING_DOUBLE_FPU
#define SPECIFY_REAL_GT_TYPE      USING_DOUBLE_FPU
#endif
