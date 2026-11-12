//
// Sponsored License - for use in support of a program or activity
// sponsored by MathWorks.  Not for government, commercial or other
// non-sponsored organizational use.
//
// File: rtGetInf.cpp
//
// Code generated for Simulink model 'SwerveControlCodeGen_steer_corrected'.
//
// Model version                  : 1.14
// Simulink Coder version         : 24.2 (R2024b) 21-Jun-2024
// C/C++ source code generated on : Thu Nov 12 21:47:29 2026
//
// Target selection: ert.tlc
// Embedded hardware selection: ARM Compatible->ARM Cortex-M
// Code generation objectives:
//    1. Execution efficiency
//    2. RAM efficiency
// Validation result: Passed (10), Warnings (3), Error (0)
//

extern "C"
{

#include "rtGetInf.h"

}

#include <stdint.h>

extern "C"
{
  // Return rtInf needed by the generated code.
  double rtGetInf(void)
  {
    return rtInf;
  }

  // Get rtInfF needed by the generated code.
  float rtGetInfF(void)
  {
    return rtInfF;
  }

  // Return rtMinusInf needed by the generated code.
  double rtGetMinusInf(void)
  {
    return rtMinusInf;
  }

  // Return rtMinusInfF needed by the generated code.
  float rtGetMinusInfF(void)
  {
    return rtMinusInfF;
  }
}

//
// File trailer for generated code.
//
// [EOF]
//
