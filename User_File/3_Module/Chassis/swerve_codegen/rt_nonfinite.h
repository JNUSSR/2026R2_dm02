//
// Sponsored License - for use in support of a program or activity
// sponsored by MathWorks.  Not for government, commercial or other
// non-sponsored organizational use.
//
// File: rt_nonfinite.h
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
#ifndef rt_nonfinite_h_
#define rt_nonfinite_h_
#include <stdbool.h>
#ifdef __cplusplus

extern "C"
{

#endif

  extern double rtInf;
  extern double rtMinusInf;
  extern double rtNaN;
  extern float rtInfF;
  extern float rtMinusInfF;
  extern float rtNaNF;
  extern bool rtIsInf(double value);
  extern bool rtIsInfF(float value);
  extern bool rtIsNaN(double value);
  extern bool rtIsNaNF(float value);

#ifdef __cplusplus

}                                      // extern "C"

#endif
#endif                                 // rt_nonfinite_h_

//
// File trailer for generated code.
//
// [EOF]
//
