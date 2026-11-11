//
// Sponsored License - for use in support of a program or activity
// sponsored by MathWorks.  Not for government, commercial or other
// non-sponsored organizational use.
//
// File: SwerveControlCodeGen.cpp
//
// Code generated for Simulink model 'SwerveControlCodeGen'.
//
// Model version                  : 1.12
// Simulink Coder version         : 24.2 (R2024b) 21-Jun-2024
// C/C++ source code generated on : Tue Nov  3 19:49:36 2026
//
// Target selection: ert.tlc
// Embedded hardware selection: ARM Compatible->ARM Cortex-M
// Code generation objectives:
//    1. Execution efficiency
//    2. RAM efficiency
// Validation result: Passed (12), Warning (1), Error (0)
//
#include "SwerveControlCodeGen.h"
#include <cmath>
#include "SwerveControlCodeGen_private.h"
#include <stdbool.h>
#include <stdint.h>

float rt_hypotf(float u0, float u1)
{
  float a;
  float b;
  float y;
  a = std::abs(u0);
  b = std::abs(u1);
  if (a < b) {
    a /= b;
    y = std::sqrt(a * a + 1.0F) * b;
  } else if (a > b) {
    b /= a;
    y = std::sqrt(b * b + 1.0F) * a;
  } else {
    y = a * 1.41421354F;
  }

  return y;
}

// Function for MATLAB Function: '<Root>/MATLAB Function2'
float SwerveController::SwerveControlCodeGen_mod(float x)
{
  float r;
  if (x == 0.0F) {
    r = 0.0F;
  } else {
    bool rEQ0;
    r = std::fmod(x, 6.28318548F);
    rEQ0 = (r == 0.0F);
    if (static_cast<bool>(static_cast<int32_t>(rEQ0) ^ 1)) {
      float q;
      q = std::abs(x / 6.28318548F);
      rEQ0 = (std::abs(q - std::floor(q + 0.5F)) <= 1.1920929E-7F * q);
    }

    if (rEQ0) {
      r = 0.0F;
    } else if (r < 0.0F) {
      r += 6.28318548F;
    }
  }

  return r;
}

// Model step function
void SwerveController::step()
{
  float dm_angle_math_idx_0;
  float rtb_Saturation;
  float rtb_Saturation_b;
  float rtb_Saturation_n;
  float rtb_Saturation_o;
  float rtb_dji_ref_idx_0;
  float rtb_dji_ref_idx_1;
  float rtb_dji_ref_idx_2;
  float rtb_dji_ref_idx_3;
  float rtb_xhat_b_idx_0;
  float rtb_xhat_h_idx_0;
  float rtb_xhat_l_idx_0;
  float vx_i_tmp;
  bool b_y;
  bool exitg1;
  bool guard1;

  // Sum: '<S17>/Subtract' incorporates:
  //   Gain: '<S17>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S17>/Unit Delay'

  SwerveControlCodeGen_DW.Subtract =
    SwerveControlCodeGen_U.Chassis_Input_Bus_dji_vel[0] -
    SwerveControlCodeGen_DW.UnitDelay_DSTATE[0];

  // Sum: '<S17>/Add' incorporates:
  //   Gain: '<S17>/Gain1'
  //   UnitDelay: '<S17>/Unit Delay'

  SwerveControlCodeGen_DW.rtb_xhat_idx_0 = 0.273850977F *
    SwerveControlCodeGen_DW.Subtract + SwerveControlCodeGen_DW.UnitDelay_DSTATE
    [0];

  // Sum: '<S28>/Subtract' incorporates:
  //   Gain: '<S28>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S28>/Unit Delay'

  SwerveControlCodeGen_DW.Subtract_c =
    SwerveControlCodeGen_U.Chassis_Input_Bus_dji_vel[1] -
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_p[0];

  // Sum: '<S28>/Add' incorporates:
  //   Gain: '<S28>/Gain1'
  //   UnitDelay: '<S28>/Unit Delay'

  rtb_xhat_h_idx_0 = 0.273850977F * SwerveControlCodeGen_DW.Subtract_c +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_p[0];

  // Sum: '<S39>/Subtract' incorporates:
  //   Gain: '<S39>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S39>/Unit Delay'

  SwerveControlCodeGen_DW.Subtract_j =
    SwerveControlCodeGen_U.Chassis_Input_Bus_dji_vel[2] -
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_m[0];

  // Sum: '<S39>/Add' incorporates:
  //   Gain: '<S39>/Gain1'
  //   UnitDelay: '<S39>/Unit Delay'

  rtb_xhat_b_idx_0 = 0.273850977F * SwerveControlCodeGen_DW.Subtract_j +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_m[0];

  // Sum: '<S50>/Subtract' incorporates:
  //   Gain: '<S50>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S50>/Unit Delay'

  SwerveControlCodeGen_DW.Sum =
    SwerveControlCodeGen_U.Chassis_Input_Bus_dji_vel[3] -
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_mk[0];

  // Sum: '<S50>/Add' incorporates:
  //   Gain: '<S50>/Gain1'
  //   UnitDelay: '<S50>/Unit Delay'

  rtb_xhat_l_idx_0 = 0.273850977F * SwerveControlCodeGen_DW.Sum +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_mk[0];

  // MATLAB Function: '<Root>/MATLAB Function2' incorporates:
  //   Inport generated from: '<Root>/In Bus Element1'
  //   Inport generated from: '<Root>/In Bus Element'

  guard1 = false;
  if (static_cast<bool>(static_cast<int32_t>(SwerveControlCodeGen_DW.homed) ^ 1))
  {
    SwerveControlCodeGen_DW.TSamp[0] = std::abs
      (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[0]);
    SwerveControlCodeGen_DW.TSamp[1] = std::abs
      (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[1]);
    SwerveControlCodeGen_DW.TSamp[2] = std::abs
      (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[2]);
    SwerveControlCodeGen_DW.TSamp[3] = std::abs
      (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[3]);
    b_y = true;
    SwerveControlCodeGen_DW.k = 0;
    exitg1 = false;
    while ((!exitg1) && (SwerveControlCodeGen_DW.k < 4)) {
      if (SwerveControlCodeGen_DW.TSamp[SwerveControlCodeGen_DW.k] > 0.05F) {
        b_y = false;
        exitg1 = true;
      } else {
        SwerveControlCodeGen_DW.k++;
      }
    }

    if (b_y) {
      SwerveControlCodeGen_DW.homed = true;
      SwerveControlCodeGen_DW.dm_hold[0] = 0.0F;
      SwerveControlCodeGen_DW.dm_hold[1] = 0.0F;
      SwerveControlCodeGen_DW.dm_hold[2] = 0.0F;
      SwerveControlCodeGen_DW.dm_hold[3] = 0.0F;
      guard1 = true;
    } else {
      rtb_dji_ref_idx_0 = 0.0F;
      SwerveControlCodeGen_DW.dm_ref[0] = 0.0F;
      rtb_dji_ref_idx_1 = 0.0F;
      SwerveControlCodeGen_DW.dm_ref[1] = 0.0F;
      rtb_dji_ref_idx_2 = 0.0F;
      SwerveControlCodeGen_DW.dm_ref[2] = 0.0F;
      rtb_dji_ref_idx_3 = 0.0F;
      SwerveControlCodeGen_DW.dm_ref[3] = 0.0F;
    }
  } else {
    guard1 = true;
  }

  if (guard1) {
    vx_i_tmp = SwerveControlCodeGen_U.Chassis_Input_Bus_twist[0] -
      SwerveControlCodeGen_U.Chassis_Input_Bus_twist[2] * 0.34F;
    rtb_Saturation = SwerveControlCodeGen_U.Chassis_Input_Bus_twist[2] * 0.34F +
      SwerveControlCodeGen_U.Chassis_Input_Bus_twist[1];
    SwerveControlCodeGen_DW.target_speed = rt_hypotf(vx_i_tmp, rtb_Saturation);
    if (SwerveControlCodeGen_DW.target_speed < 1.0E-9F) {
      SwerveControlCodeGen_DW.dm_ref[0] = -SwerveControlCodeGen_DW.dm_hold[0];
      rtb_dji_ref_idx_3 = 0.0F;
    } else {
      rtb_dji_ref_idx_3 = std::atan2(rtb_Saturation, vx_i_tmp);
      SwerveControlCodeGen_DW.vx_i = SwerveControlCodeGen_mod(rtb_dji_ref_idx_3
        + 3.14159274F) - 3.14159274F;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_mod((rtb_dji_ref_idx_3 +
        3.14159274F) + 3.14159274F) - 3.14159274F;
      if (std::abs(rtb_dji_ref_idx_3 - SwerveControlCodeGen_DW.dm_hold[0]) < std::
          abs(SwerveControlCodeGen_DW.vx_i - SwerveControlCodeGen_DW.dm_hold[0]))
      {
        SwerveControlCodeGen_DW.vx_i = rtb_dji_ref_idx_3;
        SwerveControlCodeGen_DW.target_speed =
          -SwerveControlCodeGen_DW.target_speed;
      }

      rtb_dji_ref_idx_3 = std::abs(SwerveControlCodeGen_mod
        ((SwerveControlCodeGen_DW.vx_i - std::fmin(std::fmax
        (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[0], -12.5F), 12.5F)) +
         3.14159274F) - 3.14159274F);
      if (rtb_dji_ref_idx_3 <= 0.0872664675F) {
        rtb_dji_ref_idx_3 = 1.0F;
      } else if (rtb_dji_ref_idx_3 >= 1.57079637F) {
        rtb_dji_ref_idx_3 = 0.0F;
      } else {
        rtb_dji_ref_idx_3 = std::cos((rtb_dji_ref_idx_3 - 0.0872664675F) /
          1.48352993F * 1.57079637F);
      }

      SwerveControlCodeGen_DW.dm_hold[0] = SwerveControlCodeGen_DW.vx_i;
      SwerveControlCodeGen_DW.dm_ref[0] = -SwerveControlCodeGen_DW.vx_i;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_DW.target_speed *
        rtb_dji_ref_idx_3 * 19.2032089F / 0.05F;
    }

    rtb_dji_ref_idx_0 = std::fmin(std::fmax(rtb_dji_ref_idx_3, -800.0F), 800.0F);
    rtb_dji_ref_idx_2 = SwerveControlCodeGen_U.Chassis_Input_Bus_twist[0] -
      SwerveControlCodeGen_U.Chassis_Input_Bus_twist[2] * -0.34F;
    SwerveControlCodeGen_DW.target_speed = rt_hypotf(rtb_dji_ref_idx_2,
      rtb_Saturation);
    if (SwerveControlCodeGen_DW.target_speed < 1.0E-9F) {
      SwerveControlCodeGen_DW.dm_ref[1] = -SwerveControlCodeGen_DW.dm_hold[1];
      rtb_dji_ref_idx_3 = 0.0F;
    } else {
      rtb_dji_ref_idx_3 = std::atan2(rtb_Saturation, rtb_dji_ref_idx_2);
      SwerveControlCodeGen_DW.vx_i = SwerveControlCodeGen_mod(rtb_dji_ref_idx_3
        + 3.14159274F) - 3.14159274F;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_mod((rtb_dji_ref_idx_3 +
        3.14159274F) + 3.14159274F) - 3.14159274F;
      if (std::abs(rtb_dji_ref_idx_3 - SwerveControlCodeGen_DW.dm_hold[1]) < std::
          abs(SwerveControlCodeGen_DW.vx_i - SwerveControlCodeGen_DW.dm_hold[1]))
      {
        SwerveControlCodeGen_DW.vx_i = rtb_dji_ref_idx_3;
        SwerveControlCodeGen_DW.target_speed =
          -SwerveControlCodeGen_DW.target_speed;
      }

      rtb_dji_ref_idx_3 = std::abs(SwerveControlCodeGen_mod
        ((SwerveControlCodeGen_DW.vx_i - std::fmin(std::fmax
        (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[1], -12.5F), 12.5F)) +
         3.14159274F) - 3.14159274F);
      if (rtb_dji_ref_idx_3 <= 0.0872664675F) {
        rtb_dji_ref_idx_3 = 1.0F;
      } else if (rtb_dji_ref_idx_3 >= 1.57079637F) {
        rtb_dji_ref_idx_3 = 0.0F;
      } else {
        rtb_dji_ref_idx_3 = std::cos((rtb_dji_ref_idx_3 - 0.0872664675F) /
          1.48352993F * 1.57079637F);
      }

      SwerveControlCodeGen_DW.dm_hold[1] = SwerveControlCodeGen_DW.vx_i;
      SwerveControlCodeGen_DW.dm_ref[1] = -SwerveControlCodeGen_DW.vx_i;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_DW.target_speed *
        rtb_dji_ref_idx_3 * 19.2032089F / 0.05F;
    }

    rtb_dji_ref_idx_1 = std::fmin(std::fmax(rtb_dji_ref_idx_3, -800.0F), 800.0F);
    rtb_Saturation = SwerveControlCodeGen_U.Chassis_Input_Bus_twist[2] * -0.34F
      + SwerveControlCodeGen_U.Chassis_Input_Bus_twist[1];
    SwerveControlCodeGen_DW.target_speed = rt_hypotf(rtb_dji_ref_idx_2,
      rtb_Saturation);
    if (SwerveControlCodeGen_DW.target_speed < 1.0E-9F) {
      SwerveControlCodeGen_DW.dm_ref[2] = -SwerveControlCodeGen_DW.dm_hold[2];
      rtb_dji_ref_idx_3 = 0.0F;
    } else {
      rtb_dji_ref_idx_3 = std::atan2(rtb_Saturation, rtb_dji_ref_idx_2);
      SwerveControlCodeGen_DW.vx_i = SwerveControlCodeGen_mod(rtb_dji_ref_idx_3
        + 3.14159274F) - 3.14159274F;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_mod((rtb_dji_ref_idx_3 +
        3.14159274F) + 3.14159274F) - 3.14159274F;
      if (std::abs(rtb_dji_ref_idx_3 - SwerveControlCodeGen_DW.dm_hold[2]) < std::
          abs(SwerveControlCodeGen_DW.vx_i - SwerveControlCodeGen_DW.dm_hold[2]))
      {
        SwerveControlCodeGen_DW.vx_i = rtb_dji_ref_idx_3;
        SwerveControlCodeGen_DW.target_speed =
          -SwerveControlCodeGen_DW.target_speed;
      }

      rtb_dji_ref_idx_3 = std::abs(SwerveControlCodeGen_mod
        ((SwerveControlCodeGen_DW.vx_i - std::fmin(std::fmax
        (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[2], -12.5F), 12.5F)) +
         3.14159274F) - 3.14159274F);
      if (rtb_dji_ref_idx_3 <= 0.0872664675F) {
        rtb_dji_ref_idx_3 = 1.0F;
      } else if (rtb_dji_ref_idx_3 >= 1.57079637F) {
        rtb_dji_ref_idx_3 = 0.0F;
      } else {
        rtb_dji_ref_idx_3 = std::cos((rtb_dji_ref_idx_3 - 0.0872664675F) /
          1.48352993F * 1.57079637F);
      }

      SwerveControlCodeGen_DW.dm_hold[2] = SwerveControlCodeGen_DW.vx_i;
      SwerveControlCodeGen_DW.dm_ref[2] = -SwerveControlCodeGen_DW.vx_i;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_DW.target_speed *
        rtb_dji_ref_idx_3 * 19.2032089F / 0.05F;
    }

    rtb_dji_ref_idx_2 = std::fmin(std::fmax(rtb_dji_ref_idx_3, -800.0F), 800.0F);
    SwerveControlCodeGen_DW.target_speed = rt_hypotf(vx_i_tmp, rtb_Saturation);
    if (SwerveControlCodeGen_DW.target_speed < 1.0E-9F) {
      SwerveControlCodeGen_DW.dm_ref[3] = -SwerveControlCodeGen_DW.dm_hold[3];
      rtb_dji_ref_idx_3 = 0.0F;
    } else {
      rtb_dji_ref_idx_3 = std::atan2(rtb_Saturation, vx_i_tmp);
      SwerveControlCodeGen_DW.vx_i = SwerveControlCodeGen_mod(rtb_dji_ref_idx_3
        + 3.14159274F) - 3.14159274F;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_mod((rtb_dji_ref_idx_3 +
        3.14159274F) + 3.14159274F) - 3.14159274F;
      if (std::abs(rtb_dji_ref_idx_3 - SwerveControlCodeGen_DW.dm_hold[3]) < std::
          abs(SwerveControlCodeGen_DW.vx_i - SwerveControlCodeGen_DW.dm_hold[3]))
      {
        SwerveControlCodeGen_DW.vx_i = rtb_dji_ref_idx_3;
        SwerveControlCodeGen_DW.target_speed =
          -SwerveControlCodeGen_DW.target_speed;
      }

      rtb_dji_ref_idx_3 = std::abs(SwerveControlCodeGen_mod
        ((SwerveControlCodeGen_DW.vx_i - std::fmin(std::fmax
        (-SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[3], -12.5F), 12.5F)) +
         3.14159274F) - 3.14159274F);
      if (rtb_dji_ref_idx_3 <= 0.0872664675F) {
        rtb_dji_ref_idx_3 = 1.0F;
      } else if (rtb_dji_ref_idx_3 >= 1.57079637F) {
        rtb_dji_ref_idx_3 = 0.0F;
      } else {
        rtb_dji_ref_idx_3 = std::cos((rtb_dji_ref_idx_3 - 0.0872664675F) /
          1.48352993F * 1.57079637F);
      }

      SwerveControlCodeGen_DW.dm_hold[3] = SwerveControlCodeGen_DW.vx_i;
      SwerveControlCodeGen_DW.dm_ref[3] = -SwerveControlCodeGen_DW.vx_i;
      rtb_dji_ref_idx_3 = SwerveControlCodeGen_DW.target_speed *
        rtb_dji_ref_idx_3 * 19.2032089F / 0.05F;
    }

    rtb_dji_ref_idx_3 = std::fmin(std::fmax(rtb_dji_ref_idx_3, -800.0F), 800.0F);
  }

  // RateLimiter: '<Root>/Rate Limiter'
  SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_0 -
    SwerveControlCodeGen_DW.PrevY[0];
  if (SwerveControlCodeGen_DW.dm_angle_math > 1.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[0] +
      1.0F;
  } else if (SwerveControlCodeGen_DW.dm_angle_math < -2.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[0] -
      2.0F;
  } else {
    SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_0;
  }

  dm_angle_math_idx_0 = SwerveControlCodeGen_DW.dm_angle_math;
  SwerveControlCodeGen_DW.PrevY[0] = SwerveControlCodeGen_DW.dm_angle_math;
  SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_1 -
    SwerveControlCodeGen_DW.PrevY[1];
  if (SwerveControlCodeGen_DW.dm_angle_math > 1.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[1] +
      1.0F;
  } else if (SwerveControlCodeGen_DW.dm_angle_math < -2.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[1] -
      2.0F;
  } else {
    SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_1;
  }

  SwerveControlCodeGen_DW.target_speed = SwerveControlCodeGen_DW.dm_angle_math;
  SwerveControlCodeGen_DW.PrevY[1] = SwerveControlCodeGen_DW.dm_angle_math;
  SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_2 -
    SwerveControlCodeGen_DW.PrevY[2];
  if (SwerveControlCodeGen_DW.dm_angle_math > 1.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[2] +
      1.0F;
  } else if (SwerveControlCodeGen_DW.dm_angle_math < -2.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[2] -
      2.0F;
  } else {
    SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_2;
  }

  SwerveControlCodeGen_DW.vx_i = SwerveControlCodeGen_DW.dm_angle_math;
  SwerveControlCodeGen_DW.PrevY[2] = SwerveControlCodeGen_DW.dm_angle_math;
  SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_3 -
    SwerveControlCodeGen_DW.PrevY[3];
  if (SwerveControlCodeGen_DW.dm_angle_math > 1.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[3] +
      1.0F;
  } else if (SwerveControlCodeGen_DW.dm_angle_math < -2.0F) {
    SwerveControlCodeGen_DW.dm_angle_math = SwerveControlCodeGen_DW.PrevY[3] -
      2.0F;
  } else {
    SwerveControlCodeGen_DW.dm_angle_math = rtb_dji_ref_idx_3;
  }

  SwerveControlCodeGen_DW.PrevY[3] = SwerveControlCodeGen_DW.dm_angle_math;

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'
  //   Constant: '<Root>/Constant3'
  //   RateLimiter: '<Root>/Rate Limiter'
  //   SignalConversion generated from: '<S7>/ SFunction '

  rtb_dji_ref_idx_0 = SwerveControlCodeGen_DW.rtb_xhat_idx_0 -
    dm_angle_math_idx_0;
  rtb_dji_ref_idx_1 = rtb_xhat_h_idx_0 - SwerveControlCodeGen_DW.target_speed;
  rtb_dji_ref_idx_2 = rtb_xhat_b_idx_0 - SwerveControlCodeGen_DW.vx_i;
  rtb_dji_ref_idx_3 = rtb_xhat_l_idx_0 - SwerveControlCodeGen_DW.dm_angle_math;
  SwerveControlCodeGen_DW.Saturation = (((rtb_dji_ref_idx_0 + rtb_dji_ref_idx_1)
    + rtb_dji_ref_idx_2) + rtb_dji_ref_idx_3) / 4.0F;
  rtb_dji_ref_idx_0 = std::fmin(std::fmax((rtb_dji_ref_idx_0 -
    SwerveControlCodeGen_DW.Saturation) * -30.0F / 1080.0F, -0.1F), 0.1F);

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   RateLimiter: '<Root>/Rate Limiter'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  vx_i_tmp = dm_angle_math_idx_0 * 1000.0F;
  SwerveControlCodeGen_DW.TSamp[0] = vx_i_tmp;

  // Sum: '<S5>/Diff' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //   UnitDelay: '<S5>/UD'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/Diff':
  //
  //   Add in CPU
  //
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_DW.Diff[0] = vx_i_tmp -
    SwerveControlCodeGen_DW.UD_DSTATE[0];

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'
  //   Constant: '<Root>/Constant3'

  rtb_dji_ref_idx_1 = std::fmin(std::fmax((rtb_dji_ref_idx_1 -
    SwerveControlCodeGen_DW.Saturation) * -30.0F / 1080.0F, -0.1F), 0.1F);

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   RateLimiter: '<Root>/Rate Limiter'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  vx_i_tmp = SwerveControlCodeGen_DW.target_speed * 1000.0F;
  SwerveControlCodeGen_DW.TSamp[1] = vx_i_tmp;

  // Sum: '<S5>/Diff' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //   UnitDelay: '<S5>/UD'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/Diff':
  //
  //   Add in CPU
  //
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_DW.Diff[1] = vx_i_tmp -
    SwerveControlCodeGen_DW.UD_DSTATE[1];

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'
  //   Constant: '<Root>/Constant3'

  rtb_dji_ref_idx_2 = std::fmin(std::fmax((rtb_dji_ref_idx_2 -
    SwerveControlCodeGen_DW.Saturation) * -30.0F / 1080.0F, -0.1F), 0.1F);

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   RateLimiter: '<Root>/Rate Limiter'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  vx_i_tmp = SwerveControlCodeGen_DW.vx_i * 1000.0F;
  SwerveControlCodeGen_DW.TSamp[2] = vx_i_tmp;

  // Sum: '<S5>/Diff' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //   UnitDelay: '<S5>/UD'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/Diff':
  //
  //   Add in CPU
  //
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_DW.Diff[2] = vx_i_tmp -
    SwerveControlCodeGen_DW.UD_DSTATE[2];

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'

  rtb_dji_ref_idx_3 = (rtb_dji_ref_idx_3 - SwerveControlCodeGen_DW.Saturation) *
    -30.0F / 1080.0F;

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   RateLimiter: '<Root>/Rate Limiter'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  vx_i_tmp = SwerveControlCodeGen_DW.dm_angle_math * 1000.0F;

  // DiscreteFilter: '<Root>/Discrete Filter' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //   Sum: '<S5>/Diff'
  //   UnitDelay: '<S5>/UD'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/Diff':
  //
  //   Add in CPU
  //
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  rtb_Saturation = SwerveControlCodeGen_DW.Diff[0] - -0.3F *
    SwerveControlCodeGen_DW.DiscreteFilter_states[0];
  rtb_Saturation_n = SwerveControlCodeGen_DW.Diff[1] - -0.3F *
    SwerveControlCodeGen_DW.DiscreteFilter_states[1];
  rtb_Saturation_o = SwerveControlCodeGen_DW.Diff[2] - -0.3F *
    SwerveControlCodeGen_DW.DiscreteFilter_states[2];
  rtb_Saturation_b = (vx_i_tmp - SwerveControlCodeGen_DW.UD_DSTATE[3]) - -0.3F *
    SwerveControlCodeGen_DW.DiscreteFilter_states[3];

  // MATLAB Function: '<Root>/MATLAB Function3' incorporates:
  //   Inport generated from: '<Root>/In Bus Element1'
  //   MATLAB Function: '<Root>/MATLAB Function2'

  if (static_cast<bool>(static_cast<int32_t>
                        (SwerveControlCodeGen_DW.p_prev_not_empty) ^ 1)) {
    SwerveControlCodeGen_DW.p_prev_not_empty = true;
    SwerveControlCodeGen_DW.homing = true;
    SwerveControlCodeGen_DW.p_prev_m = std::fmin(std::fmax
      (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[0], -12.5F), 12.5F);
    SwerveControlCodeGen_DW.p_prev[0] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.p_cmd[0] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.dm_ref[0] = 0.0F;
    SwerveControlCodeGen_DW.p_prev_m = std::fmin(std::fmax
      (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[1], -12.5F), 12.5F);
    SwerveControlCodeGen_DW.p_prev[1] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.p_cmd[1] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.dm_ref[1] = 0.0F;
    SwerveControlCodeGen_DW.p_prev_m = std::fmin(std::fmax
      (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[2], -12.5F), 12.5F);
    SwerveControlCodeGen_DW.p_prev[2] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.p_cmd[2] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.dm_ref[2] = 0.0F;
    SwerveControlCodeGen_DW.p_prev_m = std::fmin(std::fmax
      (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[3], -12.5F), 12.5F);
    SwerveControlCodeGen_DW.p_prev[3] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.p_cmd[3] = SwerveControlCodeGen_DW.p_prev_m;
    SwerveControlCodeGen_DW.dm_ref[3] = 0.0F;
  } else {
    if (SwerveControlCodeGen_DW.homing) {
      SwerveControlCodeGen_DW.Diff[0] = std::abs
        (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[0]);
      SwerveControlCodeGen_DW.Diff[1] = std::abs
        (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[1]);
      SwerveControlCodeGen_DW.Diff[2] = std::abs
        (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[2]);
      SwerveControlCodeGen_DW.Diff[3] = std::abs
        (SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[3]);
      b_y = true;
      SwerveControlCodeGen_DW.k = 0;
      exitg1 = false;
      while ((!exitg1) && (SwerveControlCodeGen_DW.k < 4)) {
        if (SwerveControlCodeGen_DW.Diff[SwerveControlCodeGen_DW.k] > 0.05F) {
          b_y = false;
          exitg1 = true;
        } else {
          SwerveControlCodeGen_DW.k++;
        }
      }

      SwerveControlCodeGen_DW.homing = static_cast<int32_t>(b_y) ^ 1;
    }

    if (SwerveControlCodeGen_DW.homing) {
      SwerveControlCodeGen_DW.Diff[0] = 0.0F;
      SwerveControlCodeGen_DW.Diff[1] = 0.0F;
      SwerveControlCodeGen_DW.Diff[2] = 0.0F;
      SwerveControlCodeGen_DW.Diff[3] = 0.0F;
      SwerveControlCodeGen_DW.rate = 1;
    } else {
      SwerveControlCodeGen_DW.Diff[0] = SwerveControlCodeGen_DW.dm_ref[0];
      SwerveControlCodeGen_DW.Diff[1] = SwerveControlCodeGen_DW.dm_ref[1];
      SwerveControlCodeGen_DW.Diff[2] = SwerveControlCodeGen_DW.dm_ref[2];
      SwerveControlCodeGen_DW.Diff[3] = SwerveControlCodeGen_DW.dm_ref[3];
      SwerveControlCodeGen_DW.rate = 10;
    }

    for (SwerveControlCodeGen_DW.k = 0; SwerveControlCodeGen_DW.k < 4;
         SwerveControlCodeGen_DW.k++) {
      SwerveControlCodeGen_DW.p_prev_m =
        SwerveControlCodeGen_DW.p_prev[SwerveControlCodeGen_DW.k];
      SwerveControlCodeGen_DW.Saturation = std::fmin(std::fmax(std::fmin(std::
        fmax(SwerveControlCodeGen_DW.Diff[SwerveControlCodeGen_DW.k], -12.5F),
        12.5F) - SwerveControlCodeGen_DW.p_prev_m, -static_cast<float>
        (SwerveControlCodeGen_DW.rate) * 0.001F), static_cast<float>
        (SwerveControlCodeGen_DW.rate) * 0.001F) +
        SwerveControlCodeGen_DW.p_prev_m;
      SwerveControlCodeGen_DW.p_cmd[SwerveControlCodeGen_DW.k] =
        SwerveControlCodeGen_DW.Saturation;
      SwerveControlCodeGen_DW.p_prev_m = (SwerveControlCodeGen_DW.Saturation -
        SwerveControlCodeGen_DW.p_prev_m) * 0.4F / 0.001F;
      SwerveControlCodeGen_DW.dm_ref[SwerveControlCodeGen_DW.k] =
        SwerveControlCodeGen_DW.p_prev_m;
      SwerveControlCodeGen_DW.Chassis_Input_Bus_dm_pos =
        SwerveControlCodeGen_U.Chassis_Input_Bus_dm_pos[SwerveControlCodeGen_DW.k];
      if ((SwerveControlCodeGen_DW.Chassis_Input_Bus_dm_pos >= 12.5F) &&
          (SwerveControlCodeGen_DW.p_prev_m > 0.0F)) {
        SwerveControlCodeGen_DW.dm_ref[SwerveControlCodeGen_DW.k] = 0.0F;
      } else if ((SwerveControlCodeGen_DW.Chassis_Input_Bus_dm_pos <= -12.5F) &&
                 (SwerveControlCodeGen_DW.p_prev_m < 0.0F)) {
        SwerveControlCodeGen_DW.dm_ref[SwerveControlCodeGen_DW.k] = 0.0F;
      }

      SwerveControlCodeGen_DW.p_prev[SwerveControlCodeGen_DW.k] =
        SwerveControlCodeGen_DW.Saturation;
    }
  }

  // End of MATLAB Function: '<Root>/MATLAB Function3'

  // Sum: '<S17>/Add' incorporates:
  //   Gain: '<S17>/Gain1'
  //   Sum: '<S17>/Add1'
  //   UnitDelay: '<S17>/Unit Delay'

  SwerveControlCodeGen_DW.p_prev_m = 21.8614597F *
    SwerveControlCodeGen_DW.Subtract + SwerveControlCodeGen_DW.UnitDelay_DSTATE
    [1];

  // Sum: '<S10>/Sum' incorporates:
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S16>/Gain'
  //   Gain: '<S16>/Gain1'
  //   Sum: '<S16>/Sum'
  //   Sum: '<S16>/Sum1'
  //   Sum: '<S17>/Add'

  SwerveControlCodeGen_DW.Saturation = (((dm_angle_math_idx_0 -
    SwerveControlCodeGen_DW.rtb_xhat_idx_0) * 50.0F -
    SwerveControlCodeGen_DW.p_prev_m) * 0.00092592591F + 0.7F * rtb_Saturation *
    0.000934579468F) + rtb_dji_ref_idx_0;

  // Saturate: '<S18>/Saturation'
  if (SwerveControlCodeGen_DW.Saturation > 10.0F) {
    SwerveControlCodeGen_DW.Saturation = 10.0F;
  } else if (SwerveControlCodeGen_DW.Saturation < -10.0F) {
    SwerveControlCodeGen_DW.Saturation = -10.0F;
  }

  // End of Saturate: '<S18>/Saturation'

  // Sum: '<S28>/Add' incorporates:
  //   Gain: '<S28>/Gain1'
  //   Sum: '<S28>/Add1'
  //   UnitDelay: '<S28>/Unit Delay'

  SwerveControlCodeGen_DW.rtb_xhat_idx_0 = 21.8614597F *
    SwerveControlCodeGen_DW.Subtract_c +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_p[1];

  // Sum: '<S21>/Sum' incorporates:
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S27>/Gain'
  //   Gain: '<S27>/Gain1'
  //   Sum: '<S27>/Sum'
  //   Sum: '<S27>/Sum1'
  //   Sum: '<S28>/Add'

  SwerveControlCodeGen_DW.target_speed = (((SwerveControlCodeGen_DW.target_speed
    - rtb_xhat_h_idx_0) * 50.0F - SwerveControlCodeGen_DW.rtb_xhat_idx_0) *
    0.00092592591F + 0.7F * rtb_Saturation_n * 0.000934579468F) +
    rtb_dji_ref_idx_1;

  // Saturate: '<S29>/Saturation'
  if (SwerveControlCodeGen_DW.target_speed > 10.0F) {
    SwerveControlCodeGen_DW.target_speed = 10.0F;
  } else if (SwerveControlCodeGen_DW.target_speed < -10.0F) {
    SwerveControlCodeGen_DW.target_speed = -10.0F;
  }

  // End of Saturate: '<S29>/Saturation'

  // Sum: '<S39>/Add' incorporates:
  //   Gain: '<S39>/Gain1'
  //   Sum: '<S39>/Add1'
  //   UnitDelay: '<S39>/Unit Delay'

  rtb_xhat_h_idx_0 = 21.8614597F * SwerveControlCodeGen_DW.Subtract_j +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_m[1];

  // Sum: '<S32>/Sum' incorporates:
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S38>/Gain'
  //   Gain: '<S38>/Gain1'
  //   Sum: '<S38>/Sum'
  //   Sum: '<S38>/Sum1'
  //   Sum: '<S39>/Add'

  SwerveControlCodeGen_DW.vx_i = (((SwerveControlCodeGen_DW.vx_i -
    rtb_xhat_b_idx_0) * 50.0F - rtb_xhat_h_idx_0) * 0.00092592591F + 0.7F *
    rtb_Saturation_o * 0.000934579468F) + rtb_dji_ref_idx_2;

  // Saturate: '<S40>/Saturation'
  if (SwerveControlCodeGen_DW.vx_i > 10.0F) {
    SwerveControlCodeGen_DW.vx_i = 10.0F;
  } else if (SwerveControlCodeGen_DW.vx_i < -10.0F) {
    SwerveControlCodeGen_DW.vx_i = -10.0F;
  }

  // End of Saturate: '<S40>/Saturation'

  // Sum: '<S50>/Add' incorporates:
  //   Gain: '<S50>/Gain1'
  //   Sum: '<S50>/Add1'
  //   UnitDelay: '<S50>/Unit Delay'

  rtb_xhat_b_idx_0 = 21.8614597F * SwerveControlCodeGen_DW.Sum +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_mk[1];

  // Sum: '<S43>/Sum' incorporates:
  //   Constant: '<Root>/Constant3'
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S49>/Gain'
  //   Gain: '<S49>/Gain1'
  //   MATLAB Function: '<Root>/MATLAB Function'
  //   RateLimiter: '<Root>/Rate Limiter'
  //   Sum: '<S49>/Sum'
  //   Sum: '<S49>/Sum1'
  //   Sum: '<S50>/Add'

  rtb_dji_ref_idx_3 = (((SwerveControlCodeGen_DW.dm_angle_math -
    rtb_xhat_l_idx_0) * 50.0F - rtb_xhat_b_idx_0) * 0.00092592591F + 0.7F *
                       rtb_Saturation_b * 0.000934579468F) + std::fmin(std::fmax
    (rtb_dji_ref_idx_3, -0.1F), 0.1F);

  // Saturate: '<S51>/Saturation'
  if (rtb_dji_ref_idx_3 > 10.0F) {
    rtb_dji_ref_idx_3 = 10.0F;
  } else if (rtb_dji_ref_idx_3 < -10.0F) {
    rtb_dji_ref_idx_3 = -10.0F;
  }

  // End of Saturate: '<S51>/Saturation'

  // Sum: '<S17>/Add1' incorporates:
  //   Gain: '<S17>/Gain2'
  //   UnitDelay: '<S17>/Unit Delay'

  rtb_xhat_l_idx_0 = 0.001F * SwerveControlCodeGen_DW.UnitDelay_DSTATE[1] +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE[0];

  // Update for UnitDelay: '<S17>/Unit Delay' incorporates:
  //   Delay: '<S10>/Delay'
  //   Gain: '<S17>/Gain3'
  //   Gain: '<S17>/Gain4'
  //   Sum: '<S17>/Add1'

  SwerveControlCodeGen_DW.UnitDelay_DSTATE[0] = (1.08F *
    SwerveControlCodeGen_DW.Delay_DSTATE_b[0U] + 0.295712411F *
    SwerveControlCodeGen_DW.Subtract) + rtb_xhat_l_idx_0;

  // Sum: '<S28>/Add1' incorporates:
  //   Gain: '<S28>/Gain2'
  //   UnitDelay: '<S28>/Unit Delay'

  rtb_xhat_l_idx_0 = 0.001F * SwerveControlCodeGen_DW.UnitDelay_DSTATE_p[1] +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_p[0];

  // Update for UnitDelay: '<S17>/Unit Delay'
  SwerveControlCodeGen_DW.UnitDelay_DSTATE[1] = SwerveControlCodeGen_DW.p_prev_m;

  // Update for UnitDelay: '<S28>/Unit Delay' incorporates:
  //   Delay: '<S21>/Delay'
  //   Gain: '<S28>/Gain3'
  //   Gain: '<S28>/Gain4'
  //   Sum: '<S28>/Add1'

  SwerveControlCodeGen_DW.UnitDelay_DSTATE_p[0] = (1.08F *
    SwerveControlCodeGen_DW.Delay_DSTATE_g[0U] + 0.295712411F *
    SwerveControlCodeGen_DW.Subtract_c) + rtb_xhat_l_idx_0;

  // Sum: '<S39>/Add1' incorporates:
  //   Gain: '<S39>/Gain2'
  //   UnitDelay: '<S39>/Unit Delay'

  rtb_xhat_l_idx_0 = 0.001F * SwerveControlCodeGen_DW.UnitDelay_DSTATE_m[1] +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_m[0];

  // Update for UnitDelay: '<S28>/Unit Delay'
  SwerveControlCodeGen_DW.UnitDelay_DSTATE_p[1] =
    SwerveControlCodeGen_DW.rtb_xhat_idx_0;

  // Update for UnitDelay: '<S39>/Unit Delay' incorporates:
  //   Delay: '<S32>/Delay'
  //   Gain: '<S39>/Gain3'
  //   Gain: '<S39>/Gain4'
  //   Sum: '<S39>/Add1'

  SwerveControlCodeGen_DW.UnitDelay_DSTATE_m[0] = (1.08F *
    SwerveControlCodeGen_DW.Delay_DSTATE_l[0U] + 0.295712411F *
    SwerveControlCodeGen_DW.Subtract_j) + rtb_xhat_l_idx_0;

  // Sum: '<S50>/Add1' incorporates:
  //   Gain: '<S50>/Gain2'
  //   UnitDelay: '<S50>/Unit Delay'

  rtb_xhat_l_idx_0 = 0.001F * SwerveControlCodeGen_DW.UnitDelay_DSTATE_mk[1] +
    SwerveControlCodeGen_DW.UnitDelay_DSTATE_mk[0];

  // Update for UnitDelay: '<S39>/Unit Delay'
  SwerveControlCodeGen_DW.UnitDelay_DSTATE_m[1] = rtb_xhat_h_idx_0;

  // Update for UnitDelay: '<S50>/Unit Delay' incorporates:
  //   Delay: '<S43>/Delay'
  //   Gain: '<S50>/Gain3'
  //   Gain: '<S50>/Gain4'
  //   Sum: '<S50>/Add1'

  SwerveControlCodeGen_DW.UnitDelay_DSTATE_mk[0] = (1.08F *
    SwerveControlCodeGen_DW.Delay_DSTATE[0U] + 0.295712411F *
    SwerveControlCodeGen_DW.Sum) + rtb_xhat_l_idx_0;
  SwerveControlCodeGen_DW.UnitDelay_DSTATE_mk[1] = rtb_xhat_b_idx_0;

  // Update for Delay: '<S43>/Delay'
  SwerveControlCodeGen_DW.Delay_DSTATE[0] =
    SwerveControlCodeGen_DW.Delay_DSTATE[1];
  SwerveControlCodeGen_DW.Delay_DSTATE[1] = rtb_dji_ref_idx_3;

  // Update for Delay: '<S32>/Delay'
  SwerveControlCodeGen_DW.Delay_DSTATE_l[0] =
    SwerveControlCodeGen_DW.Delay_DSTATE_l[1];
  SwerveControlCodeGen_DW.Delay_DSTATE_l[1] = SwerveControlCodeGen_DW.vx_i;

  // Update for Delay: '<S21>/Delay'
  SwerveControlCodeGen_DW.Delay_DSTATE_g[0] =
    SwerveControlCodeGen_DW.Delay_DSTATE_g[1];
  SwerveControlCodeGen_DW.Delay_DSTATE_g[1] =
    SwerveControlCodeGen_DW.target_speed;

  // Update for Delay: '<S10>/Delay'
  SwerveControlCodeGen_DW.Delay_DSTATE_b[0] =
    SwerveControlCodeGen_DW.Delay_DSTATE_b[1];
  SwerveControlCodeGen_DW.Delay_DSTATE_b[1] = SwerveControlCodeGen_DW.Saturation;

  // Outport generated from: '<Root>/Out Bus Element1'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dji_current[0] =
    SwerveControlCodeGen_DW.Saturation;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dji_current[1] =
    SwerveControlCodeGen_DW.target_speed;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dji_current[2] =
    SwerveControlCodeGen_DW.vx_i;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dji_current[3] = rtb_dji_ref_idx_3;

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_DW.UD_DSTATE[0] = SwerveControlCodeGen_DW.TSamp[0];

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_DW.DiscreteFilter_states[0] = rtb_Saturation;

  // Outport generated from: '<Root>/Out Bus Element'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_p_cmd[0] =
    SwerveControlCodeGen_DW.p_cmd[0];

  // Outport generated from: '<Root>/Out Bus Element2'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_v_des[0] =
    SwerveControlCodeGen_DW.dm_ref[0];

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_DW.UD_DSTATE[1] = SwerveControlCodeGen_DW.TSamp[1];

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_DW.DiscreteFilter_states[1] = rtb_Saturation_n;

  // Outport generated from: '<Root>/Out Bus Element'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_p_cmd[1] =
    SwerveControlCodeGen_DW.p_cmd[1];

  // Outport generated from: '<Root>/Out Bus Element2'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_v_des[1] =
    SwerveControlCodeGen_DW.dm_ref[1];

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_DW.UD_DSTATE[2] = SwerveControlCodeGen_DW.TSamp[2];

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_DW.DiscreteFilter_states[2] = rtb_Saturation_o;

  // Outport generated from: '<Root>/Out Bus Element'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_p_cmd[2] =
    SwerveControlCodeGen_DW.p_cmd[2];

  // Outport generated from: '<Root>/Out Bus Element2'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_v_des[2] =
    SwerveControlCodeGen_DW.dm_ref[2];

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_DW.UD_DSTATE[3] = vx_i_tmp;

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_DW.DiscreteFilter_states[3] = rtb_Saturation_b;

  // Outport generated from: '<Root>/Out Bus Element'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_p_cmd[3] =
    SwerveControlCodeGen_DW.p_cmd[3];

  // Outport generated from: '<Root>/Out Bus Element2'
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_v_des[3] =
    SwerveControlCodeGen_DW.dm_ref[3];
}

// Model initialize function
void SwerveController::initialize()
{
  // ConstCode for Outport generated from: '<Root>/Out Bus Element3' incorporates:
  //   Constant: '<Root>/Constant4'

  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kp[0] = 3.0F;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kp[1] = 3.0F;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kp[2] = 3.0F;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kp[3] = 3.0F;

  // ConstCode for Outport generated from: '<Root>/Out Bus Element4' incorporates:
  //   Constant: '<Root>/Constant5'

  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kd[0] = 0.1F;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kd[1] = 0.1F;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kd[2] = 0.1F;
  SwerveControlCodeGen_Y.Chassis_Output_Bus_dm_kd[3] = 0.1F;
}

// Model terminate function
void SwerveController::terminate()
{
  // (no terminate code required)
}

// Constructor
SwerveController::SwerveController():
  SwerveControlCodeGen_U(),
  SwerveControlCodeGen_Y(),
  SwerveControlCodeGen_DW()
{
  // Currently there is no constructor body generated.
}

// Destructor
// Currently there is no destructor body generated.
SwerveController::~SwerveController() = default;

//
// File trailer for generated code.
//
// [EOF]
//
