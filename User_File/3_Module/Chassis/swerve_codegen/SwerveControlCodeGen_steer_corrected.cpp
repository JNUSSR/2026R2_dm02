//
// Sponsored License - for use in support of a program or activity
// sponsored by MathWorks.  Not for government, commercial or other
// non-sponsored organizational use.
//
// File: SwerveControlCodeGen_steer_corrected.cpp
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
#include "SwerveControlCodeGen_steer_corrected.h"
#include <cmath>
#include "SwerveControlCodeGen_steer_corrected_private.h"
#include <stdbool.h>
#include <stdint.h>
#include "cmath"
#include "rt_defines.h"

float rt_hypotf_snf(float u0, float u1)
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
  } else if (std::isnan(b)) {
    y = (rtNaNF);
  } else {
    y = a * 1.41421354F;
  }

  return y;
}

float rt_atan2f_snf(float u0, float u1)
{
  float y;
  if (static_cast<bool>(std::isnan(u0) | std::isnan(u1))) {
    y = (rtNaNF);
  } else if (static_cast<bool>(std::isinf(u0) & std::isinf(u1))) {
    int32_t tmp;
    int32_t tmp_0;
    if (u0 > 0.0F) {
      tmp = 1;
    } else {
      tmp = -1;
    }

    if (u1 > 0.0F) {
      tmp_0 = 1;
    } else {
      tmp_0 = -1;
    }

    y = std::atan2(static_cast<float>(tmp), static_cast<float>(tmp_0));
  } else if (u1 == 0.0F) {
    if (u0 > 0.0F) {
      y = RT_PIF / 2.0F;
    } else if (u0 < 0.0F) {
      y = -(RT_PIF / 2.0F);
    } else {
      y = 0.0F;
    }
  } else {
    y = std::atan2(u0, u1);
  }

  return y;
}

// Model step function
void SwerveController::step()
{
  float old_position_idx_0;
  float old_position_idx_1;
  float old_position_idx_2;
  float old_position_idx_3;
  float rtb_Subtract;
  float rtb_Subtract_g;
  float rtb_Subtract_jp;
  float rtb_Sum;
  float rtb_xhat_b_idx_0;
  float rtb_xhat_h_idx_0;
  float rtb_xhat_idx_0;
  float rtb_xhat_l_idx_0;
  uint32_t qY;
  bool tied;
  static const float d_y[4]{ 0.34F, -0.34F, -0.34F, 0.34F };

  static const float c_x[4]{ 0.34F, 0.34F, -0.34F, -0.34F };

  bool exitg1;

  // Sum: '<S15>/Subtract' incorporates:
  //   Gain: '<S15>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S15>/Unit Delay'

  rtb_Subtract = SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dji_vel[0] -
    (0.0F * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[1] +
     SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[0]);

  // Sum: '<S15>/Add' incorporates:
  //   Gain: '<S15>/Gain1'
  //   UnitDelay: '<S15>/Unit Delay'

  rtb_xhat_idx_0 = 0.273850977F * rtb_Subtract +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[0];

  // Sum: '<S26>/Subtract' incorporates:
  //   Gain: '<S26>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S26>/Unit Delay'

  rtb_Subtract_jp = SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dji_vel[1]
    - (0.0F * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[1] +
       SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[0]);

  // Sum: '<S26>/Add' incorporates:
  //   Gain: '<S26>/Gain1'
  //   UnitDelay: '<S26>/Unit Delay'

  rtb_xhat_h_idx_0 = 0.273850977F * rtb_Subtract_jp +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[0];

  // Sum: '<S37>/Subtract' incorporates:
  //   Gain: '<S37>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S37>/Unit Delay'

  rtb_Subtract_g = SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dji_vel[2]
    - (0.0F * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[1] +
       SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[0]);

  // Sum: '<S37>/Add' incorporates:
  //   Gain: '<S37>/Gain1'
  //   UnitDelay: '<S37>/Unit Delay'

  rtb_xhat_b_idx_0 = 0.273850977F * rtb_Subtract_g +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[0];

  // Sum: '<S48>/Subtract' incorporates:
  //   Gain: '<S48>/Gain'
  //   Inport generated from: '<Root>/In Bus Element2'
  //   UnitDelay: '<S48>/Unit Delay'

  rtb_Sum = SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dji_vel[3] - (0.0F
    * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[1] +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[0]);

  // Sum: '<S48>/Add' incorporates:
  //   Gain: '<S48>/Gain1'
  //   UnitDelay: '<S48>/Unit Delay'

  rtb_xhat_l_idx_0 = 0.273850977F * rtb_Sum +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[0];

  // MATLAB Function: '<Root>/Swerve Control' incorporates:
  //   Constant: '<Root>/Steering Offset'
  //   Inport generated from: '<Root>/In Bus Element1'
  //   Inport generated from: '<Root>/In Bus Element'

  if (static_cast<bool>(static_cast<int32_t>
                        (SwerveControlCodeGen_steer_c_DW.position_not_empty) ^ 1))
  {
    SwerveControlCodeGen_steer_c_DW.position_not_empty = true;
    SwerveControlCodeGen_steer_c_DW.homed = false;
    SwerveControlCodeGen_steer_c_DW.dwell = 0U;
    SwerveControlCodeGen_steer_c_DW.position[0] =
      SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[0];
    SwerveControlCodeGen_steer_c_DW.target[0] = 0.0F;
    SwerveControlCodeGen_steer_c_DW.holding[0] = true;
    SwerveControlCodeGen_steer_c_DW.drive[0] = 0.0F;

    // Outport generated from: '<Root>/Out Bus Element2' incorporates:
    //   Inport generated from: '<Root>/In Bus Element1'

    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[0] = 0.0F;
    SwerveControlCodeGen_steer_c_DW.position[1] =
      SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[1];
    SwerveControlCodeGen_steer_c_DW.target[1] = 0.0F;
    SwerveControlCodeGen_steer_c_DW.holding[1] = true;
    SwerveControlCodeGen_steer_c_DW.drive[1] = 0.0F;

    // Outport generated from: '<Root>/Out Bus Element2' incorporates:
    //   Inport generated from: '<Root>/In Bus Element1'

    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[1] = 0.0F;
    SwerveControlCodeGen_steer_c_DW.position[2] =
      SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[2];
    SwerveControlCodeGen_steer_c_DW.target[2] = 0.0F;
    SwerveControlCodeGen_steer_c_DW.holding[2] = true;
    SwerveControlCodeGen_steer_c_DW.drive[2] = 0.0F;

    // Outport generated from: '<Root>/Out Bus Element2' incorporates:
    //   Inport generated from: '<Root>/In Bus Element1'

    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[2] = 0.0F;
    SwerveControlCodeGen_steer_c_DW.position[3] =
      SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[3];
    SwerveControlCodeGen_steer_c_DW.target[3] = 0.0F;
    SwerveControlCodeGen_steer_c_DW.holding[3] = true;
    SwerveControlCodeGen_steer_c_DW.drive[3] = 0.0F;

    // Outport generated from: '<Root>/Out Bus Element2' incorporates:
    //   Inport generated from: '<Root>/In Bus Element1'

    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[3] = 0.0F;
  } else {
    old_position_idx_0 = SwerveControlCodeGen_steer_c_DW.position[0];
    SwerveControlCodeGen_steer_c_DW.theta_actual[0] =
      -(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[0] - 0.026F);
    old_position_idx_1 = SwerveControlCodeGen_steer_c_DW.position[1];
    SwerveControlCodeGen_steer_c_DW.theta_actual[1] =
      -(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[1] - 0.0364F);
    old_position_idx_2 = SwerveControlCodeGen_steer_c_DW.position[2];
    SwerveControlCodeGen_steer_c_DW.theta_actual[2] =
      -(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[2] - 0.029F);
    old_position_idx_3 = SwerveControlCodeGen_steer_c_DW.position[3];
    SwerveControlCodeGen_steer_c_DW.theta_actual[3] =
      -(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[3] - -0.075F);
    if (static_cast<bool>(static_cast<int32_t>
                          (SwerveControlCodeGen_steer_c_DW.homed) ^ 1)) {
      if (std::abs(0.026F - SwerveControlCodeGen_steer_c_DW.position[0]) <=
          0.002F) {
        SwerveControlCodeGen_steer_c_DW.position[0] = 0.026F;
      } else {
        if (std::isnan(0.026F - SwerveControlCodeGen_steer_c_DW.position[0])) {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtNaNF);
        } else if (0.026F - SwerveControlCodeGen_steer_c_DW.position[0] < 0.0F)
        {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = -1.0F;
        } else {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (0.026F -
            SwerveControlCodeGen_steer_c_DW.position[0] > 0.0F);
        }

        SwerveControlCodeGen_steer_c_DW.position[0] +=
          SwerveControlCodeGen_steer_c_DW.continuity_cost * 0.002F;
      }

      if (std::abs(0.0364F - SwerveControlCodeGen_steer_c_DW.position[1]) <=
          0.002F) {
        SwerveControlCodeGen_steer_c_DW.position[1] = 0.0364F;
      } else {
        if (std::isnan(0.0364F - SwerveControlCodeGen_steer_c_DW.position[1])) {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtNaNF);
        } else if (0.0364F - SwerveControlCodeGen_steer_c_DW.position[1] < 0.0F)
        {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = -1.0F;
        } else {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (0.0364F -
            SwerveControlCodeGen_steer_c_DW.position[1] > 0.0F);
        }

        SwerveControlCodeGen_steer_c_DW.position[1] +=
          SwerveControlCodeGen_steer_c_DW.continuity_cost * 0.002F;
      }

      if (std::abs(0.029F - SwerveControlCodeGen_steer_c_DW.position[2]) <=
          0.002F) {
        SwerveControlCodeGen_steer_c_DW.position[2] = 0.029F;
      } else {
        if (std::isnan(0.029F - SwerveControlCodeGen_steer_c_DW.position[2])) {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtNaNF);
        } else if (0.029F - SwerveControlCodeGen_steer_c_DW.position[2] < 0.0F)
        {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = -1.0F;
        } else {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (0.029F -
            SwerveControlCodeGen_steer_c_DW.position[2] > 0.0F);
        }

        SwerveControlCodeGen_steer_c_DW.position[2] +=
          SwerveControlCodeGen_steer_c_DW.continuity_cost * 0.002F;
      }

      if (std::abs(-0.075F - SwerveControlCodeGen_steer_c_DW.position[3]) <=
          0.002F) {
        SwerveControlCodeGen_steer_c_DW.position[3] = -0.075F;
      } else {
        if (std::isnan(-0.075F - SwerveControlCodeGen_steer_c_DW.position[3])) {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtNaNF);
        } else if (-0.075F - SwerveControlCodeGen_steer_c_DW.position[3] < 0.0F)
        {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = -1.0F;
        } else {
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (-0.075F -
            SwerveControlCodeGen_steer_c_DW.position[3] > 0.0F);
        }

        SwerveControlCodeGen_steer_c_DW.position[3] +=
          SwerveControlCodeGen_steer_c_DW.continuity_cost * 0.002F;
      }

      tied = true;
      SwerveControlCodeGen_steer_c_DW.b_i = 0;
      exitg1 = false;
      while ((!exitg1) && (SwerveControlCodeGen_steer_c_DW.b_i < 4)) {
        if (static_cast<bool>(static_cast<int32_t>
                              (SwerveControlCodeGen_steer_c_DW.position[SwerveControlCodeGen_steer_c_DW.b_i]
              == SwerveControlCodeGen_ste_ConstP.SteeringOffset_Value[SwerveControlCodeGen_steer_c_DW.b_i])
                              ^ 1)) {
          tied = false;
          exitg1 = true;
        } else {
          SwerveControlCodeGen_steer_c_DW.b_i++;
        }
      }

      if (tied) {
        SwerveControlCodeGen_steer_c_DW.e[0] = std::abs
          (-(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[0] -
             0.026F));
        SwerveControlCodeGen_steer_c_DW.e[1] = std::abs
          (-(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[1] -
             0.0364F));
        SwerveControlCodeGen_steer_c_DW.e[2] = std::abs
          (-(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[2] -
             0.029F));
        SwerveControlCodeGen_steer_c_DW.e[3] = std::abs
          (-(SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_dm_pos[3] -
             -0.075F));
        SwerveControlCodeGen_steer_c_DW.b_i = 0;
        exitg1 = false;
        while ((!exitg1) && (SwerveControlCodeGen_steer_c_DW.b_i < 4)) {
          if (static_cast<bool>(static_cast<int32_t>
                                (SwerveControlCodeGen_steer_c_DW.e[SwerveControlCodeGen_steer_c_DW.b_i]
                <= 0.05F) ^ 1)) {
            tied = false;
            exitg1 = true;
          } else {
            SwerveControlCodeGen_steer_c_DW.b_i++;
          }
        }

        if (tied) {
          qY = SwerveControlCodeGen_steer_c_DW.dwell + /*MW:OvSatOk*/ 1U;
          if (SwerveControlCodeGen_steer_c_DW.dwell + 1U <
              SwerveControlCodeGen_steer_c_DW.dwell) {
            qY = UINT32_MAX;
          }

          SwerveControlCodeGen_steer_c_DW.dwell = qY;
        } else {
          SwerveControlCodeGen_steer_c_DW.dwell = 0U;
        }
      } else {
        SwerveControlCodeGen_steer_c_DW.dwell = 0U;
      }

      SwerveControlCodeGen_steer_c_DW.homed =
        (SwerveControlCodeGen_steer_c_DW.dwell >= 50U);
      SwerveControlCodeGen_steer_c_DW.drive[0] = 0.0F;
      SwerveControlCodeGen_steer_c_DW.drive[1] = 0.0F;
      SwerveControlCodeGen_steer_c_DW.drive[2] = 0.0F;
      SwerveControlCodeGen_steer_c_DW.drive[3] = 0.0F;
    } else {
      for (SwerveControlCodeGen_steer_c_DW.b_i = 0;
           SwerveControlCodeGen_steer_c_DW.b_i < 4;
           SwerveControlCodeGen_steer_c_DW.b_i++) {
        SwerveControlCodeGen_steer_c_DW.vx =
          SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_twist[0] -
          SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_twist[2] *
          d_y[SwerveControlCodeGen_steer_c_DW.b_i];
        SwerveControlCodeGen_steer_c_DW.vy =
          SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_twist[2] *
          c_x[SwerveControlCodeGen_steer_c_DW.b_i] +
          SwerveControlCodeGen_steer_co_U.Chassis_Input_Bus_twist[1];
        SwerveControlCodeGen_steer_c_DW.speed = rt_hypotf_snf
          (SwerveControlCodeGen_steer_c_DW.vx,
           SwerveControlCodeGen_steer_c_DW.vy);
        if (SwerveControlCodeGen_steer_c_DW.speed <= 0.01F) {
          SwerveControlCodeGen_steer_c_DW.holding[SwerveControlCodeGen_steer_c_DW.b_i]
            = true;
        } else if (SwerveControlCodeGen_steer_c_DW.speed >= 0.02F) {
          SwerveControlCodeGen_steer_c_DW.holding[SwerveControlCodeGen_steer_c_DW.b_i]
            = false;
        }

        SwerveControlCodeGen_steer_c_DW.error = 0.0F;
        if (static_cast<bool>(static_cast<int32_t>
                              (SwerveControlCodeGen_steer_c_DW.holding[SwerveControlCodeGen_steer_c_DW.b_i])
                              ^ 1)) {
          SwerveControlCodeGen_steer_c_DW.error = rt_atan2f_snf
            (SwerveControlCodeGen_steer_c_DW.vy,
             SwerveControlCodeGen_steer_c_DW.vx);
          SwerveControlCodeGen_steer_c_DW.vx =
            SwerveControlCodeGen_steer_c_DW.target[SwerveControlCodeGen_steer_c_DW.b_i];
          SwerveControlCodeGen_steer_c_DW.vy = 0.0F;
          SwerveControlCodeGen_steer_c_DW.continuing_k = 0;
          SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtInfF);
          for (SwerveControlCodeGen_steer_c_DW.k = 0;
               SwerveControlCodeGen_steer_c_DW.k < 9;
               SwerveControlCodeGen_steer_c_DW.k++) {
            SwerveControlCodeGen_steer_c_DW.candidate = (static_cast<float>
              (SwerveControlCodeGen_steer_c_DW.k) - 4.0F) * 3.14159274F +
              SwerveControlCodeGen_steer_c_DW.error;
            SwerveControlCodeGen_steer_c_DW.distance = std::abs
              (SwerveControlCodeGen_steer_c_DW.candidate -
               SwerveControlCodeGen_steer_c_DW.vx);
            if ((SwerveControlCodeGen_steer_c_DW.distance <
                 SwerveControlCodeGen_steer_c_DW.continuity_cost - 1.0E-6F) ||
                ((std::abs(SwerveControlCodeGen_steer_c_DW.distance -
                           SwerveControlCodeGen_steer_c_DW.continuity_cost) <=
                  1.0E-6F) && (std::abs
                               (SwerveControlCodeGen_steer_c_DW.candidate) < std::
                               abs(SwerveControlCodeGen_steer_c_DW.vy)))) {
              SwerveControlCodeGen_steer_c_DW.vy =
                SwerveControlCodeGen_steer_c_DW.candidate;
              SwerveControlCodeGen_steer_c_DW.continuing_k =
                SwerveControlCodeGen_steer_c_DW.k - 4;
              SwerveControlCodeGen_steer_c_DW.continuity_cost =
                SwerveControlCodeGen_steer_c_DW.distance;
            }
          }

          SwerveControlCodeGen_steer_c_DW.continuity_cost = 0.0F;
          SwerveControlCodeGen_steer_c_DW.k = 0;
          SwerveControlCodeGen_steer_c_DW.distance = (rtInfF);
          SwerveControlCodeGen_steer_c_DW.best_continuity = (rtInfF);
          for (SwerveControlCodeGen_steer_c_DW.b_k = 0;
               SwerveControlCodeGen_steer_c_DW.b_k < 9;
               SwerveControlCodeGen_steer_c_DW.b_k++) {
            SwerveControlCodeGen_steer_c_DW.candidate = (static_cast<float>
              (SwerveControlCodeGen_steer_c_DW.b_k) - 4.0F) * 3.14159274F +
              SwerveControlCodeGen_steer_c_DW.error;
            if (static_cast<bool>(static_cast<bool>(static_cast<int32_t>
                  (SwerveControlCodeGen_steer_c_DW.candidate < -6.28318548F) ^ 1)
                                  & static_cast<bool>(static_cast<int32_t>
                  (SwerveControlCodeGen_steer_c_DW.candidate > 6.28318548F) ^ 1)))
            {
              SwerveControlCodeGen_steer_c_DW.cost = std::abs
                (SwerveControlCodeGen_steer_c_DW.candidate -
                 SwerveControlCodeGen_steer_c_DW.theta_actual[SwerveControlCodeGen_steer_c_DW.b_i]);
              SwerveControlCodeGen_steer_c_DW.continuity = std::abs
                (SwerveControlCodeGen_steer_c_DW.candidate -
                 SwerveControlCodeGen_steer_c_DW.vx);
              tied = (std::abs(SwerveControlCodeGen_steer_c_DW.cost -
                               SwerveControlCodeGen_steer_c_DW.distance) <=
                      1.0E-6F);
              if ((static_cast<bool>((SwerveControlCodeGen_steer_c_DW.continuity
                     < SwerveControlCodeGen_steer_c_DW.best_continuity - 1.0E-6F)
                    & tied) | (SwerveControlCodeGen_steer_c_DW.cost <
                               SwerveControlCodeGen_steer_c_DW.distance -
                               1.0E-6F)) || (tied && (std::abs
                    (SwerveControlCodeGen_steer_c_DW.continuity -
                     SwerveControlCodeGen_steer_c_DW.best_continuity) <= 1.0E-6F)
                   && (std::abs(SwerveControlCodeGen_steer_c_DW.candidate) < std::
                       abs(SwerveControlCodeGen_steer_c_DW.continuity_cost)))) {
                SwerveControlCodeGen_steer_c_DW.continuity_cost =
                  SwerveControlCodeGen_steer_c_DW.candidate;
                SwerveControlCodeGen_steer_c_DW.k =
                  SwerveControlCodeGen_steer_c_DW.b_k - 4;
                SwerveControlCodeGen_steer_c_DW.distance =
                  SwerveControlCodeGen_steer_c_DW.cost;
                SwerveControlCodeGen_steer_c_DW.best_continuity =
                  SwerveControlCodeGen_steer_c_DW.continuity;
              }
            }
          }

          if ((std::abs(SwerveControlCodeGen_steer_c_DW.vy) <= 6.28318548F) &&
              (std::abs(SwerveControlCodeGen_steer_c_DW.vy -
                        SwerveControlCodeGen_steer_c_DW.theta_actual[SwerveControlCodeGen_steer_c_DW.b_i])
               - SwerveControlCodeGen_steer_c_DW.distance < 0.0872664601F)) {
            SwerveControlCodeGen_steer_c_DW.continuity_cost =
              SwerveControlCodeGen_steer_c_DW.vy;
            SwerveControlCodeGen_steer_c_DW.k =
              SwerveControlCodeGen_steer_c_DW.continuing_k;
          }

          SwerveControlCodeGen_steer_c_DW.continuing_k = 1;
          if (SwerveControlCodeGen_steer_c_DW.k -
              ((SwerveControlCodeGen_steer_c_DW.k >> 1) << 1) != 0) {
            SwerveControlCodeGen_steer_c_DW.continuing_k = -1;
          }

          SwerveControlCodeGen_steer_c_DW.target[SwerveControlCodeGen_steer_c_DW.b_i]
            = SwerveControlCodeGen_steer_c_DW.continuity_cost;
          SwerveControlCodeGen_steer_c_DW.error = std::abs
            (SwerveControlCodeGen_steer_c_DW.continuity_cost -
             SwerveControlCodeGen_steer_c_DW.theta_actual[SwerveControlCodeGen_steer_c_DW.b_i]);
          if (SwerveControlCodeGen_steer_c_DW.error <= 0.0872664601F) {
            SwerveControlCodeGen_steer_c_DW.error = 1.0F;
          } else if (SwerveControlCodeGen_steer_c_DW.error >= 1.57079637F) {
            SwerveControlCodeGen_steer_c_DW.error = 0.0F;
          } else {
            SwerveControlCodeGen_steer_c_DW.error = std::cos
              ((SwerveControlCodeGen_steer_c_DW.error - 0.0872664601F) /
               1.48352993F * 1.57079637F);
          }

          SwerveControlCodeGen_steer_c_DW.error = std::fmin(std::fmax
            (SwerveControlCodeGen_steer_c_DW.speed * static_cast<float>
             (SwerveControlCodeGen_steer_c_DW.continuing_k) *
             SwerveControlCodeGen_steer_c_DW.error * 19.2032089F / 0.05F,
             -800.0F), 800.0F);
        }

        SwerveControlCodeGen_steer_c_DW.speed = std::abs
          (SwerveControlCodeGen_steer_c_DW.drive[SwerveControlCodeGen_steer_c_DW.b_i]);
        SwerveControlCodeGen_steer_c_DW.vx = std::abs
          (SwerveControlCodeGen_steer_c_DW.error);
        SwerveControlCodeGen_steer_c_DW.continuity_cost =
          SwerveControlCodeGen_steer_c_DW.drive[SwerveControlCodeGen_steer_c_DW.b_i];
        if (SwerveControlCodeGen_steer_c_DW.continuity_cost *
            SwerveControlCodeGen_steer_c_DW.error < 0.0F) {
          SwerveControlCodeGen_steer_c_DW.vy =
            SwerveControlCodeGen_steer_c_DW.speed / 1000.0F;
          if (SwerveControlCodeGen_steer_c_DW.vy >= 0.001F) {
            if (std::isnan(SwerveControlCodeGen_steer_c_DW.continuity_cost)) {
              SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtNaNF);
            } else if (SwerveControlCodeGen_steer_c_DW.continuity_cost < 0.0F) {
              SwerveControlCodeGen_steer_c_DW.continuity_cost = -1.0F;
            } else {
              SwerveControlCodeGen_steer_c_DW.continuity_cost =
                (SwerveControlCodeGen_steer_c_DW.continuity_cost > 0.0F);
            }

            SwerveControlCodeGen_steer_c_DW.drive[SwerveControlCodeGen_steer_c_DW.b_i]
              = std::fmax(0.0F, SwerveControlCodeGen_steer_c_DW.speed - 1.0F) *
              SwerveControlCodeGen_steer_c_DW.continuity_cost;
          } else {
            if (SwerveControlCodeGen_steer_c_DW.error < 0.0F) {
              SwerveControlCodeGen_steer_c_DW.continuing_k = -1;
            } else {
              SwerveControlCodeGen_steer_c_DW.continuing_k =
                (SwerveControlCodeGen_steer_c_DW.error > 0.0F);
            }

            SwerveControlCodeGen_steer_c_DW.drive[SwerveControlCodeGen_steer_c_DW.b_i]
              = std::fmin(SwerveControlCodeGen_steer_c_DW.vx, (0.001F -
              SwerveControlCodeGen_steer_c_DW.vy) * 500.0F) * static_cast<float>
              (SwerveControlCodeGen_steer_c_DW.continuing_k);
          }
        } else if (SwerveControlCodeGen_steer_c_DW.vx >
                   SwerveControlCodeGen_steer_c_DW.speed) {
          if (SwerveControlCodeGen_steer_c_DW.error < 0.0F) {
            SwerveControlCodeGen_steer_c_DW.continuing_k = -1;
          } else {
            SwerveControlCodeGen_steer_c_DW.continuing_k =
              (SwerveControlCodeGen_steer_c_DW.error > 0.0F);
          }

          SwerveControlCodeGen_steer_c_DW.drive[SwerveControlCodeGen_steer_c_DW.b_i]
            = std::fmin(SwerveControlCodeGen_steer_c_DW.vx,
                        SwerveControlCodeGen_steer_c_DW.speed + 0.5F) *
            static_cast<float>(SwerveControlCodeGen_steer_c_DW.continuing_k);
        } else {
          if (std::isnan(SwerveControlCodeGen_steer_c_DW.continuity_cost)) {
            SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtNaNF);
          } else if (SwerveControlCodeGen_steer_c_DW.continuity_cost < 0.0F) {
            SwerveControlCodeGen_steer_c_DW.continuity_cost = -1.0F;
          } else {
            SwerveControlCodeGen_steer_c_DW.continuity_cost =
              (SwerveControlCodeGen_steer_c_DW.continuity_cost > 0.0F);
          }

          SwerveControlCodeGen_steer_c_DW.drive[SwerveControlCodeGen_steer_c_DW.b_i]
            = std::fmax(SwerveControlCodeGen_steer_c_DW.vx,
                        SwerveControlCodeGen_steer_c_DW.speed - 1.0F) *
            SwerveControlCodeGen_steer_c_DW.continuity_cost;
        }

        SwerveControlCodeGen_steer_c_DW.speed =
          SwerveControlCodeGen_ste_ConstP.SteeringOffset_Value[SwerveControlCodeGen_steer_c_DW.b_i]
          - SwerveControlCodeGen_steer_c_DW.target[SwerveControlCodeGen_steer_c_DW.b_i];
        SwerveControlCodeGen_steer_c_DW.vy =
          SwerveControlCodeGen_steer_c_DW.position[SwerveControlCodeGen_steer_c_DW.b_i];
        SwerveControlCodeGen_steer_c_DW.error =
          SwerveControlCodeGen_steer_c_DW.speed -
          SwerveControlCodeGen_steer_c_DW.vy;
        if (std::abs(SwerveControlCodeGen_steer_c_DW.error) <= 0.0100000007F) {
          SwerveControlCodeGen_steer_c_DW.position[SwerveControlCodeGen_steer_c_DW.b_i]
            = SwerveControlCodeGen_steer_c_DW.speed;
        } else {
          if (std::isnan(SwerveControlCodeGen_steer_c_DW.error)) {
            SwerveControlCodeGen_steer_c_DW.continuity_cost = (rtNaNF);
          } else if (SwerveControlCodeGen_steer_c_DW.error < 0.0F) {
            SwerveControlCodeGen_steer_c_DW.continuity_cost = -1.0F;
          } else {
            SwerveControlCodeGen_steer_c_DW.continuity_cost =
              (SwerveControlCodeGen_steer_c_DW.error > 0.0F);
          }

          SwerveControlCodeGen_steer_c_DW.position[SwerveControlCodeGen_steer_c_DW.b_i]
            = SwerveControlCodeGen_steer_c_DW.continuity_cost * 0.0100000007F +
            SwerveControlCodeGen_steer_c_DW.vy;
        }
      }
    }

    // Outport generated from: '<Root>/Out Bus Element2' incorporates:
    //   Constant: '<Root>/Steering Offset'
    //   Inport generated from: '<Root>/In Bus Element1'
    //   Inport generated from: '<Root>/In Bus Element'

    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[0] =
      (SwerveControlCodeGen_steer_c_DW.position[0] - old_position_idx_0) * 0.4F /
      0.001F;
    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[1] =
      (SwerveControlCodeGen_steer_c_DW.position[1] - old_position_idx_1) * 0.4F /
      0.001F;
    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[2] =
      (SwerveControlCodeGen_steer_c_DW.position[2] - old_position_idx_2) * 0.4F /
      0.001F;
    SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_v_des[3] =
      (SwerveControlCodeGen_steer_c_DW.position[3] - old_position_idx_3) * 0.4F /
      0.001F;
  }

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'
  //   Constant: '<Root>/Constant3'
  //   MATLAB Function: '<Root>/Swerve Control'
  //   SignalConversion generated from: '<S6>/ SFunction '

  SwerveControlCodeGen_steer_c_DW.e[0] = rtb_xhat_idx_0 -
    SwerveControlCodeGen_steer_c_DW.drive[0];
  SwerveControlCodeGen_steer_c_DW.e[1] = rtb_xhat_h_idx_0 -
    SwerveControlCodeGen_steer_c_DW.drive[1];
  SwerveControlCodeGen_steer_c_DW.e[2] = rtb_xhat_b_idx_0 -
    SwerveControlCodeGen_steer_c_DW.drive[2];
  SwerveControlCodeGen_steer_c_DW.e[3] = rtb_xhat_l_idx_0 -
    SwerveControlCodeGen_steer_c_DW.drive[3];
  SwerveControlCodeGen_steer_c_DW.speed = (((SwerveControlCodeGen_steer_c_DW.e[0]
    + SwerveControlCodeGen_steer_c_DW.e[1]) + SwerveControlCodeGen_steer_c_DW.e
    [2]) + SwerveControlCodeGen_steer_c_DW.e[3]) / 4.0F;
  SwerveControlCodeGen_steer_c_DW.e[0] = std::fmin(std::fmax
    ((SwerveControlCodeGen_steer_c_DW.e[0] -
      SwerveControlCodeGen_steer_c_DW.speed) * -30.0F / 1080.0F, -0.1F), 0.1F);

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  old_position_idx_0 = SwerveControlCodeGen_steer_c_DW.drive[0] * 1000.0F;
  old_position_idx_1 = old_position_idx_0;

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

  SwerveControlCodeGen_steer_c_DW.continuity_cost = old_position_idx_0 -
    SwerveControlCodeGen_steer_c_DW.UD_DSTATE[0];

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'
  //   Constant: '<Root>/Constant3'

  SwerveControlCodeGen_steer_c_DW.e[1] = std::fmin(std::fmax
    ((SwerveControlCodeGen_steer_c_DW.e[1] -
      SwerveControlCodeGen_steer_c_DW.speed) * -30.0F / 1080.0F, -0.1F), 0.1F);

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  old_position_idx_0 = SwerveControlCodeGen_steer_c_DW.drive[1] * 1000.0F;
  old_position_idx_2 = old_position_idx_0;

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

  SwerveControlCodeGen_steer_c_DW.vx = old_position_idx_0 -
    SwerveControlCodeGen_steer_c_DW.UD_DSTATE[1];

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'
  //   Constant: '<Root>/Constant3'

  SwerveControlCodeGen_steer_c_DW.e[2] = std::fmin(std::fmax
    ((SwerveControlCodeGen_steer_c_DW.e[2] -
      SwerveControlCodeGen_steer_c_DW.speed) * -30.0F / 1080.0F, -0.1F), 0.1F);

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  old_position_idx_0 = SwerveControlCodeGen_steer_c_DW.drive[2] * 1000.0F;
  old_position_idx_3 = old_position_idx_0;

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

  SwerveControlCodeGen_steer_c_DW.error = old_position_idx_0 -
    SwerveControlCodeGen_steer_c_DW.UD_DSTATE[2];

  // MATLAB Function: '<Root>/MATLAB Function' incorporates:
  //   Constant: '<Root>/Constant1'

  SwerveControlCodeGen_steer_c_DW.vy = (SwerveControlCodeGen_steer_c_DW.e[3] -
    SwerveControlCodeGen_steer_c_DW.speed) * -30.0F / 1080.0F;

  // SampleTimeMath: '<S5>/TSamp' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //
  old_position_idx_0 = SwerveControlCodeGen_steer_c_DW.drive[3] * 1000.0F;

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

  SwerveControlCodeGen_steer_c_DW.candidate =
    SwerveControlCodeGen_steer_c_DW.continuity_cost - -0.3F *
    SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[0];
  SwerveControlCodeGen_steer_c_DW.distance = SwerveControlCodeGen_steer_c_DW.vx
    - -0.3F * SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[1];
  SwerveControlCodeGen_steer_c_DW.best_continuity =
    SwerveControlCodeGen_steer_c_DW.error - -0.3F *
    SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[2];
  SwerveControlCodeGen_steer_c_DW.cost = (old_position_idx_0 -
    SwerveControlCodeGen_steer_c_DW.UD_DSTATE[3]) - -0.3F *
    SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[3];

  // Sum: '<S8>/Sum' incorporates:
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S14>/Gain'
  //   Gain: '<S14>/Gain1'
  //   Gain: '<S15>/Gain1'
  //   MATLAB Function: '<Root>/Swerve Control'
  //   Sum: '<S14>/Sum'
  //   Sum: '<S14>/Sum1'
  //   Sum: '<S15>/Add'
  //   UnitDelay: '<S15>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.speed =
    (((SwerveControlCodeGen_steer_c_DW.drive[0] - rtb_xhat_idx_0) * 50.0F -
      (21.8614597F * rtb_Subtract +
       SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[1])) * 0.00092592591F +
     0.7F * SwerveControlCodeGen_steer_c_DW.candidate * 0.000934579468F) +
    SwerveControlCodeGen_steer_c_DW.e[0];

  // Saturate: '<S16>/Saturation'
  if (SwerveControlCodeGen_steer_c_DW.speed > 10.0F) {
    SwerveControlCodeGen_steer_c_DW.speed = 10.0F;
  } else if (SwerveControlCodeGen_steer_c_DW.speed < -10.0F) {
    SwerveControlCodeGen_steer_c_DW.speed = -10.0F;
  }

  // End of Saturate: '<S16>/Saturation'

  // Sum: '<S19>/Sum' incorporates:
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S25>/Gain'
  //   Gain: '<S25>/Gain1'
  //   Gain: '<S26>/Gain1'
  //   MATLAB Function: '<Root>/Swerve Control'
  //   Sum: '<S25>/Sum'
  //   Sum: '<S25>/Sum1'
  //   Sum: '<S26>/Add'
  //   UnitDelay: '<S26>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.error =
    (((SwerveControlCodeGen_steer_c_DW.drive[1] - rtb_xhat_h_idx_0) * 50.0F -
      (21.8614597F * rtb_Subtract_jp +
       SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[1])) * 0.00092592591F
     + 0.7F * SwerveControlCodeGen_steer_c_DW.distance * 0.000934579468F) +
    SwerveControlCodeGen_steer_c_DW.e[1];

  // Saturate: '<S27>/Saturation'
  if (SwerveControlCodeGen_steer_c_DW.error > 10.0F) {
    SwerveControlCodeGen_steer_c_DW.error = 10.0F;
  } else if (SwerveControlCodeGen_steer_c_DW.error < -10.0F) {
    SwerveControlCodeGen_steer_c_DW.error = -10.0F;
  }

  // End of Saturate: '<S27>/Saturation'

  // Sum: '<S30>/Sum' incorporates:
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S36>/Gain'
  //   Gain: '<S36>/Gain1'
  //   Gain: '<S37>/Gain1'
  //   MATLAB Function: '<Root>/Swerve Control'
  //   Sum: '<S36>/Sum'
  //   Sum: '<S36>/Sum1'
  //   Sum: '<S37>/Add'
  //   UnitDelay: '<S37>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.vx = (((SwerveControlCodeGen_steer_c_DW.drive
    [2] - rtb_xhat_b_idx_0) * 50.0F - (21.8614597F * rtb_Subtract_g +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[1])) * 0.00092592591F +
    0.7F * SwerveControlCodeGen_steer_c_DW.best_continuity * 0.000934579468F) +
    SwerveControlCodeGen_steer_c_DW.e[2];

  // Saturate: '<S38>/Saturation'
  if (SwerveControlCodeGen_steer_c_DW.vx > 10.0F) {
    SwerveControlCodeGen_steer_c_DW.vx = 10.0F;
  } else if (SwerveControlCodeGen_steer_c_DW.vx < -10.0F) {
    SwerveControlCodeGen_steer_c_DW.vx = -10.0F;
  }

  // End of Saturate: '<S38>/Saturation'

  // Sum: '<S41>/Sum' incorporates:
  //   Constant: '<Root>/Constant3'
  //   DiscreteFilter: '<Root>/Discrete Filter'
  //   Gain: '<Root>/Gain'
  //   Gain: '<S47>/Gain'
  //   Gain: '<S47>/Gain1'
  //   Gain: '<S48>/Gain1'
  //   MATLAB Function: '<Root>/MATLAB Function'
  //   MATLAB Function: '<Root>/Swerve Control'
  //   Sum: '<S47>/Sum'
  //   Sum: '<S47>/Sum1'
  //   Sum: '<S48>/Add'
  //   UnitDelay: '<S48>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.vy = (((SwerveControlCodeGen_steer_c_DW.drive
    [3] - rtb_xhat_l_idx_0) * 50.0F - (21.8614597F * rtb_Sum +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[1])) * 0.00092592591F +
    0.7F * SwerveControlCodeGen_steer_c_DW.cost * 0.000934579468F) + std::fmin
    (std::fmax(SwerveControlCodeGen_steer_c_DW.vy, -0.1F), 0.1F);

  // Saturate: '<S49>/Saturation'
  if (SwerveControlCodeGen_steer_c_DW.vy > 10.0F) {
    SwerveControlCodeGen_steer_c_DW.vy = 10.0F;
  } else if (SwerveControlCodeGen_steer_c_DW.vy < -10.0F) {
    SwerveControlCodeGen_steer_c_DW.vy = -10.0F;
  }

  // End of Saturate: '<S49>/Saturation'

  // Sum: '<S15>/Add1' incorporates:
  //   Gain: '<S15>/Gain2'
  //   UnitDelay: '<S15>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.continuity_cost = 0.001F *
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[1] +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[0];
  rtb_xhat_idx_0 = 0.0F * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[0] +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[1];

  // Update for UnitDelay: '<S15>/Unit Delay' incorporates:
  //   Delay: '<S8>/Delay'
  //   Gain: '<S15>/Gain3'
  //   Gain: '<S15>/Gain4'
  //   Sum: '<S15>/Add1'

  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[0] = (1.08F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_b[0U] + 0.295712411F *
    rtb_Subtract) + SwerveControlCodeGen_steer_c_DW.continuity_cost;

  // Sum: '<S26>/Add1' incorporates:
  //   Gain: '<S26>/Gain2'
  //   UnitDelay: '<S26>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.continuity_cost = 0.001F *
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[1] +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[0];

  // Update for UnitDelay: '<S15>/Unit Delay' incorporates:
  //   Delay: '<S8>/Delay'
  //   Gain: '<S15>/Gain3'
  //   Gain: '<S15>/Gain4'
  //   Sum: '<S15>/Add1'

  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE[1] = (0.0F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_b[0U] + 21.8614597F *
    rtb_Subtract) + rtb_xhat_idx_0;

  // Sum: '<S26>/Add1' incorporates:
  //   Gain: '<S26>/Gain2'
  //   UnitDelay: '<S26>/Unit Delay'

  rtb_xhat_idx_0 = 0.0F * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[0]
    + SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[1];

  // Update for UnitDelay: '<S26>/Unit Delay' incorporates:
  //   Delay: '<S19>/Delay'
  //   Gain: '<S26>/Gain3'
  //   Gain: '<S26>/Gain4'
  //   Sum: '<S26>/Add1'

  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[0] = (1.08F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_g[0U] + 0.295712411F *
    rtb_Subtract_jp) + SwerveControlCodeGen_steer_c_DW.continuity_cost;

  // Sum: '<S37>/Add1' incorporates:
  //   Gain: '<S37>/Gain2'
  //   UnitDelay: '<S37>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.continuity_cost = 0.001F *
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[1] +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[0];

  // Update for UnitDelay: '<S26>/Unit Delay' incorporates:
  //   Delay: '<S19>/Delay'
  //   Gain: '<S26>/Gain3'
  //   Gain: '<S26>/Gain4'
  //   Sum: '<S26>/Add1'

  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_p[1] = (0.0F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_g[0U] + 21.8614597F *
    rtb_Subtract_jp) + rtb_xhat_idx_0;

  // Sum: '<S37>/Add1' incorporates:
  //   Gain: '<S37>/Gain2'
  //   UnitDelay: '<S37>/Unit Delay'

  rtb_xhat_idx_0 = 0.0F * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[0]
    + SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[1];

  // Update for UnitDelay: '<S37>/Unit Delay' incorporates:
  //   Delay: '<S30>/Delay'
  //   Gain: '<S37>/Gain3'
  //   Gain: '<S37>/Gain4'
  //   Sum: '<S37>/Add1'

  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[0] = (1.08F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_l[0U] + 0.295712411F *
    rtb_Subtract_g) + SwerveControlCodeGen_steer_c_DW.continuity_cost;

  // Sum: '<S48>/Add1' incorporates:
  //   Gain: '<S48>/Gain2'
  //   UnitDelay: '<S48>/Unit Delay'

  SwerveControlCodeGen_steer_c_DW.continuity_cost = 0.001F *
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[1] +
    SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[0];

  // Update for UnitDelay: '<S37>/Unit Delay' incorporates:
  //   Delay: '<S30>/Delay'
  //   Gain: '<S37>/Gain3'
  //   Gain: '<S37>/Gain4'
  //   Sum: '<S37>/Add1'

  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_m[1] = (0.0F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_l[0U] + 21.8614597F *
    rtb_Subtract_g) + rtb_xhat_idx_0;

  // Sum: '<S48>/Add1' incorporates:
  //   Gain: '<S48>/Gain2'
  //   UnitDelay: '<S48>/Unit Delay'

  rtb_xhat_idx_0 = 0.0F * SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[0]
    + SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[1];

  // Update for UnitDelay: '<S48>/Unit Delay' incorporates:
  //   Delay: '<S41>/Delay'
  //   Gain: '<S48>/Gain3'
  //   Gain: '<S48>/Gain4'
  //   Sum: '<S48>/Add1'

  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[0] = (1.08F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE[0U] + 0.295712411F * rtb_Sum) +
    SwerveControlCodeGen_steer_c_DW.continuity_cost;
  SwerveControlCodeGen_steer_c_DW.UnitDelay_DSTATE_mk[1] = (0.0F *
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE[0U] + 21.8614597F * rtb_Sum) +
    rtb_xhat_idx_0;

  // Update for Delay: '<S41>/Delay'
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE[0] =
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE[1];
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE[1] =
    SwerveControlCodeGen_steer_c_DW.vy;

  // Update for Delay: '<S30>/Delay'
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_l[0] =
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_l[1];
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_l[1] =
    SwerveControlCodeGen_steer_c_DW.vx;

  // Update for Delay: '<S19>/Delay'
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_g[0] =
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_g[1];
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_g[1] =
    SwerveControlCodeGen_steer_c_DW.error;

  // Update for Delay: '<S8>/Delay'
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_b[0] =
    SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_b[1];
  SwerveControlCodeGen_steer_c_DW.Delay_DSTATE_b[1] =
    SwerveControlCodeGen_steer_c_DW.speed;

  // Outport generated from: '<Root>/Out Bus Element1'
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dji_current[0] =
    SwerveControlCodeGen_steer_c_DW.speed;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dji_current[1] =
    SwerveControlCodeGen_steer_c_DW.error;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dji_current[2] =
    SwerveControlCodeGen_steer_c_DW.vx;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dji_current[3] =
    SwerveControlCodeGen_steer_c_DW.vy;

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_steer_c_DW.UD_DSTATE[0] = old_position_idx_1;

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[0] =
    SwerveControlCodeGen_steer_c_DW.candidate;

  // Outport generated from: '<Root>/Out Bus Element' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'

  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_p_cmd[0] =
    SwerveControlCodeGen_steer_c_DW.position[0];

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_steer_c_DW.UD_DSTATE[1] = old_position_idx_2;

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[1] =
    SwerveControlCodeGen_steer_c_DW.distance;

  // Outport generated from: '<Root>/Out Bus Element' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'

  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_p_cmd[1] =
    SwerveControlCodeGen_steer_c_DW.position[1];

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_steer_c_DW.UD_DSTATE[2] = old_position_idx_3;

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[2] =
    SwerveControlCodeGen_steer_c_DW.best_continuity;

  // Outport generated from: '<Root>/Out Bus Element' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'

  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_p_cmd[2] =
    SwerveControlCodeGen_steer_c_DW.position[2];

  // Update for UnitDelay: '<S5>/UD' incorporates:
  //   SampleTimeMath: '<S5>/TSamp'
  //
  //  About '<S5>/TSamp':
  //   y = u * K where K = 1 / ( w * Ts )
  //    *
  //  Block description for '<S5>/UD':
  //
  //   Store in Global RAM

  SwerveControlCodeGen_steer_c_DW.UD_DSTATE[3] = old_position_idx_0;

  // Update for DiscreteFilter: '<Root>/Discrete Filter'
  SwerveControlCodeGen_steer_c_DW.DiscreteFilter_states[3] =
    SwerveControlCodeGen_steer_c_DW.cost;

  // Outport generated from: '<Root>/Out Bus Element' incorporates:
  //   MATLAB Function: '<Root>/Swerve Control'

  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_p_cmd[3] =
    SwerveControlCodeGen_steer_c_DW.position[3];
}

// Model initialize function
void SwerveController::initialize()
{
  // ConstCode for Outport generated from: '<Root>/Out Bus Element3' incorporates:
  //   Constant: '<Root>/Constant4'

  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kp[0] = 3.0F;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kp[1] = 3.0F;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kp[2] = 3.0F;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kp[3] = 3.0F;

  // ConstCode for Outport generated from: '<Root>/Out Bus Element4' incorporates:
  //   Constant: '<Root>/Constant5'

  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kd[0] = 0.1F;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kd[1] = 0.1F;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kd[2] = 0.1F;
  SwerveControlCodeGen_steer_co_Y.Chassis_Output_Bus_dm_kd[3] = 0.1F;
}

// Model terminate function
void SwerveController::terminate()
{
  // (no terminate code required)
}

// Constructor
SwerveController::SwerveController():
  SwerveControlCodeGen_steer_co_U(),
  SwerveControlCodeGen_steer_co_Y(),
  SwerveControlCodeGen_steer_c_DW()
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
