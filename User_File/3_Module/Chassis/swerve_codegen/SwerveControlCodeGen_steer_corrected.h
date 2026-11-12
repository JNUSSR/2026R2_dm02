//
// Sponsored License - for use in support of a program or activity
// sponsored by MathWorks.  Not for government, commercial or other
// non-sponsored organizational use.
//
// File: SwerveControlCodeGen_steer_corrected.h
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
#ifndef SwerveControlCodeGen_steer_corrected_h_
#define SwerveControlCodeGen_steer_corrected_h_
#include <stdbool.h>
#include <stdint.h>
#include <cmath>
#include "complex_types.h"
#include "rt_nonfinite.h"
#include "SwerveControlCodeGen_steer_corrected_types.h"

extern "C"
{

#include "rtGetInf.h"

}

extern "C"
{

#include "rtGetNaN.h"

}

// Class declaration for model SwerveControlCodeGen_steer_corrected
class SwerveController final
{
  // public data and function members
 public:
  // Block signals and states (default storage) for system '<Root>'
  struct DW_SwerveControlCodeGen_steer_T {
    float UnitDelay_DSTATE[2];         // '<S15>/Unit Delay'
    float UnitDelay_DSTATE_p[2];       // '<S26>/Unit Delay'
    float UnitDelay_DSTATE_m[2];       // '<S37>/Unit Delay'
    float UnitDelay_DSTATE_mk[2];      // '<S48>/Unit Delay'
    float UD_DSTATE[4];                // '<S5>/UD'
    float DiscreteFilter_states[4];    // '<Root>/Discrete Filter'
    float Delay_DSTATE[2];             // '<S41>/Delay'
    float Delay_DSTATE_l[2];           // '<S30>/Delay'
    float Delay_DSTATE_g[2];           // '<S19>/Delay'
    float Delay_DSTATE_b[2];           // '<S8>/Delay'
    float position[4];                 // '<Root>/Swerve Control'
    float target[4];                   // '<Root>/Swerve Control'
    float drive[4];                    // '<Root>/Swerve Control'
    float theta_actual[4];
    float e[4];
    float vx;
    float vy;
    float speed;
    float error;
    float continuity_cost;
    float candidate;
    float distance;
    float best_continuity;
    float cost;
    float continuity;
    int32_t b_i;
    int32_t continuing_k;
    int32_t k;
    int32_t b_k;
    uint32_t dwell;                    // '<Root>/Swerve Control'
    bool holding[4];                   // '<Root>/Swerve Control'
    bool position_not_empty;           // '<Root>/Swerve Control'
    bool homed;                        // '<Root>/Swerve Control'
  };

  // Constant parameters (default storage)
  struct ConstP_SwerveControlCodeGen_s_T {
    // Expression: swerve_control_offset()
    //  Referenced by: '<Root>/Steering Offset'

    float SteeringOffset_Value[4];
  };

  // External inputs (root inport signals with default storage)
  struct ExtU_SwerveControlCodeGen_ste_T {
    float Chassis_Input_Bus_twist[3];  // '<Root>/Chassis_Input_Bus_twist'
    float Chassis_Input_Bus_dm_pos[4]; // '<Root>/Chassis_Input_Bus_dm_pos'
    float Chassis_Input_Bus_dji_vel[4];// '<Root>/Chassis_Input_Bus_dji_vel'
  };

  // External outputs (root outports fed by signals with default storage)
  struct ExtY_SwerveControlCodeGen_ste_T {
    float Chassis_Output_Bus_dji_current[4];
                                     // '<Root>/Chassis_Output_Bus_dji_current'
    float Chassis_Output_Bus_dm_p_cmd[4];// '<Root>/Chassis_Output_Bus_dm_p_cmd' 
    float Chassis_Output_Bus_dm_v_des[4];// '<Root>/Chassis_Output_Bus_dm_v_des' 
    float Chassis_Output_Bus_dm_kp[4]; // '<Root>/Chassis_Output_Bus_dm_kp'
    float Chassis_Output_Bus_dm_kd[4]; // '<Root>/Chassis_Output_Bus_dm_kd'
  };

  // Copy Constructor
  SwerveController(SwerveController const&) = delete;

  // Assignment Operator
  SwerveController& operator= (SwerveController const&) & = delete;

  // Move Constructor
  SwerveController(SwerveController &&) = delete;

  // Move Assignment Operator
  SwerveController& operator= (SwerveController &&) = delete;

  // Root inports set method
  void setExternalInputs(const ExtU_SwerveControlCodeGen_ste_T
    *pExtU_SwerveControlCodeGen_ste_T)
  {
    SwerveControlCodeGen_steer_co_U = *pExtU_SwerveControlCodeGen_ste_T;
  }

  // Root outports get method
  const ExtY_SwerveControlCodeGen_ste_T &getExternalOutputs() const
  {
    return SwerveControlCodeGen_steer_co_Y;
  }

  // model initialize function
  void initialize();

  // model step function
  void step();

  // model terminate function
  static void terminate();

  // Constructor
  SwerveController();

  // Destructor
  ~SwerveController();

  // private data and function members
 private:
  // External inputs
  ExtU_SwerveControlCodeGen_ste_T SwerveControlCodeGen_steer_co_U;

  // External outputs
  ExtY_SwerveControlCodeGen_ste_T SwerveControlCodeGen_steer_co_Y;

  // Block states
  DW_SwerveControlCodeGen_steer_T SwerveControlCodeGen_steer_c_DW;
};

// Constant parameters (default storage)
extern const SwerveController::ConstP_SwerveControlCodeGen_s_T
  SwerveControlCodeGen_ste_ConstP;

//-
//  These blocks were eliminated from the model due to optimizations:
//
//  Block '<Root>/Chassis Ready' : Unused code path elimination
//  Block '<S5>/Data Type Duplicate' : Unused code path elimination
//  Block '<Root>/Scope' : Unused code path elimination
//  Block '<Root>/Scope1' : Unused code path elimination
//  Block '<Root>/Scope5' : Unused code path elimination
//  Block '<Root>/Scope7' : Unused code path elimination
//  Block '<Root>/Scope9' : Unused code path elimination
//  Block '<S17>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S18>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S28>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S29>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S39>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S40>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S50>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S51>/Zero-Order Hold' : Eliminated since input and output rates are identical


//-
//  The generated code includes comments that allow you to trace directly
//  back to the appropriate location in the model.  The basic format
//  is <system>/block_name, where system is the system number (uniquely
//  assigned by Simulink) and block_name is the name of the block.
//
//  Use the MATLAB hilite_system command to trace the generated code back
//  to the model.  For example,
//
//  hilite_system('<S3>')    - opens system 3
//  hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
//
//  Here is the system hierarchy for this model
//
//  '<Root>' : 'SwerveControlCodeGen_steer_corrected'
//  '<S1>'   : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1'
//  '<S2>'   : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2'
//  '<S3>'   : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3'
//  '<S4>'   : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4'
//  '<S5>'   : 'SwerveControlCodeGen_steer_corrected/Discrete Derivative'
//  '<S6>'   : 'SwerveControlCodeGen_steer_corrected/MATLAB Function'
//  '<S7>'   : 'SwerveControlCodeGen_steer_corrected/Swerve Control'
//  '<S8>'   : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC'
//  '<S9>'   : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/error feedback'
//  '<S10>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/extended state observer'
//  '<S11>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/input saturation'
//  '<S12>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/rZOH'
//  '<S13>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/yZOH'
//  '<S14>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/error feedback/first order'
//  '<S15>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/extended state observer/discrete time'
//  '<S16>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/input saturation/enabled'
//  '<S17>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/rZOH/enabled'
//  '<S18>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control1/ADRC/yZOH/enabled'
//  '<S19>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC'
//  '<S20>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/error feedback'
//  '<S21>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/extended state observer'
//  '<S22>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/input saturation'
//  '<S23>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/rZOH'
//  '<S24>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/yZOH'
//  '<S25>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/error feedback/first order'
//  '<S26>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/extended state observer/discrete time'
//  '<S27>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/input saturation/enabled'
//  '<S28>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/rZOH/enabled'
//  '<S29>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control2/ADRC/yZOH/enabled'
//  '<S30>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC'
//  '<S31>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/error feedback'
//  '<S32>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/extended state observer'
//  '<S33>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/input saturation'
//  '<S34>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/rZOH'
//  '<S35>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/yZOH'
//  '<S36>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/error feedback/first order'
//  '<S37>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/extended state observer/discrete time'
//  '<S38>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/input saturation/enabled'
//  '<S39>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/rZOH/enabled'
//  '<S40>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control3/ADRC/yZOH/enabled'
//  '<S41>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC'
//  '<S42>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/error feedback'
//  '<S43>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/extended state observer'
//  '<S44>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/input saturation'
//  '<S45>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/rZOH'
//  '<S46>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/yZOH'
//  '<S47>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/error feedback/first order'
//  '<S48>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/extended state observer/discrete time'
//  '<S49>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/input saturation/enabled'
//  '<S50>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/rZOH/enabled'
//  '<S51>'  : 'SwerveControlCodeGen_steer_corrected/Active Disturbance Rejection Control4/ADRC/yZOH/enabled'

#endif                               // SwerveControlCodeGen_steer_corrected_h_

//
// File trailer for generated code.
//
// [EOF]
//
