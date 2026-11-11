//
// Sponsored License - for use in support of a program or activity
// sponsored by MathWorks.  Not for government, commercial or other
// non-sponsored organizational use.
//
// File: SwerveControlCodeGen.h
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
#ifndef SwerveControlCodeGen_h_
#define SwerveControlCodeGen_h_
#include <stdbool.h>
#include <stdint.h>
#include "complex_types.h"
#include "SwerveControlCodeGen_types.h"

// Class declaration for model SwerveControlCodeGen
class SwerveController final
{
  // public data and function members
 public:
  // Block signals and states (default storage) for system '<Root>'
  struct DW_SwerveControlCodeGen_T {
    float UnitDelay_DSTATE[2];         // '<S17>/Unit Delay'
    float UnitDelay_DSTATE_p[2];       // '<S28>/Unit Delay'
    float UnitDelay_DSTATE_m[2];       // '<S39>/Unit Delay'
    float UnitDelay_DSTATE_mk[2];      // '<S50>/Unit Delay'
    float UD_DSTATE[4];                // '<S5>/UD'
    float DiscreteFilter_states[4];    // '<Root>/Discrete Filter'
    float Delay_DSTATE[2];             // '<S43>/Delay'
    float Delay_DSTATE_l[2];           // '<S32>/Delay'
    float Delay_DSTATE_g[2];           // '<S21>/Delay'
    float Delay_DSTATE_b[2];           // '<S10>/Delay'
    float PrevY[4];                    // '<Root>/Rate Limiter'
    float p_prev[4];                   // '<Root>/MATLAB Function3'
    float dm_hold[4];                  // '<Root>/MATLAB Function2'
    float dm_ref[4];                   // '<Root>/MATLAB Function2'
    float TSamp[4];                    // '<S5>/TSamp'
    float Diff[4];                     // '<S5>/Diff'
    float p_cmd[4];                    // '<Root>/MATLAB Function3'
    float vx_i;
    float target_speed;
    float Subtract;                    // '<S17>/Subtract'
    float Subtract_c;                  // '<S28>/Subtract'
    float Subtract_j;                  // '<S39>/Subtract'
    float Sum;                         // '<S43>/Sum'
    float Saturation;                  // '<S18>/Saturation'
    float p_prev_m;
    float Chassis_Input_Bus_dm_pos;
    float dm_angle_math;
    float rtb_xhat_idx_0;
    int32_t k;
    int32_t rate;
    bool p_prev_not_empty;             // '<Root>/MATLAB Function3'
    bool homing;                       // '<Root>/MATLAB Function3'
    bool homed;                        // '<Root>/MATLAB Function2'
  };

  // External inputs (root inport signals with default storage)
  struct ExtU_SwerveControlCodeGen_T {
    float Chassis_Input_Bus_twist[3];  // '<Root>/Chassis_Input_Bus_twist'
    float Chassis_Input_Bus_dm_pos[4]; // '<Root>/Chassis_Input_Bus_dm_pos'
    float Chassis_Input_Bus_dji_vel[4];// '<Root>/Chassis_Input_Bus_dji_vel'
  };

  // External outputs (root outports fed by signals with default storage)
  struct ExtY_SwerveControlCodeGen_T {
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
  void setExternalInputs(const ExtU_SwerveControlCodeGen_T
    *pExtU_SwerveControlCodeGen_T)
  {
    SwerveControlCodeGen_U = *pExtU_SwerveControlCodeGen_T;
  }

  // Root outports get method
  const ExtY_SwerveControlCodeGen_T &getExternalOutputs() const
  {
    return SwerveControlCodeGen_Y;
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
  ExtU_SwerveControlCodeGen_T SwerveControlCodeGen_U;

  // External outputs
  ExtY_SwerveControlCodeGen_T SwerveControlCodeGen_Y;

  // Block states
  DW_SwerveControlCodeGen_T SwerveControlCodeGen_DW;

  // private member function(s) for subsystem '<Root>'
  float SwerveControlCodeGen_mod(float x);
};

//-
//  These blocks were eliminated from the model due to optimizations:
//
//  Block '<S5>/Data Type Duplicate' : Unused code path elimination
//  Block '<S6>/Data Type Duplicate' : Unused code path elimination
//  Block '<S6>/Diff' : Unused code path elimination
//  Block '<S6>/TSamp' : Unused code path elimination
//  Block '<S6>/UD' : Unused code path elimination
//  Block '<Root>/Rate Limiter1' : Unused code path elimination
//  Block '<Root>/Scope' : Unused code path elimination
//  Block '<Root>/Scope1' : Unused code path elimination
//  Block '<Root>/Scope5' : Unused code path elimination
//  Block '<Root>/Scope7' : Unused code path elimination
//  Block '<Root>/Scope9' : Unused code path elimination
//  Block '<S19>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S20>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S30>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S31>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S41>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S42>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S52>/Zero-Order Hold' : Eliminated since input and output rates are identical
//  Block '<S53>/Zero-Order Hold' : Eliminated since input and output rates are identical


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
//  '<Root>' : 'SwerveControlCodeGen'
//  '<S1>'   : 'SwerveControlCodeGen/Active Disturbance Rejection Control1'
//  '<S2>'   : 'SwerveControlCodeGen/Active Disturbance Rejection Control2'
//  '<S3>'   : 'SwerveControlCodeGen/Active Disturbance Rejection Control3'
//  '<S4>'   : 'SwerveControlCodeGen/Active Disturbance Rejection Control4'
//  '<S5>'   : 'SwerveControlCodeGen/Discrete Derivative'
//  '<S6>'   : 'SwerveControlCodeGen/Discrete Derivative1'
//  '<S7>'   : 'SwerveControlCodeGen/MATLAB Function'
//  '<S8>'   : 'SwerveControlCodeGen/MATLAB Function2'
//  '<S9>'   : 'SwerveControlCodeGen/MATLAB Function3'
//  '<S10>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC'
//  '<S11>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/error feedback'
//  '<S12>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/extended state observer'
//  '<S13>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/input saturation'
//  '<S14>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/rZOH'
//  '<S15>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/yZOH'
//  '<S16>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/error feedback/first order'
//  '<S17>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/extended state observer/discrete time'
//  '<S18>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/input saturation/enabled'
//  '<S19>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/rZOH/enabled'
//  '<S20>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control1/ADRC/yZOH/enabled'
//  '<S21>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC'
//  '<S22>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/error feedback'
//  '<S23>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/extended state observer'
//  '<S24>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/input saturation'
//  '<S25>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/rZOH'
//  '<S26>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/yZOH'
//  '<S27>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/error feedback/first order'
//  '<S28>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/extended state observer/discrete time'
//  '<S29>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/input saturation/enabled'
//  '<S30>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/rZOH/enabled'
//  '<S31>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control2/ADRC/yZOH/enabled'
//  '<S32>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC'
//  '<S33>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/error feedback'
//  '<S34>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/extended state observer'
//  '<S35>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/input saturation'
//  '<S36>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/rZOH'
//  '<S37>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/yZOH'
//  '<S38>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/error feedback/first order'
//  '<S39>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/extended state observer/discrete time'
//  '<S40>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/input saturation/enabled'
//  '<S41>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/rZOH/enabled'
//  '<S42>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control3/ADRC/yZOH/enabled'
//  '<S43>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC'
//  '<S44>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/error feedback'
//  '<S45>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/extended state observer'
//  '<S46>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/input saturation'
//  '<S47>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/rZOH'
//  '<S48>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/yZOH'
//  '<S49>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/error feedback/first order'
//  '<S50>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/extended state observer/discrete time'
//  '<S51>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/input saturation/enabled'
//  '<S52>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/rZOH/enabled'
//  '<S53>'  : 'SwerveControlCodeGen/Active Disturbance Rejection Control4/ADRC/yZOH/enabled'

#endif                                 // SwerveControlCodeGen_h_

//
// File trailer for generated code.
//
// [EOF]
//
