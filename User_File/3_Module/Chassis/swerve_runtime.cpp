#include "swerve_runtime.h"
#include <cmath>
#include <new>

namespace chassis
{
void SwerveRuntime::Reset()
{
    // initialize() alone only sets gains; construction value-initializes ALL DWork/U/Y.
    controller_.~SwerveController();
    new (&controller_) SwerveController();
    controller_.initialize();
    output_ = Output{};
    homed_ = false;
    homing_steps_ = 0;
    homing_dwell_ = 0;
    active_ = true;
}

bool SwerveRuntime::Step(const Input &input)
{
    if (!active_) return false;
    Input model_input = input;
    bool at_home = true;
    for (unsigned i = 0; i < 4; ++i)
    {
        if (!std::isfinite(input.Chassis_Input_Bus_dm_pos[i]) ||
            !std::isfinite(input.Chassis_Input_Bus_dji_vel[i])) { Stop(); return false; }
        const float offset = SwerveControlCodeGen_ste_ConstP.SteeringOffset_Value[i];
        at_home = at_home && std::fabs(input.Chassis_Input_Bus_dm_pos[i] - offset) <= 0.05f;
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!std::isfinite(input.Chassis_Input_Bus_twist[i])) { Stop(); return false; }
        if (!homed_) model_input.Chassis_Input_Bus_twist[i] = 0.0f;
    }
    if (!homed_)
    {
        // Drive output is blocked during steering homing. Keep its observers at rest
        // instead of integrating a speed error that the disabled drive cannot correct.
        for (float &speed : model_input.Chassis_Input_Bus_dji_vel) speed = 0.0f;
    }
    controller_.setExternalInputs(&model_input);
    controller_.step();
    output_ = controller_.getExternalOutputs();
    for (unsigned i = 0; i < 4; ++i)
    {
        if (!std::isfinite(output_.Chassis_Output_Bus_dji_current[i]) ||
            !std::isfinite(output_.Chassis_Output_Bus_dm_p_cmd[i]) ||
            !std::isfinite(output_.Chassis_Output_Bus_dm_v_des[i]) ||
            !std::isfinite(output_.Chassis_Output_Bus_dm_kp[i]) ||
            !std::isfinite(output_.Chassis_Output_Bus_dm_kd[i])) { Stop(); return false; }
        if (!homed_) output_.Chassis_Output_Bus_dji_current[i] = 0.0f;
    }
    if (!homed_)
    {
        if (homing_steps_ < 2) ++homing_steps_;
        // The model has no Ready output. Mirror its homing contract without
        // accessing private DWork: skip its first-call path, wait for every
        // commanded position to reach the calibrated offset, then require all
        // measured errors <= 0.05 rad continuously for 50 fixed 1 ms steps.
        bool targets_at_home = true;
        for (unsigned i = 0; i < 4; ++i)
            targets_at_home = targets_at_home && output_.Chassis_Output_Bus_dm_p_cmd[i] ==
                SwerveControlCodeGen_ste_ConstP.SteeringOffset_Value[i];
        if (homing_steps_ >= 2 && targets_at_home && at_home) ++homing_dwell_;
        else homing_dwell_ = 0;
        homed_ = homing_dwell_ >= 50;
    }
    return true;
}
} // namespace chassis
