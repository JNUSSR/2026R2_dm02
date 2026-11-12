#ifndef SSR_SWERVE_RUNTIME_H
#define SSR_SWERVE_RUNTIME_H

#include "swerve_codegen/SwerveControlCodeGen_steer_corrected.h"

namespace chassis
{
// Owns the generated object; no changes to generated sources or heap allocation.
class SwerveRuntime
{
public:
    using Input = SwerveController::ExtU_SwerveControlCodeGen_ste_T;
    using Output = SwerveController::ExtY_SwerveControlCodeGen_ste_T;
    void Reset();
    void Stop() { active_ = false; homed_ = false; }
    bool Step(const Input &input);
    const Output &GetOutput() const { return output_; }
    bool IsHomed() const { return homed_; }

private:
    SwerveController controller_;
    Output output_{};
    bool active_ = false;
    bool homed_ = false;
    unsigned homing_steps_ = 0;
    unsigned homing_dwell_ = 0;
};
} // namespace chassis
#endif
