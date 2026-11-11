#ifndef SSR_IBUS_CHASSIS_CONTROL_H
#define SSR_IBUS_CHASSIS_CONTROL_H

#include "5_Protocol/IBus/ibus.h"

namespace chassis
{
constexpr uint32_t kMotorTimeoutMs = 200;
constexpr uint32_t kNeutralTimeMs = 200;
constexpr float kDriveGearRatio = 3591.0f / 187.0f;
constexpr float kCurrentScale = 16384.0f / 20.0f;
constexpr float kLinearLimits[3] = {0.6f, 1.2f, 2.0f}; // translation magnitude, m/s
constexpr float kYawLimits[3] = {1.0f, 2.0f, 3.0f}; // rad/s
constexpr float kWheelRadius = 0.05f;
constexpr float kWheelOffset = 0.34f; // absolute wheel x and y coordinates, m
constexpr float kDriveMotorOmegaLimit = 800.0f;

// Cap translation magnitude and yaw, then scale the entire twist together to
// keep all four motor shaft speed targets within the model's 800 rad/s limit.
void LimitTwist(float twist[3], unsigned gear);

enum class State : uint8_t { Disabled, Acquiring, Controlling };
enum class StopReason : uint8_t
{
    Startup, SwitchOff, RemoteOffline, InvalidChannels, MotorOffline,
    DmFault, DmDisabled, AcquisitionTimeout, TimingOverrun, EmergencyStop,
    InvalidModelOutput, CanTxFault
};

struct Feedback
{
    uint32_t rx_ms[8]{};
    uint32_t rx_sequence[8]{};
    bool seen[8]{};
    uint8_t dm_status[4]{};
    float dm_position[4]{};
    float wheel_omega[4]{}; // BSP output shaft rad/s, before multiplying gearbox ratio.
};

struct RemoteCommand
{
    bool valid = false;
    bool switch_on = false;
    bool neutral = false;
    uint8_t gear = 0;
    float twist[3]{}; // forward, left, counterclockwise
};

RemoteCommand DecodeRemote(const ibus::Snapshot &remote);

// HAL-free enable policy. Every fault consumes the previous OFF -> ON permission.
class IbusChassisControl
{
public:
    void Update(const ibus::Snapshot &remote, const Feedback &feedback, uint32_t now);
    void Stop(StopReason reason);
    State GetState() const { return state_; }
    StopReason GetStopReason() const { return reason_; }
    const RemoteCommand &GetCommand() const { return command_; }
    bool SawOff() const { return saw_off_; }
    uint32_t GetAcquisitionStart() const { return acquisition_start_; }
    uint32_t GetEnableCount() const { return enable_count_; }

private:
    State state_ = State::Disabled;
    StopReason reason_ = StopReason::Startup;
    RemoteCommand command_{};
    bool saw_off_ = false;
    bool neutral_timing_ = false;
    uint32_t neutral_since_ = 0;
    uint32_t acquisition_start_ = 0;
    uint32_t acquisition_sequence_[4]{};
    uint32_t enable_count_ = 0;
};
} // namespace chassis
#endif
