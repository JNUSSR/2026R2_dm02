#include "ibus_chassis_control.h"
#include <initializer_list>

namespace chassis
{
namespace
{
bool Near(uint16_t value, int center, int tolerance)
{
    return value >= center - tolerance && value <= center + tolerance;
}

float Stick(uint16_t value)
{
    int delta = static_cast<int>(value) - 1500;
    if (delta >= -30 && delta <= 30) return 0.0f;
    if (delta > 500) delta = 500;
    if (delta < -500) delta = -500;
    return delta > 0 ? (delta - 30) / 470.0f : (delta + 30) / 470.0f;
}

bool Fresh(const Feedback &feedback, unsigned index, uint32_t now)
{
    return feedback.seen[index] && (now - feedback.rx_ms[index]) < kMotorTimeoutMs;
}
}

RemoteCommand DecodeRemote(const ibus::Snapshot &remote)
{
    RemoteCommand command{};
    if (!remote.has_frame || !remote.online) return command;
    // Ignore unused channels: their failsafe values need not be configured.
    for (unsigned index : {0U, 1U, 3U})
    {
        if (remote.channels[index] < 900 || remote.channels[index] > 2100) return command;
    }
    const bool off = Near(remote.channels[6], 1000, 100);
    const bool on = Near(remote.channels[6], 2000, 100);
    if (!off && !on) return command;
    if (Near(remote.channels[8], 1000, 100)) command.gear = 0;
    else if (Near(remote.channels[8], 1500, 100)) command.gear = 1;
    else if (Near(remote.channels[8], 2000, 100)) command.gear = 2;
    else return command;

    // First-test limits deliberately identical in all three gears.
    constexpr float linear_limits[3] = {0.1f, 0.1f, 0.1f};
    constexpr float yaw_limits[3] = {0.2f, 0.2f, 0.2f};
    command.twist[0] = Stick(remote.channels[1]) * linear_limits[command.gear];
    command.twist[1] = -Stick(remote.channels[0]) * linear_limits[command.gear];
    command.twist[2] = -Stick(remote.channels[3]) * yaw_limits[command.gear];
    command.neutral = command.twist[0] == 0.0f && command.twist[1] == 0.0f && command.twist[2] == 0.0f;
    command.valid = true;
    command.switch_on = on;
    return command;
}

void IbusChassisControl::Stop(StopReason reason)
{
    state_ = State::Disabled;
    reason_ = reason;
    saw_off_ = false;
    neutral_timing_ = false;
}

void IbusChassisControl::Update(const ibus::Snapshot &remote, const Feedback &feedback, uint32_t now)
{
    command_ = DecodeRemote(remote);
    if (!remote.has_frame || !remote.online)
    {
        Stop(StopReason::RemoteOffline);
        return;
    }
    if (!command_.valid)
    {
        Stop(StopReason::InvalidChannels);
        return;
    }
    if (!command_.switch_on)
    {
        if (state_ != State::Disabled) Stop(StopReason::SwitchOff);
        saw_off_ = true;
    }

    if (!command_.neutral) neutral_timing_ = false;
    else if (!neutral_timing_)
    {
        neutral_timing_ = true;
        neutral_since_ = now;
    }

    if (state_ == State::Disabled && (!command_.switch_on || !saw_off_)) return;

    // All four drive motors must be visible even before attempting DM Enter.
    for (unsigned i = 0; i < 4; ++i)
    {
        if (!Fresh(feedback, i, now))
        {
            Stop(StopReason::MotorOffline);
            return;
        }
        // Never auto-clear DM hardware faults, including during acquisition.
        if (Fresh(feedback, i + 4, now) && feedback.dm_status[i] > 1)
        {
            Stop(StopReason::DmFault);
            return;
        }
    }

    if (state_ == State::Disabled)
    {
        // The user's ON request may wait for centering; a fault still cancels it.
        if (!neutral_timing_ || now - neutral_since_ < kNeutralTimeMs) return;
        saw_off_ = false;
        acquisition_start_ = now;
        for (unsigned i = 0; i < 4; ++i) acquisition_sequence_[i] = feedback.rx_sequence[i + 4];
        state_ = State::Acquiring;
        return;
    }

    if (state_ == State::Acquiring)
    {
        bool all_enabled = true;
        for (unsigned i = 0; i < 4; ++i)
        {
            all_enabled = all_enabled && Fresh(feedback, i + 4, now) && feedback.dm_status[i] == 1 &&
                feedback.rx_sequence[i + 4] != acquisition_sequence_[i];
        }
        if (now - acquisition_start_ >= kMotorTimeoutMs)
        {
            Stop(StopReason::AcquisitionTimeout);
        }
        else if (all_enabled)
        {
            state_ = State::Controlling;
            ++enable_count_;
        }
        return;
    }

    for (unsigned i = 0; i < 4; ++i)
    {
        if (!Fresh(feedback, i + 4, now)) { Stop(StopReason::MotorOffline); return; }
        if (feedback.dm_status[i] != 1) { Stop(StopReason::DmDisabled); return; }
    }
}
} // namespace chassis
