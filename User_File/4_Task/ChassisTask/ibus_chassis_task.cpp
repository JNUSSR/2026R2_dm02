#include "4_Task/Communication/communication_config.h"

#if defined(ROBOT_COMM_PROTOCOL_IBUS)
#include "ChassisTask.h"
#include "cmsis_os2.h"
#include "main.h"
#include "2_Device/Remote/IBus/ibus_uart.h"
#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"
#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"
#include "3_Module/Chassis/ibus_chassis_control.h"
#include "3_Module/Chassis/swerve_runtime.h"

extern FDCAN_HandleTypeDef hfdcan2;
volatile ChassisDebugStatus g_chassis_debug{};

namespace
{
float Clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

// Reuse BSP packing without its automatic Enter / Clear_Error behavior.
class SteeringMotor : public Class_Motor_DM_Normal
{
public:
    void SendControl(float position, float velocity, float kp, float kd)
    {
        Set_Control_Angle(Clamp(position, -12.5f, 12.5f));
        Set_Control_Omega(Clamp(velocity, -45.0f, 45.0f));
        Set_Control_Torque(0.0f);
        Set_K_P(Clamp(kp, 0.0f, 500.0f));
        Set_K_D(Clamp(kd, 0.0f, 5.0f));
        Output();
    }
};

Class_Motor_DJI_C620 drive[4];
SteeringMotor steer[4];
chassis::IbusChassisControl control;
chassis::SwerveRuntime runtime;
chassis::Feedback isr_feedback;
osSemaphoreId_t tick_semaphore = nullptr;
volatile bool initialized = false;
volatile bool overrun = false;
volatile uint32_t tick_sequence = 0;
volatile bool emergency_stop = false;
bool have_cycle = false;
uint32_t previous_sequence = 0;
uint32_t send_phase = 0;
chassis::State previous_state = chassis::State::Disabled;
bool sent_exit = false;
uint32_t last_exit = 0;
bool prepared_dm = false;
uint32_t prepared_at = 0;
uint32_t sent_enter_at = 0;
uint32_t sent_enter_sequence[4]{};

chassis::Feedback ReadFeedback()
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const chassis::Feedback snapshot = isr_feedback;
    __set_PRIMASK(mask);
    return snapshot;
}

void ZeroDrive()
{
    for (auto &motor : drive)
    {
        motor.Set_Target_Torque(0.0f);
        motor.TIM_Calculate_PeriodElapsedCallback();
    }
}

bool ReserveTx(uint32_t frames)
{
    return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) >= frames;
}

void AbortQueuedCommands()
{
    // Never leave pre-fault current / position / Enter frames queued for recovery.
    const uint32_t requests = hfdcan2.Instance->TXBRP;
    if (requests != 0U) (void)HAL_FDCAN_AbortTxRequest(&hfdcan2, requests);
}

void SendDisabled(uint32_t now, bool just_stopped)
{
    ZeroDrive();
    runtime.Stop();
    prepared_dm = false;
    if (just_stopped)
    {
        AbortQueuedCommands();
        sent_exit = false; // Retry next cycle if the abort has not freed FIFO yet.
    }
    // Exit is retried even when an individual motor is silent. Never Enter here.
    if ((!sent_exit || just_stopped || now - last_exit >= 20U) && ReserveTx(5))
    {
        for (auto &motor : steer) motor.CAN_Send_Exit();
        sent_exit = true;
        last_exit = now;
    }
}

void SendAcquisition(const chassis::Feedback &feedback, uint32_t now)
{
    ZeroDrive();
    // Stage a zero-gain MIT command before Enter, preventing the last position
    // command from being reused by the driver when the user reenables it.
    if (!prepared_dm)
    {
        if (!ReserveTx(5)) return;
        for (auto &motor : steer) motor.SendControl(0.0f, 0.0f, 0.0f, 0.0f);
        prepared_dm = true;
        prepared_at = now;
        sent_enter_at = now;
        return;
    }
    if (now - prepared_at >= 5U && now - sent_enter_at >= 5U && ReserveTx(5))
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            if (feedback.dm_status[i] == 0 || !feedback.seen[i + 4] ||
                feedback.rx_sequence[i + 4] == sent_enter_sequence[i])
                steer[i].CAN_Send_Enter();
            sent_enter_sequence[i] = feedback.rx_sequence[i + 4];
        }
        sent_enter_at = now;
    }
}

void ControlCycle()
{
    const auto feedback = ReadFeedback();
    const auto remote = IBus_GetSnapshot();
    // Read time after the snapshots: an RX interrupt may advance HAL tick while
    // copying them; subtracting such a newer timestamp would look like a timeout.
    const uint32_t now = HAL_GetTick();
    const auto before = control.GetState();
    // A queued tick is not a license to fast-forward a fixed-step model.
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t sequence = tick_sequence;
    const bool missed_tick = overrun || (have_cycle && sequence - previous_sequence > 1U);
    overrun = false;
    __set_PRIMASK(mask);
    have_cycle = true;
    previous_sequence = sequence;
    if (missed_tick) ++g_chassis_debug.tick_overruns;
    if (emergency_stop)
    {
        emergency_stop = false;
        control.Stop(chassis::StopReason::EmergencyStop);
    }
    else if (missed_tick && before != chassis::State::Disabled)
        control.Stop(chassis::StopReason::TimingOverrun);
    else
        control.Update(remote, feedback, now);

    auto state = control.GetState();
    bool drive_feedback_used = false;
    if (state == chassis::State::Acquiring && before != state)
    {
        prepared_dm = false;
        for (unsigned i = 0; i < 4; ++i) sent_enter_sequence[i] = feedback.rx_sequence[i + 4];
    }
    if (state == chassis::State::Controlling)
    {
        if (before != state) runtime.Reset();
        drive_feedback_used = runtime.IsHomed();
        chassis::SwerveRuntime::Input input{};
        for (unsigned i = 0; i < 3; ++i)
            input.Chassis_Input_Bus_twist[i] = control.GetCommand().twist[i];
        for (unsigned i = 0; i < 4; ++i)
        {
            input.Chassis_Input_Bus_dm_pos[i] = feedback.dm_position[i];
            input.Chassis_Input_Bus_dji_vel[i] = feedback.wheel_omega[i] * chassis::kDriveGearRatio;
        }
        if (!runtime.Step(input))
            control.Stop(chassis::StopReason::InvalidModelOutput);
        else if (!ReserveTx(send_phase % 5U < 4U ? 2U : 1U))
        {
            ++g_chassis_debug.can_tx_failures;
            control.Stop(chassis::StopReason::CanTxFault);
        }
        else
        {
            const auto &output = runtime.GetOutput();
            for (unsigned i = 0; i < 4; ++i)
            {
                drive[i].Set_Target_Torque(Clamp(output.Chassis_Output_Bus_dji_current[i], -10.0f, 10.0f) *
                    chassis::kCurrentScale);
                drive[i].TIM_Calculate_PeriodElapsedCallback();
            }
            // One command per DM every 5 ms. Phases 0..3 send one DM; phase 4 none.
            const unsigned index = send_phase % 5U;
            if (index < 4)
                steer[index].SendControl(output.Chassis_Output_Bus_dm_p_cmd[index],
                    output.Chassis_Output_Bus_dm_v_des[index], output.Chassis_Output_Bus_dm_kp[index],
                    output.Chassis_Output_Bus_dm_kd[index]);
        }
    }
    state = control.GetState();
    if (state == chassis::State::Disabled)
        SendDisabled(now, previous_state != state);
    else if (state == chassis::State::Acquiring)
        SendAcquisition(feedback, now);

    // Sole owner of CAN2 current transmission: 1 kHz, including while disabled.
    if (CAN_Transmit_Data(&hfdcan2, 0x200, CAN2_0x200_Tx_Data, 8) != HAL_OK)
    {
        ++g_chassis_debug.can_tx_failures;
        control.Stop(chassis::StopReason::CanTxFault);
        SendDisabled(now, true);
    }
    const bool model_active = control.GetState() == chassis::State::Controlling;
    g_chassis_debug.state = model_active ? (runtime.IsHomed() ? 3U : 2U) :
        static_cast<uint32_t>(control.GetState());
    g_chassis_debug.stop_reason = static_cast<uint32_t>(control.GetStopReason());
    g_chassis_debug.enable_count = control.GetEnableCount();
    g_chassis_debug.ibus_frame_count = remote.frame_count;
    g_chassis_debug.swa = remote.channels[6];
    g_chassis_debug.gear = control.GetCommand().gear;
    g_chassis_debug.saw_off = control.SawOff();
    for (unsigned i = 0; i < 8; ++i)
        g_chassis_debug.motor_age_ms[i] = feedback.seen[i] ? now - feedback.rx_ms[i] : UINT32_MAX;
    for (unsigned i = 0; i < 3; ++i) g_chassis_debug.twist[i] = control.GetCommand().twist[i];
    for (unsigned i = 0; i < 4; ++i)
    {
        g_chassis_debug.dm_status[i] = feedback.dm_status[i];
        g_chassis_debug.dm_position[i] = feedback.dm_position[i];
        g_chassis_debug.bsp_wheel_omega[i] = feedback.wheel_omega[i];
        g_chassis_debug.model_motor_omega[i] = model_active && drive_feedback_used ?
            feedback.wheel_omega[i] * chassis::kDriveGearRatio : 0.0f;
        g_chassis_debug.drive_current_a[i] = model_active ? runtime.GetOutput().Chassis_Output_Bus_dji_current[i] : 0.0f;
        g_chassis_debug.dm_target[i] = model_active ? runtime.GetOutput().Chassis_Output_Bus_dm_p_cmd[i] : feedback.dm_position[i];
    }
    previous_state = control.GetState();
    ++send_phase;
}
} // namespace

void Chassis_CAN_Rx_Dispatch(FDCAN_HandleTypeDef *hfdcan, FDCAN_RxHeaderTypeDef &header, uint8_t *buffer)
{
    if (!initialized || hfdcan != &hfdcan2 || buffer == nullptr || header.IdType != FDCAN_STANDARD_ID ||
        header.RxFrameType != FDCAN_DATA_FRAME || header.DataLength != FDCAN_DLC_BYTES_8) return;
    unsigned index;
    if (header.Identifier >= 0x201U && header.Identifier <= 0x204U)
    {
        index = header.Identifier - 0x201U;
        drive[index].CAN_RxCpltCallback();
        isr_feedback.wheel_omega[index] = drive[index].Get_Now_Omega();
    }
    else if (header.Identifier >= 5U && header.Identifier <= 8U)
    {
        index = header.Identifier - 5U;
        if ((buffer[0] & 0x0fU) != header.Identifier) return;
        steer[index].CAN_RxCpltCallback();
        isr_feedback.dm_position[index] = steer[index].Get_Now_Angle();
        isr_feedback.dm_status[index] = static_cast<uint8_t>(steer[index].Get_Control_Status());
        index += 4;
    }
    else return;
    isr_feedback.rx_ms[index] = HAL_GetTick();
    ++isr_feedback.rx_sequence[index];
    isr_feedback.seen[index] = true;
}

void Chassis_Task_Init(void)
{
    if (initialized) return;
    tick_semaphore = osSemaphoreNew(1, 0, nullptr);
    if (tick_semaphore == nullptr) { Error_Handler(); return; }
    for (unsigned i = 0; i < 4; ++i)
    {
        drive[i].Init(&hfdcan2, static_cast<Enum_Motor_DJI_ID>(Motor_DJI_ID_0x201 + i),
            Motor_DJI_Control_Method_TORQUE, chassis::kDriveGearRatio);
        steer[i].Init(&hfdcan2, static_cast<uint8_t>(5 + i), static_cast<uint8_t>(5 + i),
            Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 45.0f, 3.0f, 0.0f);
    }
    ZeroDrive();
    initialized = true;
}

void Chassis_Task_DisableForExternalModeTest(void)
{
    Chassis_Task_Init();
    control.Stop(chassis::StopReason::EmergencyStop);
    ControlCycle();
}

void Chassis_Task_1ms_Notify(void)
{
    if (initialized)
    {
        ++tick_sequence;
        if (osSemaphoreRelease(tick_semaphore) != osOK) overrun = true;
    }
}

void Chassis_Task_StopImmediate(void) { emergency_stop = true; }
// iBUS is the sole command source. Legacy callers cannot bypass the enable gate.
void Chassis_Set_Target(float, float, float) {}
void Chassis_Task_Update(void) {} // The 1 ms task alone advances the model.
void Chassis_Speed_Limit(float *vx, float *vy, float *vw)
{
    float twist[3] = {vx ? *vx : 0.0f, vy ? *vy : 0.0f, vw ? *vw : 0.0f};
    chassis::LimitTwist(twist, 2);
    if (vx) *vx = twist[0];
    if (vy) *vy = twist[1];
    if (vw) *vw = twist[2];
}

void Chassis_Task(void *argument)
{
    (void)argument;
    Chassis_Task_Init();
    for (;;)
    {
        if (osSemaphoreAcquire(tick_semaphore, osWaitForever) != osOK) { Error_Handler(); return; }
        ControlCycle();
    }
}
#endif
