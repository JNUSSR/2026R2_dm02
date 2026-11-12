#include "ChassisTask.h"
#include "4_Task/Communication/communication_config.h"

#if !defined(ROBOT_COMM_PROTOCOL_IBUS)

#include "cmsis_os.h"
#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"
#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"
#include "3_Module/Chassis/swerve_codegen/SwerveControlCodeGen_steer_corrected.h"

extern FDCAN_HandleTypeDef hfdcan2;

namespace
{
constexpr uint32_t kSafetyTimeoutMs = 200U;
constexpr float kDjiGearRatio = 3591.0f / 187.0f;
constexpr float kDjiCurrentScale = 819.2f;
constexpr float kDjiCurrentLimitA = 10.0f;
constexpr float kDmPositionMax = 12.5f;
constexpr float kDmVelocityMax = 45.0f;
constexpr float kDmTorqueMax = 3.0f;
constexpr float kFirstTestLinearLimit = 0.1f;
constexpr float kFirstTestAngularLimit = 0.2f;
Class_Motor_DJI_C620 g_drive_motors[4];
Class_Motor_DM_Normal g_steer_motors[4];
SwerveController g_swerve_controller;
osSemaphoreId_t g_chassis_tick_semaphore = nullptr;

volatile float g_target_vx = 0.0f;
volatile float g_target_vy = 0.0f;
volatile float g_target_vw = 0.0f;
volatile uint32_t g_last_command_tick = 0U;
volatile bool g_has_command = false;
volatile uint32_t g_motor_rx_tick[8] = {};
volatile bool g_motor_rx_seen[8] = {};

float g_held_steer_angle[4] = {};
float g_held_steer_kp[4] = {};
float g_held_steer_kd[4] = {};
bool g_model_has_output = false;

float Clamp(const float value, const float limit)
{
    return (value > limit) ? limit : ((value < -limit) ? -limit : value);
}

bool MotorFeedbackHealthy(const uint32_t now)
{
    for (uint32_t i = 0; i < 8U; ++i)
    {
        if (!g_motor_rx_seen[i] || (now - g_motor_rx_tick[i]) > kSafetyTimeoutMs)
        {
            return false;
        }
    }
    return true;
}

void ApplySteeringOutput(const uint32_t now, const bool command_timed_out)
{
    const bool feedback_healthy = MotorFeedbackHealthy(now);
    if (feedback_healthy && !command_timed_out)
    {
        SwerveController::ExtU_SwerveControlCodeGen_ste_T input = {};
        input.Chassis_Input_Bus_twist[0] = Clamp(g_target_vx, kFirstTestLinearLimit);
        input.Chassis_Input_Bus_twist[1] = Clamp(g_target_vy, kFirstTestLinearLimit);
        input.Chassis_Input_Bus_twist[2] = Clamp(g_target_vw, kFirstTestAngularLimit);

        for (uint32_t i = 0; i < 4U; ++i)
        {
            input.Chassis_Input_Bus_dm_pos[i] = g_steer_motors[i].Get_Now_Angle();
            input.Chassis_Input_Bus_dji_vel[i] = g_drive_motors[i].Get_Now_Omega() * kDjiGearRatio;
        }

        g_swerve_controller.setExternalInputs(&input);
        g_swerve_controller.step();
        const auto &output = g_swerve_controller.getExternalOutputs();

        for (uint32_t i = 0; i < 4U; ++i)
        {
            g_held_steer_angle[i] = Clamp(output.Chassis_Output_Bus_dm_p_cmd[i], kDmPositionMax);
            g_held_steer_kp[i] = output.Chassis_Output_Bus_dm_kp[i];
            g_held_steer_kd[i] = output.Chassis_Output_Bus_dm_kd[i];

            const float current_a = Clamp(output.Chassis_Output_Bus_dji_current[i], kDjiCurrentLimitA);
            g_drive_motors[i].Set_Target_Torque(current_a * kDjiCurrentScale);

            g_steer_motors[i].Set_Control_Angle(g_held_steer_angle[i]);
            g_steer_motors[i].Set_Control_Omega(Clamp(output.Chassis_Output_Bus_dm_v_des[i], kDmVelocityMax));
            g_steer_motors[i].Set_Control_Torque(0.0f);
            g_steer_motors[i].Set_K_P(g_held_steer_kp[i]);
            g_steer_motors[i].Set_K_D(g_held_steer_kd[i]);
        }
        g_model_has_output = true;
    }
    else
    {
        for (uint32_t i = 0; i < 4U; ++i)
        {
            g_drive_motors[i].Set_Target_Torque(0.0f);
            if (g_model_has_output)
            {
                g_steer_motors[i].Set_Control_Angle(g_held_steer_angle[i]);
                g_steer_motors[i].Set_Control_Omega(0.0f);
                g_steer_motors[i].Set_Control_Torque(0.0f);
                g_steer_motors[i].Set_K_P(g_held_steer_kp[i]);
                g_steer_motors[i].Set_K_D(g_held_steer_kd[i]);
            }
            else if (g_motor_rx_seen[i + 4U])
            {
                g_steer_motors[i].Set_Control_Angle(g_steer_motors[i].Get_Now_Angle());
                g_steer_motors[i].Set_Control_Omega(0.0f);
                g_steer_motors[i].Set_Control_Torque(0.0f);
            }
        }
    }

    for (uint32_t i = 0; i < 4U; ++i)
    {
        g_steer_motors[i].TIM_Send_PeriodElapsedCallback();
    }
}

void ChassisControlCycle()
{
    const uint32_t now = HAL_GetTick();
    const bool command_timed_out = g_has_command &&
        ((now - g_last_command_tick) > kSafetyTimeoutMs);

    ApplySteeringOutput(now, command_timed_out);
    for (uint32_t i = 0; i < 4U; ++i)
    {
        g_drive_motors[i].TIM_Calculate_PeriodElapsedCallback();
    }
}
}

void Chassis_CAN_Rx_Dispatch(FDCAN_HandleTypeDef *hfdcan, FDCAN_RxHeaderTypeDef &header, uint8_t *buffer)
{
    if (hfdcan == nullptr || hfdcan->Instance != FDCAN2 || buffer == nullptr ||
        header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME)
    {
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (header.Identifier >= 0x201U && header.Identifier <= 0x204U)
    {
        const uint32_t index = header.Identifier - 0x201U;
        g_drive_motors[index].CAN_RxCpltCallback();
        g_motor_rx_tick[index] = now;
        g_motor_rx_seen[index] = true;
    }
    else if (header.Identifier >= 0x005U && header.Identifier <= 0x008U)
    {
        const uint32_t index = header.Identifier - 0x005U;
        if ((buffer[0] & 0x0fU) != (header.Identifier & 0x0fU))
        {
            return;
        }
        g_steer_motors[index].CAN_RxCpltCallback();
        g_motor_rx_tick[index + 4U] = now;
        g_motor_rx_seen[index + 4U] = true;
    }
}

void Chassis_Set_Target(float vx, float vy, float vw)
{
    g_target_vx = vx;
    g_target_vy = vy;
    g_target_vw = vw;
    g_last_command_tick = HAL_GetTick();
    g_has_command = true;
}

void Chassis_Speed_Limit(float *vx, float *vy, float *vw)
{
    if (vx != nullptr) *vx = Clamp(*vx, kFirstTestLinearLimit);
    if (vy != nullptr) *vy = Clamp(*vy, kFirstTestLinearLimit);
    if (vw != nullptr) *vw = Clamp(*vw, kFirstTestAngularLimit);
}

void Chassis_Task_Init(void)
{
    g_chassis_tick_semaphore = osSemaphoreNew(8U, 0U, nullptr);
    g_swerve_controller.initialize();

    for (uint32_t i = 0; i < 4U; ++i)
    {
        g_drive_motors[i].Init(&hfdcan2,
            static_cast<Enum_Motor_DJI_ID>(Motor_DJI_ID_0x201 + i),
            Motor_DJI_Control_Method_TORQUE, kDjiGearRatio);
        g_steer_motors[i].Init(&hfdcan2, static_cast<uint8_t>(5U + i),
            static_cast<uint8_t>(5U + i), Motor_DM_Control_Method_NORMAL_MIT,
            kDmPositionMax, kDmVelocityMax, kDmTorqueMax, 0.0f);
    }
}

void Chassis_Task_1ms_Notify(void)
{
    if (g_chassis_tick_semaphore != nullptr)
    {
        (void)osSemaphoreRelease(g_chassis_tick_semaphore);
    }
}

void Chassis_Task_StopImmediate(void)
{
    Chassis_Set_Target(0.0f, 0.0f, 0.0f);
    for (uint32_t i = 0; i < 4U; ++i)
    {
        g_drive_motors[i].Set_Target_Torque(0.0f);
    }
}

void Chassis_Task_Update(void)
{
    ChassisControlCycle();
}

void Chassis_Task(void *argument)
{
    (void)argument;
    Chassis_Task_Init();

    for (;;)
    {
        (void)osSemaphoreAcquire(g_chassis_tick_semaphore, osWaitForever);
        ChassisControlCycle();
    }
}
#endif
