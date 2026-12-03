#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "drv_can.h"

#ifdef __cplusplus
extern "C" {
#endif


/**
 * @brief 底盘任务初始化
 */
void Chassis_Task_Init(void);

/** @brief External Mode test build: issue one safe disabled cycle without starting the periodic chassis task. */
void Chassis_Task_DisableForExternalModeTest(void);

/**
 * @brief 底盘任务入口（1ms周期）
 */
void Chassis_Task(void* argument);

/** @brief CAN2 电机反馈分发。 */
void Chassis_CAN_Rx_Dispatch(FDCAN_HandleTypeDef* hfdcan, FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer);

/**
 * @brief 限制底盘速度
 */
void Chassis_Speed_Limit(float* vx, float* vy, float* vw);

/**
 * @brief 请求停车；iBUS 配置在下一个 1ms 控制周期执行并锁定使能
 */
void Chassis_Task_StopImmediate(void);

/**
 * @brief 立即更新底盘控制状态
 */
void Chassis_Task_Update(void);

/** @brief TIM7 每 1 ms 调用，在中断上下文中唤醒底盘控制任务。 */
void Chassis_Task_1ms_Notify(void);

/**
 * @brief 设置底盘目标速度（供MAVLink等上层调用）
 */
void Chassis_Set_Target(float vx, float vy, float vw);

/** @brief iBUS 固件的只读调试快照；state: 0停机/1握手/2归零/3运行。 */
struct ChassisDebugStatus
{
    uint32_t state;
    uint32_t stop_reason;
    uint32_t enable_count;
    uint32_t tick_overruns;
    uint32_t can_tx_failures;
    uint32_t ibus_frame_count;
    uint32_t motor_age_ms[8];
    uint16_t swa;
    uint8_t gear;
    uint8_t saw_off;
    uint8_t dm_status[4];
    float twist[3];
    float bsp_wheel_omega[4];
    float model_motor_omega[4];
    float drive_current_a[4];
    float dm_position[4];
    float dm_target[4];
};
extern volatile ChassisDebugStatus g_chassis_debug;

#ifdef __cplusplus
}
#endif

#endif
