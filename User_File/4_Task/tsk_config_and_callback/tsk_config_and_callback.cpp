/**
 * @file tsk_config_and_callback.cpp
 * @author 
 * @brief 临时任务调度测试用函数, 后续用来存放个人定义的回调函数以及若干任务
 *        Task_Init在freertos.c的MX_FREERTOS_Init中被调用, 用于初始化回调函数等
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "tsk_config_and_callback.h"
#include "4_Task/Communication/communication_config.h"

#include "fdcan.h"
#include "spi.h"
#include "adc.h"
#include "usart.h"
#include "1_Middleware/Driver/CAN/drv_can.h"
#include "1_Middleware/Driver/ADC/drv_adc.h"
#include "1_Middleware/Driver/SPI/drv_spi.h"
#include "1_Middleware/Driver/UART/drv_uart.h"
#include "2_Device/BSP/Power/bsp_power.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#ifdef EXT_IMU_TEST_MODEL_ENABLED
#include "4_Task/ExternalMode/external_mode_task.h"
#endif
#include "4_Task/ChassisTask/ChassisTask.h"
#include "4_Task/ClampingTask/ClampingTask.h"
#include "4_Task/ClimbingTask/ClimbingTask2.h"
#include "4_Task/DrawKFSTask/DrawKFS_Task.h"
#include "1_Middleware/Driver/WDG/drv_wdg.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"
#include "1_Middleware/Driver/Uart_printf/uart_printf.h"
#include "3_Module/arm/arm.h"
#include "3_Module/Climbing/climbing_controller.h"
#include <cstring>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
extern ClampingController clampingCtrl;//初始化Task_Clamping使用
// 全局初始化完成标志位
bool init_finished = false;

static void SendTaskStartupMarker(const char *message)
{
    (void)HAL_UART_Transmit(&huart10, reinterpret_cast<uint8_t *>(const_cast<char *>(message)),
                            static_cast<uint16_t>(std::strlen(message)), 100U);
}

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

void USART_DEBUG_CALLBACK(uint8_t *Buffer, uint16_t Length)
{
    if(Buffer[Length - 1] == '\n')
    {
        uart_printf("echo: %s",Buffer);
    }
}

/**
 * @brief 每3600s调用一次
 *
 */
void Task3600s_Callback()
{
    SYS_Timestamp.TIM_3600s_PeriodElapsedCallback();
}

/**
 * @brief 每1s调用一次
 *
 */
void Task1s_Callback()
{
}

// extern "C" void Chassis_CAN_Rx_Dispatch(FDCAN_HandleTypeDef *hcan, Struct_CAN_Rx_Buffer *Rx_Buffer);

//Climbing
extern ClimbingController climbingCtrl;

// ARM电机
extern Class_Motor_DJI_C620 Motor_Z;
extern Class_Motor_DJI_C610 Motor_X;
extern Class_Motor_DJI_C620 Motor_R;

extern Class_Motor_DJI_C620 Motor_Z_R;
extern Class_Motor_DJI_C610 Motor_X_R;
extern Class_Motor_DJI_C620 Motor_R_R;
 
#if !ROBOT_CHASSIS_ONLY
static void CAN1_Global_Call_Back(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer) {
    switch (Header.Identifier) {
        case (0x201): {
            climbingCtrl.motor_lift_front_.CAN_RxCpltCallback();
            break;
        }
        case (0x202):
            Clamping_CAN_Rx_Dispatch(Header, Buffer);
            break;
        case (0x205):
            Motor_Z.CAN_RxCpltCallback();
            break;
        case (0x206):
            Motor_X.CAN_RxCpltCallback();
            break;
        case (0x207):
            Motor_R.CAN_RxCpltCallback();
            break;
        default:
            break;
    }
}
#endif

void CAN2_Global_Call_Back(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer) {
    switch (Header.Identifier) {
        case (0x201):
        case (0x202):
        case (0x203):
        case (0x204):
            Chassis_CAN_Rx_Dispatch(&hfdcan2, Header, Buffer);
            break;
        case (0x005):
        case (0x006):
        case (0x007):
        case (0x008):
            Chassis_CAN_Rx_Dispatch(&hfdcan2, Header, Buffer);
            break;
#if !ROBOT_CHASSIS_ONLY
        case (0x205):
            climbingCtrl.motor_wheel_l_.CAN_RxCpltCallback();
            break;
        case (0x206):
            climbingCtrl.motor_wheel_r_.CAN_RxCpltCallback();
            break;
#endif
    }
}

#if !ROBOT_CHASSIS_ONLY
void CAN3_Global_Call_Back(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer) {
    switch (Header.Identifier) {
        case (0x201):
            Motor_Z_R.CAN_RxCpltCallback();
            break;
        case (0x202):
            Motor_X_R.CAN_RxCpltCallback();
            break;
        case (0x203):
            Motor_R_R.CAN_RxCpltCallback();
            break;
        case (0x204):
            climbingCtrl.motor_lift_rear_.CAN_RxCpltCallback();
            break;
        default:
            break;
    }
}
#endif


/**
 * @brief 每1ms调用一次
 *
 */
void Task1ms_Callback()
{
    BSP_BMI088.TIM_1ms_Watchdog_Callback();

    // 在1ms定时器中断中调用CAN回调函数, 防止任务多次重复发送导致电机疯转
#if !ROBOT_CHASSIS_ONLY
    TIM_1ms_CAN_PeriodElapsedCallback();
#endif

#ifndef EXT_IMU_TEST_MODEL_ENABLED
    Chassis_Task_1ms_Notify();
#endif
#ifdef EXT_IMU_TEST_MODEL_ENABLED
    ExternalMode_Notify_1ms_FromISR();
#endif
    
    // 喂狗
    TIM_1ms_IWDG_PeriodElapsedCallback();
}

/**
 * @brief 初始化任务
 *
 */
void Task_Init()
{
    SYS_Timestamp.Init(&htim5);
    HAL_TIM_Base_Start_IT(&htim5);
    SendTaskStartupMarker("TASK TIMESTAMP READY\r\n");

    //串口回调测试
    // UART_Init(&huart7, &USART_DEBUG_CALLBACK);

    // 电机的CAN
    // CAN_Init(&hfdcan1, CAN1_Callback);
#if !ROBOT_CHASSIS_ONLY
    CAN_Init(&hfdcan1, CAN1_Global_Call_Back);
#endif
    CAN_Init(&hfdcan2, CAN2_Global_Call_Back);
    SendTaskStartupMarker("TASK CAN2 READY\r\n");
#if !ROBOT_CHASSIS_ONLY
    CAN_Init(&hfdcan3, CAN3_Global_Call_Back); 
#endif

    // 电源相关ADC
    ADC_Init(&hadc1, 1);
    SendTaskStartupMarker("TASK ADC READY\r\n");

    // 打开DC5输出后再初始化BMI088
    BSP_Power.Init(false, false, true);
    SendTaskStartupMarker("TASK BMI POWER READY\r\n");
    SPI_Init(&hspi2, [](uint8_t *tx, uint8_t *rx,
                        uint16_t txLength, uint16_t rxLength)
    {
        BSP_BMI088.SPI_RxCpltCallback(tx, rx, txLength, rxLength);
    });
    SendTaskStartupMarker("TASK SPI CALLBACK READY\r\n");
    // Initialization polls DMA completions before osKernelStart().
    // Priority 4 lets those IRQs run through FreeRTOS critical-section masking;
    // no RTOS API is called until the priorities return to 5.
    HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 4, 0);
    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 4, 0);
    HAL_NVIC_SetPriority(SPI2_IRQn, 4, 0);
    SendTaskStartupMarker("TASK BMI088 INIT ENTER\r\n");
    BSP_BMI088.Init();
    SendTaskStartupMarker("TASK BMI088 INIT DONE\r\n");
    HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 5, 0);
    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 5, 0);
    HAL_NVIC_SetPriority(SPI2_IRQn, 5, 0);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
    BSP_BMI088.Start_VQF_Task();
    SendTaskStartupMarker("TASK BMI088 VQF READY\r\n");

    // 定时器中断初始化
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_TIM_Base_Start_IT(&htim7);


    //在Task_Init中初始化Task_Clamping，解决了按复位按钮后电机无法正常运行的问题
#if !ROBOT_CHASSIS_ONLY
    clampingCtrl.Init(&hfdcan1);
#endif

    // 标记初始化完成
    init_finished = true;
}

/**
 * @brief 前台循环任务
 *
 */
void Task_Loop()
{
}

/**
 * @brief GPIO中断回调函数
 *
 * @param GPIO_Pin 中断引脚
 */
extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (!init_finished)
    {
        return;
    }
    BSP_BMI088.EXTI_Flag_Callback(GPIO_Pin);
}

/**
 * @brief 定时器中断回调函数
 *
 * @param htim
 */
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (!init_finished)
    {
        return;
    }

    // 选择回调函数
    if (htim->Instance == TIM5)
    {
        Task3600s_Callback();
    }
    else if (htim->Instance == TIM6)
    {
        Task1s_Callback();
    }
    else if (htim->Instance == TIM7)
    {
        Task1ms_Callback();
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
