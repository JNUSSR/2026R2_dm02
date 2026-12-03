// Original BMI088 integration by yssickjgd (1345578933@qq.com).
// Copyright USTC-RoboWalker (c) 2025.
#include "bsp_bmi088.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"
#include "spi.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"
#ifdef EXT_IMU_TEST_MODEL_ENABLED
#include "4_Task/ExternalMode/external_mode_task.h"
#endif

#include <algorithm>

Class_BMI088 BSP_BMI088;

namespace
{
constexpr uint32_t NotifyAll = 0xFFFFFFFFU;
StaticTask_t vqfTaskControlBlock;
StackType_t vqfTaskStack[2048U];
}

void Class_BMI088::Init()
{
    initializingDevice_ = Transfer::Accel;
    accel_.Init();
    initializingDevice_ = Transfer::Gyro;
    gyro_.Init();
    initializingDevice_ = Transfer::None;

    published_ = {};
    published_.quat.w = 1.0f;
    initialized_ = true;
}

void Class_BMI088::Start_VQF_Task()
{
    if (vqfTaskHandle_ == nullptr)
    {
        vqfTaskHandle_ = xTaskCreateStatic(
            [](void *argument)
            {
                static_cast<Class_BMI088 *>(argument)->VQF_Task();
            },
            "BMI088_VQF",
            VQF_TASK_STACK_DEPTH,
            this,
            static_cast<UBaseType_t>(osPriorityAboveNormal4),
            vqfTaskStack,
            &vqfTaskControlBlock);
        if (vqfTaskHandle_ == nullptr)
        {
            Error_Handler();
        }
    }
}

void Class_BMI088::SPI_RxCpltCallback(uint8_t *tx,
                                      uint8_t *rx,
                                      uint16_t txLength,
                                      uint16_t rxLength)
{
    const Transfer transfer = activeTransfer_;
    if (!initialized_)
    {
        if (initializingDevice_ == Transfer::Accel)
        {
            accel_.SPI_RxCpltCallback(tx, rx, txLength, rxLength);
        }
        else if (initializingDevice_ == Transfer::Gyro)
        {
            gyro_.SPI_RxCpltCallback(tx, rx, txLength, rxLength);
        }
        return;
    }
    if (transfer == Transfer::None || recoveryPending_)
    {
        return;
    }

    Struct_BMI088_Sample sample{};
    sample.timestamp_us = activeTransferTimestamp_;
    if (transfer == Transfer::Accel)
    {
        accel_.SPI_RxCpltCallback(tx, rx, txLength, rxLength);
        accel_.Get_Raw_Accel(sample.value);
        sample.valid = accel_.Get_Valid_Flag();
        if (!accelQueue_.Push(sample))
        {
            ++queueDropCount_;
        }
    }
    else
    {
        gyro_.SPI_RxCpltCallback(tx, rx, txLength, rxLength);
        gyro_.Get_Raw_Gyro(sample.value);
        sample.valid = gyro_.Get_Valid_Flag();
        if (!gyroQueue_.Push(sample))
        {
            ++queueDropCount_;
        }
    }

    activeTransfer_ = Transfer::None;
    StartPendingTransferFromIsr();
    NotifyFromIsr(NOTIFY_DATA_READY | (recoveryPending_ ? NOTIFY_RECOVERY : 0U));
}

void Class_BMI088::EXTI_Flag_Callback(uint16_t gpioPin)
{
    if (!runtimeStarted_)
    {
        return;
    }
    const uint64_t timestamp = SYS_Timestamp.Get_Now_Microsecond();
    if (gpioPin == BMI088_ACCEL__INTERRUPT_Pin)
    {
        if (activeTransfer_ == Transfer::None && !recoveryPending_)
        {
            StartTransferFromIsr(Transfer::Accel, timestamp);
        }
        else
        {
            if (accelReady_)
            {
                ++readyOverrunCount_;
            }
            accelReady_ = true;
            accelReadyTimestamp_ = timestamp;
        }
    }
    else if (gpioPin == BMI088_GYRO__INTERRUPT_Pin)
    {
        if (activeTransfer_ == Transfer::None && !recoveryPending_)
        {
            StartTransferFromIsr(Transfer::Gyro, timestamp);
        }
        else
        {
            if (gyroReady_)
            {
                ++readyOverrunCount_;
            }
            gyroReady_ = true;
            gyroReadyTimestamp_ = timestamp;
        }
    }
    if (recoveryPending_)
    {
        NotifyFromIsr(NOTIFY_RECOVERY);
    }
}

void Class_BMI088::TIM_1ms_Watchdog_Callback()
{
    if (!runtimeStarted_ || activeTransfer_ == Transfer::None || recoveryPending_)
    {
        return;
    }

    const uint64_t now = SYS_Timestamp.Get_Now_Microsecond();
    if (now - activeTransferStartTimestamp_ >= TRANSFER_TIMEOUT_US)
    {
        recoveryPending_ = true;
        NotifyFromIsr(NOTIFY_RECOVERY);
    }
}

Struct_BMI088_Quat Class_BMI088::Get_Quaternion() const
{
    Struct_BMI088_Attitude snapshot;
    taskENTER_CRITICAL();
    snapshot = published_;
    taskEXIT_CRITICAL();
    return snapshot.quat;
}

Struct_BMI088_Euler Class_BMI088::Get_Euler_Angle() const
{
    const Struct_BMI088_Quat quat = Get_Quaternion();
    const float q[4] = {quat.w, quat.x, quat.y, quat.z};
    Struct_BMI088_Euler result{};
    Class_Filter_VQF::quatToEulerZYX(q, result.yaw, result.pitch, result.roll);
    return result;
}

Struct_BMI088_Attitude Class_BMI088::Get_Attitude() const
{
    Struct_BMI088_Attitude result;
    taskENTER_CRITICAL();
    result = published_;
    taskEXIT_CRITICAL();
    const float q[4] = {result.quat.w, result.quat.x, result.quat.y, result.quat.z};
    Class_Filter_VQF::quatToEulerZYX(q, result.euler.yaw,
                                     result.euler.pitch, result.euler.roll);
    return result;
}

Struct_BMI088_Vec3 Class_BMI088::Get_Original_Accel() const
{
    Struct_BMI088_Vec3 result;
    taskENTER_CRITICAL();
    result = originalAccel_;
    taskEXIT_CRITICAL();
    return result;
}

Struct_BMI088_Vec3 Class_BMI088::Get_Original_Gyro() const
{
    Struct_BMI088_Vec3 result;
    taskENTER_CRITICAL();
    result = originalGyro_;
    taskEXIT_CRITICAL();
    return result;
}

uint32_t Class_BMI088::Get_Overrun_Count() const
{
    uint32_t result;
    taskENTER_CRITICAL();
    result = readyOverrunCount_ + queueDropCount_;
    taskEXIT_CRITICAL();
    return result;
}

uint32_t Class_BMI088::Get_Recovery_Count() const
{
    uint32_t result;
    taskENTER_CRITICAL();
    result = recoveryCount_;
    taskEXIT_CRITICAL();
    return result;
}

uint32_t Class_BMI088::Get_Ready_Overrun_Count() const
{
    return readyOverrunCount_;
}

uint32_t Class_BMI088::Get_Queue_Drop_Count() const
{
    return queueDropCount_;
}

uint32_t Class_BMI088::Get_SPI_Error_Count() const
{
    return spiErrorCount_;
}

void Class_BMI088::VQF_Task()
{
    // No ISR may use FreeRTOS before the scheduler has started this task.
    // Prime both devices in case DRDY was already asserted before this point.
    taskENTER_CRITICAL();
    runtimeStarted_ = true;
    const uint64_t timestamp = SYS_Timestamp.Get_Now_Microsecond();
    accelReady_ = true;
    gyroReady_ = true;
    accelReadyTimestamp_ = timestamp;
    gyroReadyTimestamp_ = timestamp;
    StartPendingTransferFromIsr();
    taskEXIT_CRITICAL();
    for (;;)
    {
        uint32_t notification = 0U;
        const TickType_t timeout = recoveryPending_ ? pdMS_TO_TICKS(10U) : portMAX_DELAY;
        (void)xTaskNotifyWait(0U, NotifyAll, &notification, timeout);
        if (recoveryPending_)
        {
            RecoverSpiFromTask();
        }
        if ((notification & NOTIFY_DATA_READY) != 0U)
        {
#ifdef EXT_IMU_TEST_MODEL_ENABLED
            const uint32_t startCycles = DWT->CYCCNT;
#endif
            ProcessQueuedSamples();
#ifdef EXT_IMU_TEST_MODEL_ENABLED
            ExternalMode_RecordVqfCycles(
                static_cast<uint32_t>(DWT->CYCCNT - startCycles));
#endif
        }
    }
}

void Class_BMI088::ProcessQueuedSamples()
{
    Struct_BMI088_Sample accelSample{};
    Struct_BMI088_Sample gyroSample{};
    uint64_t newestTimestamp = 0U;
    bool stateChanged = false;

    for (;;)
    {
        const bool haveAccel = accelQueue_.Peek(accelSample);
        const bool haveGyro = gyroQueue_.Peek(gyroSample);
        if (!haveAccel && !haveGyro)
        {
            break;
        }

        Struct_BMI088_Sample sample{};
        const bool takeAccel = haveAccel &&
            (!haveGyro || accelSample.timestamp_us < gyroSample.timestamp_us);
        if (takeAccel)
        {
            (void)accelQueue_.Pop(sample);
            if (sample.valid)
            {
                (void)vqf_.updateAcc(sample.value);
                taskENTER_CRITICAL();
                originalAccel_ = {sample.value[0], sample.value[1], sample.value[2]};
                taskEXIT_CRITICAL();
                stateChanged = true;
            }
        }
        else
        {
            (void)gyroQueue_.Pop(sample);
            if (sample.valid)
            {
                (void)vqf_.updateGyr(sample.value);
                taskENTER_CRITICAL();
                originalGyro_ = {sample.value[0], sample.value[1], sample.value[2]};
                taskEXIT_CRITICAL();
                stateChanged = true;
            }
        }
        newestTimestamp = std::max(newestTimestamp, sample.timestamp_us);
    }

    if (stateChanged)
    {
        PublishState(newestTimestamp);
    }
}

void Class_BMI088::PublishState(uint64_t timestampUs)
{
    float quaternion[4];
    float bias[3];
    vqf_.getQuat6D(quaternion);
    vqf_.getBiasEstimate(bias);

    Struct_BMI088_Attitude next{};
    next.quat = {quaternion[0], quaternion[1], quaternion[2], quaternion[3]};
    next.gyro_bias = {bias[0], bias[1], bias[2]};
    next.rest_detected = vqf_.getRestDetected();
    next.timestamp_us = timestampUs;

    taskENTER_CRITICAL();
    next.accel = originalAccel_;
    next.gyro = originalGyro_;
    published_ = next;
    taskEXIT_CRITICAL();
}

void Class_BMI088::StartTransferFromIsr(Transfer transfer, uint64_t timestampUs)
{
    if (activeTransfer_ != Transfer::None || recoveryPending_)
    {
        return;
    }
    activeTransfer_ = transfer;
    activeTransferTimestamp_ = timestampUs;
    activeTransferStartTimestamp_ = SYS_Timestamp.Get_Now_Microsecond();
    const uint8_t status = (transfer == Transfer::Accel)
        ? accel_.SPI_Request_Accel() : gyro_.SPI_Request_Gyro();
    if (status == HAL_OK)
    {
        return;
    }

    ++spiErrorCount_;
    recoveryPending_ = true;
}

void Class_BMI088::StartPendingTransferFromIsr()
{
    if (recoveryPending_ || activeTransfer_ != Transfer::None || (!accelReady_ && !gyroReady_))
    {
        return;
    }

    const bool takeAccel = accelReady_ &&
        (!gyroReady_ || accelReadyTimestamp_ <= gyroReadyTimestamp_);
    if (takeAccel)
    {
        const uint64_t timestamp = accelReadyTimestamp_;
        accelReady_ = false;
        StartTransferFromIsr(Transfer::Accel, timestamp);
    }
    else
    {
        const uint64_t timestamp = gyroReadyTimestamp_;
        gyroReady_ = false;
        StartTransferFromIsr(Transfer::Gyro, timestamp);
    }
}

void Class_BMI088::RecoverSpiFromTask()
{
    // EXTI may keep recording pending DRDYs, but recoveryPending_ prevents DMA starts.
    // SPI/DMA callbacks are excluded until HAL and the shared buffers are consistent.
    taskENTER_CRITICAL();
    recoveryPending_ = true;
    HAL_NVIC_DisableIRQ(DMA2_Stream3_IRQn);
    HAL_NVIC_DisableIRQ(DMA2_Stream4_IRQn);
    HAL_NVIC_DisableIRQ(SPI2_IRQn);
    taskEXIT_CRITICAL();

    const HAL_StatusTypeDef status = HAL_SPI_Abort(&hspi2);
    HAL_GPIO_WritePin(BMI088_ACCEL__SPI_CS_GPIO_Port,
                      BMI088_ACCEL__SPI_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BMI088_GYRO__SPI_CS_GPIO_Port,
                      BMI088_GYRO__SPI_CS_Pin, GPIO_PIN_SET);
    if (status != HAL_OK)
    {
        ++spiErrorCount_;
        // A failed abort can leave hardware state inconsistent. Reinitialize in
        // task context, with the interrupt producers still gated.
        (void)HAL_SPI_DeInit(&hspi2);
        __HAL_RCC_SPI2_FORCE_RESET();
        __HAL_RCC_SPI2_RELEASE_RESET();
        if (HAL_SPI_Init(&hspi2) != HAL_OK)
        {
            ++spiErrorCount_;
            return;
        }
    }
    taskENTER_CRITICAL();
    SPI2_Manage_Object.Activate_GPIOx = nullptr;
    SPI2_Manage_Object.Rx_Buffer_Length = 0U;
    SPI2_Manage_Object.Tx_Buffer_Length = 0U;
    activeTransfer_ = Transfer::None;
    recoveryPending_ = false;
    ++recoveryCount_;
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream3_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream4_IRQn);
    HAL_NVIC_ClearPendingIRQ(SPI2_IRQn);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);
    HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
    HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
    // This start runs under the same priority-5 exclusion as the ISR path.
    // StartPendingTransferFromIsr itself makes no RTOS calls.
    StartPendingTransferFromIsr();
    taskEXIT_CRITICAL();
}

void Class_BMI088::NotifyFromIsr(uint32_t bits)
{
    if (vqfTaskHandle_ != nullptr)
    {
        BaseType_t higherPriorityTaskWoken = pdFALSE;
        (void)xTaskNotifyFromISR(vqfTaskHandle_, bits, eSetBits,
                                 &higherPriorityTaskWoken);
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }
}
