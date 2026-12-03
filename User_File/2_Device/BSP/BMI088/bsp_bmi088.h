#ifndef BSP_BMI088_H
#define BSP_BMI088_H

#include "Accel/bsp_bmi088_accel.h"
#include "Gyro/bsp_bmi088_gyro.h"
#include "1_Middleware/Algorithm/Filter/VQF/alg_filter_vqf.h"
#include "1_Middleware/Algorithm/Filter/VQF/bmi088_spsc_queue.h"
#include "FreeRTOS.h"
#include "task.h"

#include <cstdint>

struct Struct_BMI088_Vec3
{
    float x;
    float y;
    float z;
};

struct Struct_BMI088_Quat
{
    float w;
    float x;
    float y;
    float z;
};

struct Struct_BMI088_Euler
{
    float yaw;
    float pitch;
    float roll;
};

struct Struct_BMI088_Attitude
{
    Struct_BMI088_Quat quat;
    Struct_BMI088_Euler euler;
    Struct_BMI088_Vec3 accel;
    Struct_BMI088_Vec3 gyro;
    Struct_BMI088_Vec3 gyro_bias;
    bool rest_detected;
    uint64_t timestamp_us;
};

struct Struct_BMI088_Sample
{
    float value[3];
    uint64_t timestamp_us;
    bool valid;
};

class Class_BMI088
{
public:
    void Init();
    void Start_VQF_Task();
    void SPI_RxCpltCallback(uint8_t *tx,
                            uint8_t *rx,
                            uint16_t txLength,
                            uint16_t rxLength);
    void EXTI_Flag_Callback(uint16_t gpioPin);
    void TIM_1ms_Watchdog_Callback();

    Struct_BMI088_Quat Get_Quaternion() const;
    Struct_BMI088_Euler Get_Euler_Angle() const;
    Struct_BMI088_Attitude Get_Attitude() const;
    Struct_BMI088_Vec3 Get_Original_Accel() const;
    Struct_BMI088_Vec3 Get_Original_Gyro() const;
    uint32_t Get_Overrun_Count() const;
    uint32_t Get_Recovery_Count() const;
    uint32_t Get_Ready_Overrun_Count() const;
    uint32_t Get_Queue_Drop_Count() const;
    uint32_t Get_SPI_Error_Count() const;

private:
    enum class Transfer : uint8_t
    {
        None,
        Accel,
        Gyro,
    };

    static constexpr uint32_t VQF_TASK_STACK_DEPTH = 2048U;
    static constexpr uint32_t NOTIFY_DATA_READY = 0x01U;
    static constexpr uint32_t NOTIFY_RECOVERY = 0x02U;
    static constexpr uint32_t TRANSFER_TIMEOUT_US = 2000U;

    Class_BMI088_Accel accel_;
    Class_BMI088_Gyro gyro_;
    Class_Filter_VQF vqf_{0.001, 0.00125};
    Class_SPSC_Queue<Struct_BMI088_Sample, 8U> accelQueue_;
    Class_SPSC_Queue<Struct_BMI088_Sample, 8U> gyroQueue_;

    volatile bool initialized_ = false;
    volatile bool runtimeStarted_ = false;
    volatile bool recoveryPending_ = false;
    volatile Transfer activeTransfer_ = Transfer::None;
    volatile Transfer initializingDevice_ = Transfer::None;
    volatile bool accelReady_ = false;
    volatile bool gyroReady_ = false;
    volatile uint64_t accelReadyTimestamp_ = 0U;
    volatile uint64_t gyroReadyTimestamp_ = 0U;
    volatile uint64_t activeTransferTimestamp_ = 0U;
    volatile uint64_t activeTransferStartTimestamp_ = 0U;
    volatile uint32_t readyOverrunCount_ = 0U;
    volatile uint32_t queueDropCount_ = 0U;
    volatile uint32_t recoveryCount_ = 0U;
    volatile uint32_t spiErrorCount_ = 0U;

    Struct_BMI088_Attitude published_{};
    Struct_BMI088_Vec3 originalAccel_{};
    Struct_BMI088_Vec3 originalGyro_{};
    TaskHandle_t vqfTaskHandle_ = nullptr;

    void VQF_Task();
    void ProcessQueuedSamples();
    void PublishState(uint64_t timestampUs);
    void StartTransferFromIsr(Transfer transfer, uint64_t timestampUs);
    void StartPendingTransferFromIsr();
    void RecoverSpiFromTask();
    void NotifyFromIsr(uint32_t bits);
};

extern Class_BMI088 BSP_BMI088;

#endif
