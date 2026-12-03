#include "external_mode_task.h"

#include "4_Task/ExternalMode/xcp_platform_custom.h"
#include "2_Device/BSP/BMI088/bsp_bmi088.h"
#include "cmsis_os2.h"
#include "ext_mode.h"
#include "EXT_IMU_Test.h"
#include "4_Task/ExternalMode/xcp_rtiostream.h"
#include "2_Device/BSP/Buzzer/bsp_buzzer.h"
#include "main.h"
#include "usart.h"

#include <atomic>
#include <cstdio>
#include <cstdint>

EXT_IMU_Test EXT_IMU_Test_Obj;

namespace
{
constexpr ScopeChannelMode scopeChannelMode = ScopeChannelMode::YawPitchVqfLoad;
osSemaphoreId_t modelTickSemaphore = nullptr;
osThreadId_t modelTaskHandle = nullptr;
osThreadId_t xcpTaskHandle = nullptr;
std::atomic<bool> xcpInitialized{false};
std::atomic<uint32_t> vqfCycles{0U};
uint32_t xcpRateWindowStartMs = 0U;
uint32_t xcpRateWindowStartCycles = 0U;
bool xcpRateWindowStarted = false;
real32_T measuredVqfMillisecondsPerSecond = 0.0F;

void ReportXcpStatus(const char *message, extmodeErrorCode_T code)
{
    char buffer[80];
    const int length = (code == EXTMODE_SUCCESS)
        ? std::snprintf(buffer, sizeof(buffer), "XCP: %s\r\n", message)
        : std::snprintf(buffer, sizeof(buffer), "XCP ERROR: %s=%ld\r\n",
                        message, static_cast<long>(code));
    if (length > 0)
    {
        const uint16_t bytesToSend = static_cast<uint16_t>(
            (length >= static_cast<int>(sizeof(buffer))) ? sizeof(buffer) - 1U : length);
        (void)HAL_UART_Transmit(&huart10, reinterpret_cast<uint8_t *>(buffer),
                                bytesToSend, 100U);
    }
}

void ReportModelChecksums()
{
    const auto *checksums = EXT_IMU_Test_Obj.getRTM()->Sizes.checksums;
    char buffer[128];
    const int length = std::snprintf(
        buffer, sizeof(buffer), "XCP MODEL CK=%lu,%lu,%lu,%lu\r\n",
        static_cast<unsigned long>(checksums[0]),
        static_cast<unsigned long>(checksums[1]),
        static_cast<unsigned long>(checksums[2]),
        static_cast<unsigned long>(checksums[3]));
    if (length > 0)
    {
        const uint16_t bytesToSend = static_cast<uint16_t>(
            (length >= static_cast<int>(sizeof(buffer))) ? sizeof(buffer) - 1U : length);
        (void)HAL_UART_Transmit(&huart10, reinterpret_cast<uint8_t *>(buffer),
                                bytesToSend, 100U);
    }
}

[[noreturn]] void SignalXcpFault(uint8_t phase, extmodeErrorCode_T code)
{
    xcpInitialized.store(false, std::memory_order_release);
    if (modelTaskHandle != nullptr)
    {
        (void)osThreadSuspend(modelTaskHandle);
    }

    BSP_Buzzer.Init(BUZZER_FREQUENCY_C5, 0.0f);
    const uint32_t magnitude = (code < 0)
        ? static_cast<uint32_t>(-static_cast<int32_t>(code))
        : static_cast<uint32_t>(code);
    const auto playDigit = [](uint32_t digit)
    {
        const uint32_t pulses = (digit == 0U) ? 10U : digit;
        for (uint32_t i = 0; i < pulses; ++i)
        {
            BSP_Buzzer.Set_Loudness(0.45f);
            osDelay(100U);
            BSP_Buzzer.Set_Loudness(0.0f);
            osDelay(120U);
        }
    };

    for (;;)
    {
        for (uint8_t i = 0; i < phase; ++i)
        {
            BSP_Buzzer.Set_Loudness(0.45f);
            osDelay(300U);
            BSP_Buzzer.Set_Loudness(0.0f);
            osDelay(180U);
        }
        osDelay(700U);
        if (magnitude >= 100U)
        {
            playDigit((magnitude / 100U) % 10U);
            osDelay(500U);
        }
        if (magnitude >= 10U)
        {
            playDigit((magnitude / 10U) % 10U);
            osDelay(500U);
        }
        playDigit(magnitude % 10U);
        osDelay(1400U);
    }
}
}

static void ModelTask(void *)
{
    for (;;)
    {
        if (osSemaphoreAcquire(modelTickSemaphore, osWaitForever) != osOK)
        {
            continue;
        }
        while (!xcpInitialized.load(std::memory_order_acquire))
        {
            osDelay(1U);
        }

        const uint32_t nowMs = HAL_GetTick();
        if (!xcpRateWindowStarted)
        {
            vqfCycles.exchange(0U, std::memory_order_acq_rel);
            xcpRateWindowStartMs = nowMs;
            xcpRateWindowStartCycles = DWT->CYCCNT;
            xcpRateWindowStarted = true;
        }
        else
        {
            const uint32_t elapsedMs = nowMs - xcpRateWindowStartMs;
            if (elapsedMs >= 1000U)
            {
                const uint32_t vqfWindowCycles =
                    vqfCycles.exchange(0U, std::memory_order_acq_rel);
                const uint32_t windowCycles =
                    static_cast<uint32_t>(DWT->CYCCNT - xcpRateWindowStartCycles);
                const real32_T cyclesToMsPerSecond =
                    (windowCycles == 0U) ? 0.0F :
                    1000.0F / static_cast<real32_T>(windowCycles);
                measuredVqfMillisecondsPerSecond =
                    static_cast<real32_T>(vqfWindowCycles) * cyclesToMsPerSecond;
                xcpRateWindowStartMs = nowMs;
                xcpRateWindowStartCycles = DWT->CYCCNT;
            }
        }

        const Struct_BMI088_Attitude attitude = BSP_BMI088.Get_Attitude();
        EXT_IMU_Test::ExtU_EXT_IMU_Test_T inputs{};
        switch (scopeChannelMode)
        {
        case ScopeChannelMode::YawPitchRoll:
            inputs.In1[0] = attitude.euler.yaw;
            inputs.In1[1] = attitude.euler.pitch;
            inputs.In1[2] = attitude.euler.roll;
            break;
        case ScopeChannelMode::YawBiasZVqfLoad:
            inputs.In1[0] = attitude.euler.yaw;
            inputs.In1[1] = attitude.gyro_bias.z;
            inputs.In1[2] = measuredVqfMillisecondsPerSecond;
            break;
        case ScopeChannelMode::YawPitchVqfLoad:
        default:
            inputs.In1[0] = attitude.euler.yaw;
            inputs.In1[1] = attitude.euler.pitch;
            inputs.In1[2] = measuredVqfMillisecondsPerSecond;
            break;
        }
        EXT_IMU_Test_Obj.setExternalInputs(&inputs);
        EXT_IMU_Test_Obj.step();

        const extmodeSimulationTime_T simulationTime =
            static_cast<extmodeSimulationTime_T>(EXT_IMU_Test_Obj.getRTM()->Timing.taskTime0);
        (void)extmodeEvent(0U, simulationTime);
    }
}

static void XcpBackgroundTask(void *)
{
    const extmodeErrorCode_T argsResult = extmodeParseArgs(0, nullptr);
    if (argsResult != EXTMODE_SUCCESS)
    {
        SignalXcpFault(1U, argsResult);
    }
    const extmodeErrorCode_T initResult = extmodeInit(
        EXT_IMU_Test_Obj.getRTM()->extModeInfo, &EXT_IMU_Test_Obj.getRTM()->Timing.tFinal);
    if (initResult != EXTMODE_SUCCESS)
    {
        (void)rtIOStreamClose(10);
        SignalXcpFault(1U, initResult);
    }
    xcpInitialized.store(true, std::memory_order_release);

    for (;;)
    {
        const extmodeErrorCode_T result = extmodeBackgroundRun();
        if (result != EXTMODE_SUCCESS && result != EXTMODE_EMPTY)
        {
            const extmodeErrorCode_T resetResult = extmodeReset();
            (void)rtIOStreamClose(10);
            if (resetResult != EXTMODE_SUCCESS)
            {
                SignalXcpFault(3U, resetResult);
            }
            SignalXcpFault(2U, result);
        }
        osDelay(1U);
    }
}

void ExternalMode_Task_Init()
{
    ReportXcpStatus("TASK SETUP START", EXTMODE_SUCCESS);
    EXT_IMU_Test_Obj.initialize();
    ReportModelChecksums();
    ReportXcpStatus("MODEL INIT DONE", EXTMODE_SUCCESS);
    EXT_IMU_Test_Obj.getRTM()->Timing.tFinal = EXTMODE_SIMULATION_RUN_FOREVER;
    xcpRateWindowStartMs = HAL_GetTick();
    modelTickSemaphore = osSemaphoreNew(1U, 0U, nullptr);
    const osThreadAttr_t xcpTaskAttributes = {
        .name = "XcpBackground",
        .stack_size = 2048U,
        .priority = osPriorityNormal
    };
    const osThreadAttr_t modelTaskAttributes = {
        .name = "ExternalModel",
        .stack_size = 2048U,
        .priority = osPriorityAboveNormal
    };
    if (modelTickSemaphore == nullptr)
    {
        ReportXcpStatus("SEMAPHORE CREATE FAILED", EXTMODE_ERROR);
        Error_Handler();
    }
    xcpTaskHandle = osThreadNew(XcpBackgroundTask, nullptr, &xcpTaskAttributes);
    modelTaskHandle = osThreadNew(ModelTask, nullptr, &modelTaskAttributes);
    if (xcpTaskHandle == nullptr || modelTaskHandle == nullptr)
    {
        ReportXcpStatus("THREAD CREATE FAILED", EXTMODE_ERROR);
        Error_Handler();
    }
    ReportXcpStatus("THREADS CREATED", EXTMODE_SUCCESS);
}

void ExternalMode_Notify_1ms_FromISR()
{
    if (modelTickSemaphore != nullptr)
    {
        (void)osSemaphoreRelease(modelTickSemaphore);
    }
}

void ExternalMode_RecordVqfCycles(uint32_t cycles)
{
    if (!xcpInitialized.load(std::memory_order_relaxed))
    {
        return;
    }

    vqfCycles.fetch_add(cycles, std::memory_order_relaxed);
}

