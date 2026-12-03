#ifndef SSR_EXTERNAL_MODE_TASK_H
#define SSR_EXTERNAL_MODE_TASK_H

#include <stdint.h>

enum class ScopeChannelMode : uint8_t
{
    YawPitchVqfLoad,
    YawPitchRoll,
    YawBiasZVqfLoad,
    YawBiasZRawGyroZ,
    YawBiasZRest,
};

void ExternalMode_Task_Init();
void ExternalMode_Notify_1ms_FromISR();
// DWT delta around VQF batch processing is elapsed time, including preemption and ISRs.
void ExternalMode_RecordVqfCycles(uint32_t cycles);

#endif
