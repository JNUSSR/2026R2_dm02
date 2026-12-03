#include "rtwtypes.h"
#include "xcp_platform_custom.h"

#ifdef XCP_PLATFORM_HOST_TEST
#if defined(_WIN32)
#include <windows.h>
#else
#include <time.h>
#endif
#else
#include "main.h"
#endif

extern "C" uint8_T *xcpAddressGet(uint8_T addressExtension, uint32_T address)
{
    if (addressExtension != 0U)
    {
        return nullptr;
    }
    return reinterpret_cast<uint8_T *>(static_cast<uintptr_t>(address));
}

extern "C" void xcpSleep(uint32_T seconds, uint32_T microseconds)
{
#ifdef XCP_PLATFORM_HOST_TEST
#if defined(_WIN32)
    const uint64_t totalMicroseconds =
        static_cast<uint64_t>(seconds) * 1000000ULL + microseconds;
    if (totalMicroseconds != 0U)
    {
        const DWORD milliseconds = static_cast<DWORD>((totalMicroseconds + 999ULL) / 1000ULL);
        Sleep(milliseconds);
    }
#else
    struct timespec duration;
    duration.tv_sec = seconds + microseconds / 1000000U;
    duration.tv_nsec = static_cast<long>(microseconds % 1000000U) * 1000L;
    if (duration.tv_sec != 0 || duration.tv_nsec != 0L)
    {
        nanosleep(&duration, nullptr);
    }
#endif
#else
    uint64_t totalMicroseconds =
        static_cast<uint64_t>(seconds) * 1000000ULL + microseconds;
    const uint32_t wholeMilliseconds = static_cast<uint32_t>(
        (totalMicroseconds > 1000ULL) ? (totalMicroseconds / 1000ULL) - 1ULL : 0ULL);
    if (wholeMilliseconds != 0U)
    {
        osDelay(wholeMilliseconds);
        totalMicroseconds -= static_cast<uint64_t>(wholeMilliseconds) * 1000ULL;
    }

    if (totalMicroseconds == 0U)
    {
        return;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint64_t cycles =
        (static_cast<uint64_t>(SystemCoreClock) * totalMicroseconds) / 1000000ULL;
    const uint32_t start = DWT->CYCCNT;
    while (static_cast<uint32_t>(DWT->CYCCNT - start) < cycles)
    {
    }
#endif
}
