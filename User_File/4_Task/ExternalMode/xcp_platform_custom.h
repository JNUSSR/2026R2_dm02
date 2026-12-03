#ifndef SSR_XCP_PLATFORM_CUSTOM_H
#define SSR_XCP_PLATFORM_CUSTOM_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "rtwtypes.h"

#ifdef XCP_PLATFORM_HOST_TEST
#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <pthread.h>
#endif
#else
#include "cmsis_os2.h"
#endif

#define XCP_PRINTF printf

#ifdef XCP_PLATFORM_HOST_TEST
#if defined(_WIN32)
#define XCP_MUTEX_DEFINE(lock) HANDLE lock
#define XCP_MUTEX_INIT(lock) ((lock) = CreateMutex(NULL, FALSE, NULL))
#define XCP_MUTEX_LOCK(lock) ((void)WaitForSingleObject((lock), INFINITE))
#define XCP_MUTEX_UNLOCK(lock) ((void)ReleaseMutex((lock)))
#else
#define XCP_MUTEX_DEFINE(lock) pthread_mutex_t lock
#define XCP_MUTEX_INIT(lock) ((void)pthread_mutex_init(&(lock), NULL))
#define XCP_MUTEX_LOCK(lock) ((void)pthread_mutex_lock(&(lock)))
#define XCP_MUTEX_UNLOCK(lock) ((void)pthread_mutex_unlock(&(lock)))
#endif
#else
#define XCP_MUTEX_DEFINE(lock) osMutexId_t lock
#define XCP_MUTEX_INIT(lock)           \
    do                                 \
    {                                  \
        if ((lock) == NULL)            \
        {                              \
            (lock) = osMutexNew(NULL); \
        }                              \
    } while (0)
#define XCP_MUTEX_LOCK(lock) ((void)osMutexAcquire((lock), osWaitForever))
#define XCP_MUTEX_UNLOCK(lock) ((void)osMutexRelease((lock)))
#endif

#define XCP_ADDRESS_GET(addressExtension, address) \
    xcpAddressGet((addressExtension), (address))

#define XCP_SLEEP(seconds, microseconds) \
    xcpSleep((seconds), (microseconds))

#define XCP_MEM_BARRIER() __sync_synchronize()

#define XCP_DO_PRAGMA(x) _Pragma(#x)
#define XCP_DO_PRAGMA_EXPAND(x) XCP_DO_PRAGMA(x)
#define XCP_PRAGMA_PACK_BEGIN(n) XCP_DO_PRAGMA_EXPAND(pack(push, n))
#define XCP_PRAGMA_PACK_END() _Pragma("pack(pop)")
#define XCP_ATTRIBUTE_ALIGNED(n) __attribute__((aligned(n)))
#define XCP_ATTRIBUTE_PACKED __attribute__((packed))

#ifdef __cplusplus
extern "C" {
#endif

uint8_T *xcpAddressGet(uint8_T addressExtension, uint32_T address);
void xcpSleep(uint32_T seconds, uint32_T microseconds);

#ifdef __cplusplus
}
#endif

#endif
