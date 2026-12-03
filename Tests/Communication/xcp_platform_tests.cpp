#define XCP_PLATFORM_HOST_TEST 1
#define XCP_TIMESTAMP_BASED_ON_SIMULATION_TIME 1
#include "rtwtypes.h"
#include "4_Task/ExternalMode/xcp_platform_custom.h"

#include <assert.h>

int main()
{
    XCP_MUTEX_DEFINE(lock);
    XCP_MUTEX_INIT(lock);
    XCP_MUTEX_LOCK(lock);
    XCP_MUTEX_UNLOCK(lock);
    assert(XCP_ADDRESS_GET(0U, 0U) == nullptr);
#if defined(_WIN32)
    CloseHandle(lock);
#else
    pthread_mutex_destroy(&lock);
#endif
    return 0;
}
