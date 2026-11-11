#ifndef SSR_IBUS_UART_H
#define SSR_IBUS_UART_H

#include "5_Protocol/IBus/ibus.h"
#include "stm32h7xx_hal.h"

// UART7 only. Call Init once from the selected communication task, then Poll
// every 10 ms to retry failed receive starts. Do not share UART7 with another task.
HAL_StatusTypeDef IBus_Uart_Init(uint32_t timeout_ms = ibus::kDefaultTimeoutMs);
void IBus_Uart_Poll();
ibus::Snapshot IBus_GetSnapshot();

#endif
