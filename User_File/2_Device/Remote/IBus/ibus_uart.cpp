#include "ibus_uart.h"

#include "1_Middleware/Driver/UART/drv_uart.h"

namespace
{
ibus::Parser receiver;
bool initialized = false;
volatile bool restart_needed = false;
bool abort_pending = false;

HAL_StatusTypeDef StartReceive()
{
    const HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_DMA(
        &huart7, UART7_Manage_Object.Rx_Buffer_Active, UART_BUFFER_SIZE);
    restart_needed = (result != HAL_OK);
    return result;
}

void OnReceive(uint8_t *buffer, uint16_t length)
{
    // drv_uart has swapped the buffers; restart the other buffer before parsing.
    StartReceive();
    receiver.Feed(buffer, length, HAL_GetTick());
}

void OnError()
{
    receiver.DiscardPartialFrame();
    restart_needed = true;
    // Non-blocking abort: never wait for a HAL tick timeout in an ISR or while
    // interrupts are masked. HAL's existing completion path restores RxState.
    abort_pending = (HAL_UART_AbortReceive_IT(&huart7) == HAL_OK);
    if (huart7.RxState == HAL_UART_STATE_READY)
    {
        abort_pending = false;
        StartReceive();
    }
}
} // namespace

HAL_StatusTypeDef IBus_Uart_Init(uint32_t timeout_ms)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    // This is a startup API, not a runtime protocol switch.
    if (initialized)
    {
        __set_PRIMASK(mask);
        return HAL_BUSY;
    }
    receiver = ibus::Parser(timeout_ms);
    initialized = true;
    const HAL_StatusTypeDef result = UART_Init(&huart7, OnReceive, OnError);
    restart_needed = (result != HAL_OK);
    __set_PRIMASK(mask);
    return result;
}

void IBus_Uart_Poll()
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (initialized && restart_needed)
    {
        if (huart7.RxState != HAL_UART_STATE_READY && !abort_pending)
        {
            abort_pending = (HAL_UART_AbortReceive_IT(&huart7) == HAL_OK);
        }
        if (huart7.RxState == HAL_UART_STATE_READY)
        {
            abort_pending = false;
            receiver.DiscardPartialFrame();
            StartReceive();
        }
    }
    __set_PRIMASK(mask);
}

ibus::Snapshot IBus_GetSnapshot()
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const ibus::Snapshot result = receiver.GetSnapshot(HAL_GetTick());
    __set_PRIMASK(mask);
    return result;
}
