#include "xcp_rtiostream.h"

#include "1_Middleware/Driver/UART/drv_uart.h"
#include "4_Task/ExternalMode/xcp_byte_queue.h"
#include "usart.h"

#include <atomic>
#include <stdint.h>

namespace
{
constexpr int kStreamId = 10;
constexpr size_t kRxQueueCapacity = 4096U;
constexpr uint32_t kTransmitTimeoutMs = 100U;

XcpByteQueue<kRxQueueCapacity> rx_queue;
std::atomic<bool> stream_open{false};
std::atomic<bool> rx_overflow{false};
std::atomic<uint32_t> tx_send_calls{0U};
std::atomic<uint32_t> tx_sent_bytes{0U};
std::atomic<uint32_t> tx_blocked_cycles{0U};
std::atomic<uint32_t> rx_incomplete_polls{0U};

void EnableCycleCounter()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void RecordTransmitDuration(uint32_t elapsedCycles)
{
    tx_blocked_cycles.fetch_add(elapsedCycles, std::memory_order_relaxed);
}

void Uart10ReceiveCallback(uint8_t *data, uint16_t length)
{
    if (!rx_queue.Push(data, length))
    {
        rx_overflow.store(true, std::memory_order_release);
    }
}
}

extern "C" int rtIOStreamOpen(int argc, void *argv[])
{
    (void)argc;
    (void)argv;
    bool expected = false;
    if (!stream_open.compare_exchange_strong(expected, true, std::memory_order_acq_rel))
    {
        return RTIOSTREAM_ERROR;
    }

    rx_queue.Clear();
    rx_overflow.store(false, std::memory_order_release);
    tx_send_calls.store(0U, std::memory_order_release);
    tx_sent_bytes.store(0U, std::memory_order_release);
    tx_blocked_cycles.store(0U, std::memory_order_release);
    rx_incomplete_polls.store(0U, std::memory_order_release);
    EnableCycleCounter();
    if (UART_Init(&huart10, Uart10ReceiveCallback) != HAL_OK)
    {
        stream_open.store(false, std::memory_order_release);
        return RTIOSTREAM_ERROR;
    }
    return kStreamId;
}

extern "C" int rtIOStreamSend(int streamID, const void *src, size_t size, size_t *sizeSent)
{
    if (sizeSent != nullptr) *sizeSent = 0U;
    if (streamID != kStreamId || !stream_open.load(std::memory_order_acquire) ||
        src == nullptr || sizeSent == nullptr || size == 0U)
    {
        return RTIOSTREAM_ERROR;
    }

    const uint8_t *bytes = static_cast<const uint8_t *>(src);
    size_t sent = 0U;
    const uint32_t startCycles = DWT->CYCCNT;
    while (sent < size)
    {
        const uint16_t chunk = static_cast<uint16_t>(
            (size - sent > UINT16_MAX) ? UINT16_MAX : (size - sent));
        if (HAL_UART_Transmit(&huart10, const_cast<uint8_t *>(bytes + sent),
                              chunk, kTransmitTimeoutMs) != HAL_OK)
        {
            RecordTransmitDuration(static_cast<uint32_t>(DWT->CYCCNT - startCycles));
            *sizeSent = sent;
            return RTIOSTREAM_ERROR;
        }
        sent += chunk;
    }
    RecordTransmitDuration(static_cast<uint32_t>(DWT->CYCCNT - startCycles));
    *sizeSent = sent;
    tx_send_calls.fetch_add(1U, std::memory_order_relaxed);
    tx_sent_bytes.fetch_add(static_cast<uint32_t>(sent), std::memory_order_relaxed);
    return RTIOSTREAM_NO_ERROR;
}

extern "C" int rtIOStreamRecv(int streamID, void *dst, size_t size, size_t *sizeRecvd)
{
    if (sizeRecvd != nullptr) *sizeRecvd = 0U;
    if (streamID != kStreamId || !stream_open.load(std::memory_order_acquire) ||
        dst == nullptr || sizeRecvd == nullptr || size == 0U ||
        rx_overflow.load(std::memory_order_acquire))
    {
        return RTIOSTREAM_ERROR;
    }

    *sizeRecvd = rx_queue.PopExact(static_cast<uint8_t *>(dst), size);
    if (*sizeRecvd == 0U)
    {
        rx_incomplete_polls.fetch_add(1U, std::memory_order_relaxed);
    }
    return RTIOSTREAM_NO_ERROR;
}

extern "C" int rtIOStreamClose(int streamID)
{
    if (streamID != kStreamId) return RTIOSTREAM_ERROR;
    if (!stream_open.exchange(false, std::memory_order_acq_rel)) return RTIOSTREAM_NO_ERROR;

    const HAL_StatusTypeDef result = HAL_UART_AbortReceive(&huart10);
    rx_queue.Clear();
    rx_overflow.store(false, std::memory_order_release);
    return result == HAL_OK ? RTIOSTREAM_NO_ERROR : RTIOSTREAM_ERROR;
}

extern "C" void XcpUart10_GetAndResetTxStats(uint32_t *sendCalls, uint32_t *sentBytes,
                                              uint32_t *blockedCycles)
{
    if (sendCalls != nullptr)
    {
        *sendCalls = tx_send_calls.exchange(0U, std::memory_order_acq_rel);
    }
    if (sentBytes != nullptr)
    {
        *sentBytes = tx_sent_bytes.exchange(0U, std::memory_order_acq_rel);
    }
    if (blockedCycles != nullptr)
    {
        *blockedCycles = tx_blocked_cycles.exchange(0U, std::memory_order_acq_rel);
    }
}

extern "C" void XcpUart10_GetAndResetRxStats(uint32_t *incompletePolls)
{
    if (incompletePolls != nullptr)
    {
        *incompletePolls =
            rx_incomplete_polls.exchange(0U, std::memory_order_acq_rel);
    }
}
