#ifndef SSR_XCP_BYTE_QUEUE_H
#define SSR_XCP_BYTE_QUEUE_H

#include <atomic>
#include <stddef.h>
#include <stdint.h>

template <size_t Capacity>
class XcpByteQueue
{
    static_assert(Capacity > 1U, "queue capacity must be greater than one");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "queue capacity must be a power of two");

public:
    bool Push(const uint8_t *data, size_t length)
    {
        if (data == nullptr && length != 0U) return false;
        uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (length > Capacity - static_cast<size_t>(tail - head)) return false;
        for (size_t i = 0; i < length; ++i)
        {
            bytes_[(tail + static_cast<uint32_t>(i)) & (Capacity - 1U)] = data[i];
        }
        tail_.store(tail + static_cast<uint32_t>(length), std::memory_order_release);
        return true;
    }

    size_t Pop(uint8_t *data, size_t capacity)
    {
        if (data == nullptr || capacity == 0U) return 0U;
        uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        const size_t count = (tail - head < capacity) ? (tail - head) : capacity;
        for (size_t i = 0; i < count; ++i)
        {
            data[i] = bytes_[(head + static_cast<uint32_t>(i)) & (Capacity - 1U)];
        }
        head_.store(head + static_cast<uint32_t>(count), std::memory_order_release);
        return count;
    }

    size_t PopExact(uint8_t *data, size_t length)
    {
        if (data == nullptr || length == 0U || length > Capacity) return 0U;
        uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        if (tail - head < length) return 0U;

        for (size_t i = 0; i < length; ++i)
        {
            data[i] = bytes_[(head + static_cast<uint32_t>(i)) & (Capacity - 1U)];
        }
        head_.store(head + static_cast<uint32_t>(length), std::memory_order_release);
        return length;
    }

    void Clear()
    {
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        head_.store(tail, std::memory_order_release);
    }

private:
    uint8_t bytes_[Capacity]{};
    std::atomic<uint32_t> head_{0U};
    std::atomic<uint32_t> tail_{0U};
};

#endif
