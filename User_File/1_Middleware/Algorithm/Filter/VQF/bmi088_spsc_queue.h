#ifndef BMI088_SPSC_QUEUE_H
#define BMI088_SPSC_QUEUE_H

#include <atomic>
#include <cstddef>
#include <cstdint>

template<typename T, size_t Capacity>
class Class_SPSC_Queue
{
    static_assert(Capacity > 1U, "SPSC queue capacity must be greater than one");
    static_assert((Capacity & (Capacity - 1U)) == 0U,
                  "SPSC queue capacity must be a power of two");
    static_assert(ATOMIC_INT_LOCK_FREE == 2,
                  "SPSC queue requires lock-free 32-bit atomics");

public:
    bool Push(const T &item)
    {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        if (head - tail >= Capacity)
        {
            return false;
        }
        entries_[head & (Capacity - 1U)] = item;
        head_.store(head + 1U, std::memory_order_release);
        return true;
    }

    bool Peek(T &item) const
    {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (tail == head)
        {
            return false;
        }
        item = entries_[tail & (Capacity - 1U)];
        return true;
    }

    bool Pop(T &item)
    {
        if (!Peek(item))
        {
            return false;
        }
        tail_.store(tail_.load(std::memory_order_relaxed) + 1U,
                    std::memory_order_release);
        return true;
    }

    bool IsEmpty() const
    {
        return tail_.load(std::memory_order_acquire) ==
               head_.load(std::memory_order_acquire);
    }

    void Clear()
    {
        tail_.store(head_.load(std::memory_order_acquire),
                    std::memory_order_release);
    }

private:
    T entries_[Capacity]{};
    alignas(4) std::atomic<uint32_t> head_{0U};
    alignas(4) std::atomic<uint32_t> tail_{0U};
};

#endif
