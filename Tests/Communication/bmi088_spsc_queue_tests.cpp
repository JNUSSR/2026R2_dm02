#include "bmi088_spsc_queue.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <thread>

struct Sample
{
    uint32_t sequence;
};

int main()
{
    Class_SPSC_Queue<Sample, 8U> queue;
    for (uint32_t i = 0U; i < 8U; ++i)
    {
        assert(queue.Push({i}));
    }

    uint32_t dropped = 0U;
    if (!queue.Push({8U}))
    {
        ++dropped;
    }
    assert(dropped == 1U);

    Sample sample{};
    assert(queue.Peek(sample) && sample.sequence == 0U);
    for (uint32_t i = 0U; i < 8U; ++i)
    {
        assert(queue.Pop(sample));
        assert(sample.sequence == i);
    }
    assert(!queue.Pop(sample));
    assert(queue.IsEmpty());

    for (uint32_t i = 0U; i < 1000U; ++i)
    {
        assert(queue.Push({i}));
        assert(queue.Pop(sample));
        assert(sample.sequence == i);
    }

    constexpr uint32_t sampleCount = 200000U;
    std::thread producer([&queue]()
    {
        for (uint32_t i = 0U; i < sampleCount; ++i)
        {
            while (!queue.Push({i}))
            {
                std::this_thread::yield();
            }
        }
    });
    for (uint32_t i = 0U; i < sampleCount; ++i)
    {
        while (!queue.Pop(sample))
        {
            std::this_thread::yield();
        }
        assert(sample.sequence == i);
    }
    producer.join();
    assert(queue.IsEmpty());

    std::puts("BMI088 SPSC queue tests passed");
    return 0;
}
