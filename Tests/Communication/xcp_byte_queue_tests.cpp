#include "4_Task/ExternalMode/xcp_byte_queue.h"

#include <assert.h>
#include <stdint.h>

int main()
{
    XcpByteQueue<8> queue;
    const uint8_t first[] = {1, 2, 3, 4, 5, 6};
    assert(queue.Push(first, sizeof(first)));
    const uint8_t too_many[] = {7, 8, 9};
    assert(!queue.Push(too_many, sizeof(too_many)));

    uint8_t received[8]{};
    assert(queue.Pop(received, 3) == 3U);
    assert(received[0] == 1U && received[2] == 3U);
    assert(queue.Push(too_many, sizeof(too_many)));
    assert(queue.Pop(received, sizeof(received)) == 6U);
    const uint8_t expected[] = {4, 5, 6, 7, 8, 9};
    for (size_t i = 0; i < sizeof(expected); ++i) assert(received[i] == expected[i]);

    queue.Clear();
    assert(queue.Pop(received, sizeof(received)) == 0U);
    assert(queue.Push(nullptr, 0U));

    XcpByteQueue<8> frame_queue;
    const uint8_t partial_frame[] = {0x04, 0x00, 0x01};
    assert(frame_queue.Push(partial_frame, sizeof(partial_frame)));
    assert(frame_queue.PopExact(received, 4U) == 0U);
    const uint8_t final_byte[] = {0x00};
    assert(frame_queue.Push(final_byte, sizeof(final_byte)));
    assert(frame_queue.PopExact(received, 4U) == 4U);
    assert(received[0] == 0x04U && received[1] == 0x00U &&
           received[2] == 0x01U && received[3] == 0x00U);
    assert(frame_queue.PopExact(received, 1U) == 0U);
    return 0;
}
