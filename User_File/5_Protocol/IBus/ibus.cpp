#include "ibus.h"

#include <string.h>

namespace ibus
{
Parser::Parser(uint32_t timeout_ms) : timeout_ms_(timeout_ms) {}

void Parser::Reset()
{
    DiscardPartialFrame();
    snapshot_ = Snapshot{};
}

void Parser::DiscardPartialFrame()
{
    buffered_ = 0;
}

size_t Parser::Feed(const uint8_t *data, size_t length, uint32_t now_ms)
{
    if (data == nullptr)
    {
        return 0;
    }

    size_t accepted = 0;
    for (size_t i = 0; i < length; ++i)
    {
        // Keep a sliding window: a failed candidate must not hide a later header.
        buffer_[buffered_++] = data[i];
        if (buffered_ < kFrameSize)
        {
            continue;
        }

        if (buffer_[0] == 0x20 && buffer_[1] == 0x40)
        {
            uint16_t checksum = 0xFFFF;
            for (size_t j = 0; j < kFrameSize - 2; ++j)
            {
                checksum = static_cast<uint16_t>(checksum - buffer_[j]);
            }
            const uint16_t received = static_cast<uint16_t>(
                buffer_[30] | (static_cast<uint16_t>(buffer_[31]) << 8));
            if (checksum == received)
            {
                for (size_t ch = 0; ch < kChannelCount; ++ch)
                {
                    snapshot_.channels[ch] = static_cast<uint16_t>(
                        buffer_[2 + ch * 2] |
                        (static_cast<uint16_t>(buffer_[3 + ch * 2]) << 8));
                }
                snapshot_.has_frame = true;
                snapshot_.last_frame_ms = now_ms;
                ++snapshot_.frame_count;
                ++accepted;
                buffered_ = 0;
                continue;
            }
            ++snapshot_.checksum_errors;
        }
        memmove(buffer_, buffer_ + 1, kFrameSize - 1);
        buffered_ = kFrameSize - 1;
    }
    return accepted;
}

Snapshot Parser::GetSnapshot(uint32_t now_ms) const
{
    Snapshot result = snapshot_;
    result.online = result.has_frame &&
                    static_cast<uint32_t>(now_ms - result.last_frame_ms) < timeout_ms_;
    return result;
}
} // namespace ibus
