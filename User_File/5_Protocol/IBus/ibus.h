#ifndef SSR_IBUS_H
#define SSR_IBUS_H

#include <stddef.h>
#include <stdint.h>

namespace ibus
{
constexpr size_t kChannelCount = 14;
constexpr size_t kFrameSize = 32;
constexpr uint32_t kDefaultTimeoutMs = 100;

struct Snapshot
{
    // Index 0 is CH1. Raw receiver values, without clipping or normalization.
    uint16_t channels[kChannelCount]{};
    bool has_frame = false;
    bool online = false;
    uint32_t last_frame_ms = 0;
    uint32_t frame_count = 0;
    uint32_t checksum_errors = 0;
};

// No HAL/RTOS dependency. Callers must serialize access to the same instance.
class Parser
{
public:
    explicit Parser(uint32_t timeout_ms = kDefaultTimeoutMs);
    void Reset();
    // Discard bytes preceding a transport error, retaining the last valid data.
    void DiscardPartialFrame();
    size_t Feed(const uint8_t *data, size_t length, uint32_t now_ms);
    Snapshot GetSnapshot(uint32_t now_ms) const;

private:
    uint32_t timeout_ms_;
    uint8_t buffer_[kFrameSize]{};
    size_t buffered_ = 0;
    Snapshot snapshot_{};
};
} // namespace ibus

#endif
