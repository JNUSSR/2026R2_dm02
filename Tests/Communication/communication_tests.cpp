#include "5_Protocol/IBus/ibus.h"
#include "2_Device/Remote/IBus/ibus_uart.h"
#include "1_Middleware/Driver/UART/drv_uart.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

int test_ports[10];
UART_HandleTypeDef huart7{UART7, HAL_UART_STATE_READY};
TestTimestamp SYS_Timestamp;
bool init_finished = true;
static uint32_t now_ms = 0, primask = 0;
static unsigned starts = 0, aborts = 0;
static bool fail_start = false, fail_abort = false;
static bool async_abort = false;
static uint8_t *dma_buffer = nullptr;
static HAL_UART_RxEventTypeTypeDef event_type = HAL_UART_RXEVENT_IDLE;

uint32_t HAL_GetTick() { return now_ms; }
uint32_t __get_PRIMASK() { return primask; }
void __disable_irq() { primask = 1; }
void __set_PRIMASK(uint32_t value) { primask = value; }
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *) { return event_type; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    ++starts;
    CHECK(size == UART_BUFFER_SIZE);
    if (fail_start) return HAL_ERROR;
    if (uart->RxState != HAL_UART_STATE_READY) return HAL_BUSY;
    dma_buffer = data;
    uart->RxState = HAL_UART_STATE_BUSY_RX;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *uart)
{
    ++aborts;
    if (fail_abort) return HAL_ERROR;
    if (!async_abort) uart->RxState = HAL_UART_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t) { return HAL_OK; }

using Frame = std::array<uint8_t, ibus::kFrameSize>;
static Frame MakeFrame(uint16_t base)
{
    Frame frame{};
    frame[0] = 0x20;
    frame[1] = 0x40;
    for (size_t ch = 0; ch < ibus::kChannelCount; ++ch)
    {
        uint16_t value = static_cast<uint16_t>(base + ch);
        frame[2 + ch * 2] = static_cast<uint8_t>(value);
        frame[3 + ch * 2] = static_cast<uint8_t>(value >> 8);
    }
    uint16_t checksum = 0xFFFF;
    for (size_t i = 0; i < 30; ++i) checksum -= frame[i];
    frame[30] = static_cast<uint8_t>(checksum);
    frame[31] = static_cast<uint8_t>(checksum >> 8);
    return frame;
}

static void TestParser()
{
    ibus::Parser parser;
    CHECK(!parser.GetSnapshot(0).has_frame);
    CHECK(!parser.GetSnapshot(0).online);
    CHECK(parser.Feed(nullptr, 12, 0) == 0);
    // Independent known vector: fourteen channels at 1500, checksum F351.
    Frame known{};
    known[0] = 0x20; known[1] = 0x40;
    for (size_t i = 2; i < 30; i += 2) { known[i] = 0xDC; known[i + 1] = 0x05; }
    known[30] = 0x51; known[31] = 0xF3; // FFFF - 60 - 14 * (DC + 05)
    CHECK(parser.Feed(known.data(), known.size(), 10) == 1);
    for (auto value : parser.GetSnapshot(10).channels) CHECK(value == 1500);
    Frame wrong_header = known;
    wrong_header[1] = 0x41;
    CHECK(parser.Feed(wrong_header.data(), wrong_header.size(), 11) == 0);
    CHECK(parser.GetSnapshot(11).frame_count == 1);

    Frame frame = MakeFrame(0x4020); // Header bytes inside channel payload.
    for (size_t split = 0; split <= frame.size(); ++split)
    {
        parser.Reset();
        parser.Feed(frame.data(), split, 20);
        parser.Feed(frame.data() + split, frame.size() - split, 20);
        auto s = parser.GetSnapshot(20);
        CHECK(s.frame_count == 1 && s.has_frame && s.online);
        for (size_t ch = 0; ch < ibus::kChannelCount; ++ch) CHECK(s.channels[ch] == 0x4020 + ch);
    }
    parser.Reset();
    for (uint8_t byte : frame) parser.Feed(&byte, 1, 20);
    CHECK(parser.GetSnapshot(20).frame_count == 1);

    std::vector<uint8_t> stream{0x55, 0x20, 0x20, 0x40, 0x77};
    Frame bad = MakeFrame(1100);
    bad[30] ^= 1;
    stream.insert(stream.end(), bad.begin(), bad.end());
    Frame dropped = MakeFrame(1200);
    stream.insert(stream.end(), dropped.begin(), dropped.begin() + 11);
    stream.insert(stream.end(), dropped.begin() + 12, dropped.end());
    stream.insert(stream.end(), frame.begin(), frame.end());
    Frame last = MakeFrame(65520); // Full uint16 values, no range clipping.
    stream.insert(stream.end(), last.begin(), last.end());
    parser.Reset();
    CHECK(parser.Feed(stream.data(), stream.size(), 50) == 2);
    auto s = parser.GetSnapshot(50);
    CHECK(s.frame_count == 2 && s.channels[13] == 65533 && s.checksum_errors > 0);
    CHECK(parser.GetSnapshot(149).online);
    CHECK(!parser.GetSnapshot(150).online);
    parser.Feed(bad.data(), bad.size(), 149);
    s = parser.GetSnapshot(150);
    CHECK(!s.online && s.last_frame_ms == 50 && s.channels[0] == 65520);
    parser.Feed(frame.data(), frame.size(), 151);
    CHECK(parser.GetSnapshot(151).online);
    parser.Reset();
    parser.Feed(frame.data(), 15, 152);
    parser.DiscardPartialFrame();
    parser.Feed(frame.data() + 15, 17, 153);
    CHECK(!parser.GetSnapshot(153).has_frame);
    parser.Feed(frame.data(), frame.size(), 154);
    CHECK(parser.GetSnapshot(154).frame_count == 1);
    parser.Reset();
    CHECK(!parser.GetSnapshot(154).has_frame && parser.GetSnapshot(154).checksum_errors == 0);
    ibus::Parser short_timeout(20);
    short_timeout.Feed(frame.data(), frame.size(), UINT32_MAX - 9);
    CHECK(short_timeout.GetSnapshot(9).online);
    CHECK(!short_timeout.GetSnapshot(10).online);
}

static void Deliver(const uint8_t *data, size_t size, HAL_UART_RxEventTypeTypeDef type = HAL_UART_RXEVENT_IDLE)
{
    CHECK(size <= UART_BUFFER_SIZE && dma_buffer != nullptr);
    std::memcpy(dma_buffer, data, size);
    event_type = type;
    if (type != HAL_UART_RXEVENT_HT) huart7.RxState = HAL_UART_STATE_READY;
    HAL_UARTEx_RxEventCallback(&huart7, static_cast<uint16_t>(size));
}

static void TestUart()
{
    fail_start = true;
    CHECK(IBus_Uart_Init() == HAL_ERROR);
    CHECK(!IBus_GetSnapshot().has_frame);
    fail_start = false;
    IBus_Uart_Poll();
    CHECK(huart7.RxState == HAL_UART_STATE_BUSY_RX);
    CHECK(IBus_Uart_Init() == HAL_BUSY);
    const Frame frame = MakeFrame(1000);
    uint8_t half[UART_BUFFER_SIZE / 2]{};
    const unsigned before = starts;
    uint8_t *active = dma_buffer;
    Deliver(half, sizeof(half), HAL_UART_RXEVENT_HT);
    CHECK(starts == before && dma_buffer == active && !IBus_GetSnapshot().has_frame);
    now_ms = 7;
    Deliver(frame.data(), 10);
    CHECK(dma_buffer != active && huart7.RxState == HAL_UART_STATE_BUSY_RX);
    Deliver(frame.data() + 10, 22);
    CHECK(IBus_GetSnapshot().frame_count == 1 && IBus_GetSnapshot().channels[13] == 1013);
    // Full DMA buffer: sixteen concatenated frames; no idle gap required.
    uint8_t full[UART_BUFFER_SIZE];
    for (size_t i = 0; i < sizeof(full); i += frame.size()) std::memcpy(full + i, frame.data(), frame.size());
    Deliver(full, sizeof(full), HAL_UART_RXEVENT_TC);
    CHECK(IBus_GetSnapshot().frame_count == 17);
    Deliver(frame.data(), 10);
    fail_abort = true;
    HAL_UART_ErrorCallback(&huart7);
    CHECK(aborts == 1);
    fail_abort = false;
    IBus_Uart_Poll();
    CHECK(aborts == 2 && huart7.RxState == HAL_UART_STATE_BUSY_RX);
    Deliver(frame.data() + 10, 22);
    CHECK(IBus_GetSnapshot().frame_count == 17); // No completion across an error.
    fail_start = true;
    Deliver(frame.data(), frame.size());
    CHECK(IBus_GetSnapshot().frame_count == 18 && huart7.RxState == HAL_UART_STATE_READY);
    fail_start = false;
    IBus_Uart_Poll();
    now_ms = 107;
    CHECK(!IBus_GetSnapshot().online);
    now_ms = 108;
    Deliver(frame.data(), frame.size());
    CHECK(IBus_GetSnapshot().online && IBus_GetSnapshot().frame_count == 19);
    async_abort = true;
    HAL_UART_ErrorCallback(&huart7);
    const unsigned pending_aborts = aborts;
    const unsigned pending_starts = starts;
    IBus_Uart_Poll();
    CHECK(aborts == pending_aborts && starts == pending_starts);
    // Model HAL's asynchronous abort completion (no added global callback).
    huart7.RxState = HAL_UART_STATE_READY;
    IBus_Uart_Poll();
    CHECK(starts == pending_starts + 1 && huart7.RxState == HAL_UART_STATE_BUSY_RX);
    async_abort = false;
    primask = 1;
    IBus_GetSnapshot();
    IBus_Uart_Poll();
    CHECK(primask == 1);
    primask = 0;
}

int main()
{
    TestParser();
    TestUart();
    std::puts("Parser and UART integration tests passed.");
}
