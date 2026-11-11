# iBUS 通信库与 UART7 使用说明

## 当前接入范围

新增 FlySky iBUS 遥控通道接收，默认由现有 `UartTask()` 启动。
只解析和发布原始通道数据，没有通道到速度、开关到动作的映射。
底盘、舵轮、电机及其他机构控制代码未在本次接入中修改。
FreeRTOS 中原有的 `MAVLinkTask` 名称保留，它现在执行编译时选中的通信分支。

## 协议及接线

- 接收机 **iBUS 遥控通道输出** → DM02 的 **PE7 / UART7_RX**。
- 接收机 GND → DM02 GND；信号为 **3.3V UART 电平**。
- PE8 / UART7_TX 不需要连接；接收机供电按接收机本身规格接入。
- UART7 保持现有 **115200、8 数据位、无校验、1 停止位（8N1）**。
- 不使用 UART5 上标注为 SBUS 的接口，不需要更改 CubeMX 引脚或 `.ioc`。

32 字节布局如下（偏移从 0 开始）：

| 偏移 | 内容 |
| --- | --- |
| 0～1 | 固定 `20 40` |
| 2～29 | CH1～CH14，每通道一个小端 `uint16_t` |
| 30～31 | 小端校验值：`0xFFFF - sum(bytes[0..29])` |

一般约 7ms 一帧，解析器不依赖该周期，也不依赖一次串口回调包含完整帧。
常见通道值是 1000～2000，中位 1500；未使用通道可能为 1500。
库保留完整 16 位原始值，不裁剪、不归一化，不解析 CH15～CH18 扩展位。
本库不实现 iBUS 传感器遥测请求/响应，不能将传感器遥测端口当作遥控通道输出使用。

## 编译切换

在仓库根目录运行，默认配置为 `IBUS`：

```powershell
cmake --preset Debug -DROBOT_COMM_PROTOCOL=IBUS
cmake --build --preset Debug
```

恢复 MAVLink：

```powershell
cmake --preset Debug -DROBOT_COMM_PROTOCOL=MAVLINK
cmake --build --preset Debug
```

两种模式共用 UART7，启动时仅运行一个分支，不提供运行时自动识别或切换。
CMake 会记住该构建目录上次选择的值；再次只执行 `cmake --preset Debug` 不会重置为 iBUS。
其他取值在 CMake 配置阶段报错。MAVLink 模式继续使用原有消息分发，并创建其接收信号量。

## 在业务任务读取数据

```cpp
#include "2_Device/Remote/IBus/ibus_uart.h"

void ReadRemoteExample()
{
    const ibus::Snapshot rc = IBus_GetSnapshot();
    if (!rc.has_frame || !rc.online)
    {
        return; // 由调用方决定失联处理。
    }
    const uint16_t ch1 = rc.channels[0];  // CH1，数组下标从 0 开始。
    const uint16_t ch14 = rc.channels[13];
    // 根据自己的业务需求使用原始值。
    (void)ch1;
    (void)ch14;
}
```

`Snapshot` 还包含 `last_frame_ms`、`frame_count` 和 `checksum_errors`。
默认距离最后有效帧 **达到 100ms 时离线**；坏帧不刷新时间、不覆盖通道。
离线后保留最后有效数据，首次有效帧前所有通道为零且 `has_frame=false`。
读取使用保存并恢复 PRIMASK 的短临界区，获得同一帧的一致快照。

`UartTask()` 已调用一次 `IBus_Uart_Init()`，业务任务不应重复初始化 UART7。
如需修改超时，调整该调用为例如 `IBus_Uart_Init(200)`，单位 ms。
接口返回 `HAL_OK` 表示接收已启动，重复初始化返回 `HAL_BUSY`；启动失败由任务每 10 个 RTOS tick 调用的
`IBus_Uart_Poll()` 重试。当前工程 RTOS tick 为 1ms。

iBUS 通道帧没有统一的遥控器失联标志。`online` 仅表示串口持续收到校验正确的帧，
不能判断接收机是否在遥控器失联后持续发送保持值或 failsafe 值；需结合接收机设置验证。

## 独立复用解析库

仅复制 `User_File/5_Protocol/IBus/ibus.h` 和 `ibus.cpp` 即可，支持 C++11，
不依赖 HAL、RTOS、堆内存或本仓库控制代码：

```cpp
#include "ibus.h"
ibus::Parser receiver(100);

// 从自己的串口实现取得字节块，now_ms 为单调递增的 uint32_t 毫秒计数。
// receiver.Feed(data, length, now_ms);
// const ibus::Snapshot rc = receiver.GetSnapshot(now_ms);
```

`Feed()` 返回本次输入中解析成功的帧数；`Reset()` 清除全部状态及统计但保留超时设置；
`DiscardPartialFrame()` 仅丢弃残留字节，用于串口错误恢复，保留历史有效帧及统计。
同一个实例需由调用方串行访问；STM32 接入层已处理任务读取与接收中断的并发。
超时计算支持 `uint32_t` 毫秒回绕，需在一次计数周期内读取状态。

## DMA 接收与错误恢复

复用 `drv_uart` 的 512 字节双缓冲和 `.ram_d2` 内存。
UART7 半传输事件直接忽略；IDLE/传输完成时交换缓冲，iBUS 回调先启动另一块 DMA 再解析当前数据。
UART 错误通过驱动的可选 UART7 错误钩子通知接入层：丢弃半帧、异步终止旧接收并重启；失败则周期重试。
异步终止尚未完成时等待 HAL 恢复接收状态，不在中断或临界区内阻塞等待 DMA。
没有新增全局 HAL 回调。其他 UART 保持原有回调处理流程。
当前工程只启用了 I-Cache；将来若启用 D-Cache，需另外保证 DMA 缓冲的缓存一致性。

## 验证

主机测试独立于固件构建，不会被用户层源码 glob 编译进 MCU：

```powershell
cmake -S Tests/Communication -B build/host-communication -G Ninja -DCMAKE_CXX_COMPILER=g++
cmake --build build/host-communication
ctest --test-dir build/host-communication --output-on-failure
```

覆盖已知校验向量、14 通道小端、完整 16 位值、所有拆包位置、逐字节输入、多帧、噪声、坏帧、丢字节恢复、
载荷内帧头、启动与超时边界、计时回绕，以及使用模拟 HAL 驱动实际 `drv_uart` 和接入层的半传输过滤、
双缓冲切换、DMA 完成、启动失败重试、错误恢复及临界区状态恢复。

实机验收步骤（尚未连接硬件执行）：

1. 烧录 iBUS 配置，连接接收机，观察 `frame_count` 持续增加且 `online=true`。
2. 移动各摇杆/开关，检查对应 `channels[]` 数值；确认通道顺序、方向和实际端点。
3. 拔掉数据线，达到 100ms 后应 `online=false`，最后通道值和时间戳不变。
4. 重新插线，应自动恢复计数；关遥控器测试接收机究竟停帧还是发送 failsafe 值。
5. 换为 MAVLink 配置，确认原有消息输入仍正常；两种信号源不得同时连接同一 RX。

本地已完成 iBUS / MAVLink 两种 Debug 固件构建和主机通信测试；构建成功不代表已完成接收机实测。
