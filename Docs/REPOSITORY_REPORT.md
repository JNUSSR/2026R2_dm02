# 仓库结构与代码质量评估

评估日期：2026-09-23  
目标：介绍仓库组成、说明 `User_File` 中各库/模块的职责，并评估当前工程状态。  
范围：静态阅读主要构建配置、用户层源码、CubeMX 配置及一次 Debug 固件构建。未连接实物进行运行验证。

## 结论摘要

这是一个面向 STM32H723 的机器人控制固件，采用 CubeMX 外设初始化、FreeRTOS/CMSIS-RTOS v2 调度，以及 C++ 用户层。用户层按“算法与通用驱动 -> 设备 -> 机构模块 -> RTOS 任务 -> MAVLink 协议”分层，结构容易定位；CMake 自动收集 `User_File` 源码，便于增加模块。当前 Debug 配置与链接成功，生成 `dm02_test.elf`。

整体状态可评为“可构建、功能集成中、质量中等，具备上板前的若干重点核查项”。固件不是单纯的模板：底盘、攀爬、夹爪、机械臂、MAVLink 等路径已有实现。但代码没有测试目标或自动化单元测试，无法从构建成功推断控制逻辑正确或硬件行为安全。当前构建的链接内存报告为 Flash 162,560 / 1 MiB（15.50%）、DTCM 86,056 / 128 KiB（65.66%）、D2 RAM 16,816 / 32 KiB（51.32%）。

## 仓库结构

| 路径 | 职责 |
|---|---|
| `Core/Inc`, `Core/Src` | CubeMX 生成的 MCU 启动、时钟/外设初始化、HAL MSP、异常中断、系统调用和 FreeRTOS 启动配置。 |
| `Drivers/CMSIS` | ARM CMSIS 核心头文件、STM32H7 设备寄存器定义及系统头文件。 |
| `Drivers/STM32H7xx_HAL_Driver` | ST HAL/LL 外设驱动，包括 GPIO、DMA/MDMA、ADC、FDCAN、SPI/OSPI、UART、TIM、USB 等。 |
| `Middlewares/Third_Party/FreeRTOS` | FreeRTOS 内核、CMSIS-RTOS v2 适配层、GCC 移植层和 heap_4。 |
| `Middlewares/ST/STM32_USB_Device_Library`, `USB_DEVICE` | ST USB Device CDC 类库及本项目 USB CDC 描述符、接口和板级适配。 |
| `Middlewares/ST/ARM/DSP` | CMSIS-DSP 头文件和 Cortex-M7 单精度硬浮点静态库。 |
| `User_File` | SSR 团队的算法、驱动、设备、机构控制、任务和通信协议。目录细目见后文。 |
| `cmake` | GCC Arm 工具链定义、CubeMX 子工程构建脚本，以及 `CMakePresets.json` 使用的工程配置。 |
| `STM32H723XG_FLASH.ld`, `startup_stm32h723xx.s` | STM32H723 启动入口、内存区布局、链接段和中断向量。链接脚本将 DMA `.ram_d2` 段映射至 D2 RAM。 |
| `dm02_test.ioc` | STM32CubeMX 工程配置源文件。 |
| `README.md` | 工程用途、构建方法和 DM02 迁移注意事项。 |

构建入口是 `CMakeLists.txt`，预设为 `Debug` 和 `Release`。用户 `.c/.cpp` 通过递归 glob 纳入编译，用户头文件所在目录自动加入 include path。`Core/Src/main.c` 与 `freertos.c` 被按 C++ 编译。CubeMX 文件与业务逻辑保持在独立目录，但重新生成 CubeMX 工程时仍需检查脚本和用户改动是否协调。

## `User_File` 库与模块

该目录当前包含 121 个文件。下列职责依据目录、头文件接口和实现内容归纳；目录存在不代表该功能已接入当前任务或经过硬件验证。

### `1_Middleware`：通用算法、驱动与系统服务

| 子库 | 作用与当前实现 |
|---|---|
| `Algorithm/Basic` | 通用数学工具，如限幅、角度/单位换算、校验和、大小端处理等，供电机和控制模块复用。 |
| `Algorithm/Complex` | 复数类型与运算。 |
| `Algorithm/Matrix` | 矩阵基础运算，为状态估计/变换等算法提供通用操作。 |
| `Algorithm/Quaternion` | 四元数表示及姿态相关运算。 |
| `Algorithm/PID` | PID 控制器，提供目标/反馈设置和周期计算接口。 |
| `Algorithm/Slope` | 斜坡/梯形速度规划，用于平滑底盘等目标量。 |
| `Algorithm/FSM` | 通用有限状态机框架。 |
| `Algorithm/Queue` | 通用队列/环形缓冲区算法。它与 FreeRTOS Queue 是不同层次的实现。 |
| `Algorithm/Filter/Kalman` | 线性 Kalman 滤波。 |
| `Algorithm/Filter/EKF` | 扩展 Kalman 滤波。 |
| `Algorithm/Filter/Frequency` | 频率类滤波/信号处理工具。 |
| `Algorithm/ADRC/LESO` | 线性扩张状态观测器实现。 |
| `Algorithm/ADRC/ADRC.h` | ADRC 相关声明/接口；目前目录列表中没有与之对应的 ADRC.cpp，需确认其实现是否内联或尚未完成。 |
| `Driver/ADC` | ADC 启动、采样缓冲与回调管理封装。 |
| `Driver/CAN` | STM32 FDCAN 初始化、标准帧过滤、收发缓冲和 FIFO0 回调分发；兼容三路 FDCAN。 |
| `Driver/SPI` | SPI 设备的阻塞/DMA 收发封装及回调管理。 |
| `Driver/OSPI` | OctoSPI 命令、DMA 收发与自动轮询回调封装。 |
| `Driver/UART` | UART DMA/Receive-to-idle 收发、双缓冲及回调管理。 |
| `Driver/UART_printf` | 将 `printf` 输出重定向到 UART；实现使用 `HAL_MAX_DELAY` 同步发送。 |
| `Driver/USB` | USB CDC 收发接口封装。 |
| `Driver/WDG` | 独立看门狗初始化/喂狗接口。 |
| `System/Timestamp` | 基于定时器维护系统时间戳与时间换算。 |

### `2_Device`：板级器件与外设协议

| 子库 | 作用与当前实现 |
|---|---|
| `BSP/BMI088` | BMI088 IMU 的板级组合驱动。`Accel`、`Gyro` 分别提供加速度计、陀螺仪寄存器操作和采样处理。 |
| `BSP/Buzzer` | 蜂鸣器控制。 |
| `BSP/Key` | 按键输入/状态处理。 |
| `BSP/Power` | 板上电源开关/电源轨控制。初始化代码会用它打开 DC5 后再初始化 IMU。 |
| `BSP/W25Q64JV` | W25Q64JV SPI NOR Flash 驱动及寄存器/命令定义。 |
| `BSP/WS2812` | WS2812 灯带数据输出与颜色控制。 |
| `Motor/Motor_DJI` | DJI C610/C620/GM6020 电机的 CAN 反馈解析、在线检测、位置/速度 PID 和输出帧打包。代码中为了兼容旧板，若干型号把 `Target_Torque` 直接作为 CAN 刻度输出，物理扭矩换算暂未启用。 |
| `Motor/Motor_DJI/Motor_DJI_LESO` | DJI 电机的 LESO/扰动观测器扩展。 |
| `Motor/Motor_DM` | 达妙电机传统控制及一拖多协议的数据解析和指令封装。 |
| `Powermeter` | UART/CAN 功率计数据接收、解析和在线状态管理。 |
| `Plotter/Vofa` | VOFA 上位机串口数据帧输出。 |
| `Plotter/Serialplot` | SerialPlot 串口曲线数据输出。 |

### `3_Module`：机器人功能模块

| 模块 | 作用与当前实现 |
|---|---|
| `Chassis/crt_wheelchassis` | 轮式底盘抽象，包含全向、麦克纳姆、舵轮等底盘接口/控制实现。 |
| `Chassis/uart_wheelchassis` | 当前任务使用的麦克纳姆轮底盘适配层，将斜坡规划、速度目标和电机控制组合起来；名称中的 `uart` 与当前通过 FDCAN 参数初始化的实现存在历史命名遗留。 |
| `Climbing` | 攀爬控制器：管理电机、动作状态、自动流程和传感器/边沿状态。 |
| `Clamping` | 夹爪/夹持机构控制器，管理电机角度和电磁铁动作。 |
| `arm` | 机械臂电机适配、关节对象、五次多项式轨迹规划及动作序列播放。 |
| `Cylinder` | 气缸相关控制接口，当前为 C 实现。 |
| `Laser` | 激光测距串口帧解析/数据接口。 |

### `4_Task`：FreeRTOS 任务与回调编排

| 任务目录 | 作用与当前实现 |
|---|---|
| `tsk_config_and_callback` | 系统级初始化；配置 CAN/ADC/电源/定时器，并把 FDCAN、定时器等中断事件分发给设备或模块。 |
| `MAVLink` | 串口 MAVLink 任务，解析上位机控制命令并调用底盘、攀爬、夹爪、机械臂等接口。 |
| `ChassisTask` | 底盘周期控制任务，周期为 1 ms。 |
| `ClimbingTask` | 攀爬状态机周期任务，并按边沿检测状态启停前后激光 UART 接收。 |
| `ClampingTask` | 夹持机构周期控制，以及组合取放流程封装。 |
| `DrawKFSTask` | 机械臂/绘制 KFS 动作的周期控制和动作序列。 |
| `Laser_Task` | 激光测距任务/接收初始化。 |

### `5_Protocol`：MAVLink 自定义协议

`R2_V4.xml` 定义本赛季 MAVLink 方言、命令枚举和消息字段；`R2_V4/` 保存生成的 C 头文件，包含机械臂、攀爬、夹爪、底盘速度命令，以及版本信息和测试辅助消息。上层 UART 任务通过公共 MAVLink 头文件解析/发送消息。顶层还包含 MAVLink 核心类型、校验和、字节转换、SHA256、消息解析/打包辅助函数等生成/运行时支持代码。

## 当前状态与质量

### 已验证

- `cmake --preset Debug` 在当前环境成功配置，使用 GNU Arm Embedded GCC/G++ 14.3.1。
- `cmake --build --preset Debug` 成功完成 122 个构建步骤并链接 `dm02_test.elf`。
- 构建日志中出现编译告警，但没有阻断构建的错误。可确认的告警包括 `Basic_Math_Sum_8/16/32` 的有符号/无符号循环比较、机械臂序列播放器成员初始化顺序、WS2812 未使用变量，以及达妙电机 switch 未覆盖若干一拖四枚举值。
- 未找到 CTest 配置或独立自动化测试源码。`R2_V4/testsuite.h` 是 MAVLink 生成支持文件，不等于本仓库已经具有完整测试套件。
- 未进行板上运行、总线负载、控制时序、传感器标定或故障注入测试。

## 参考入口

- [README.md](README.md)
- [CMakeLists.txt](CMakeLists.txt)
- [cmake/stm32cubemx/CMakeLists.txt](cmake/stm32cubemx/CMakeLists.txt)
- [Core/Src/freertos.c](Core/Src/freertos.c)
- [User_File/4_Task/tsk_config_and_callback/tsk_config_and_callback.cpp](User_File/4_Task/tsk_config_and_callback/tsk_config_and_callback.cpp)
- [User_File/1_Middleware/Driver/CAN/drv_can.cpp](User_File/1_Middleware/Driver/CAN/drv_can.cpp)
- [User_File/4_Task/ClampingTask/ClampingTask.cpp](User_File/4_Task/ClampingTask/ClampingTask.cpp)
- [User_File/1_Middleware/Driver/OSPI/drv_ospi.cpp](User_File/1_Middleware/Driver/OSPI/drv_ospi.cpp)
- [User_File/5_Protocol/R2_V4.xml](User_File/5_Protocol/R2_V4.xml)
