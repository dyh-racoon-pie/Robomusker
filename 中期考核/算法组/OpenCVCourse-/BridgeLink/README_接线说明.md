# 最新版视觉 ↔ C++桥接

## 先看结论：这次舵机不动的直接原因

检查时发现 Visual Studio 的调试进程仍在运行：

```text
C:\Users\86138\Desktop\OpenCVCourse-\x64\Debug\OpenCVCourse-.exe
```

它在原来的交互逻辑里调用`sendmeaage_set_port("COM3")`，已经独占COM口。此时再启动桥接，`CreateFileW("\\\\.\\COM3")`返回错误5（拒绝访问）；用pyserial单独打开也返回PermissionError。桥接根本没能写串口，更不可能驱动舵机。该调试进程结束后，COM3立刻可打开，下面的实板测试全部通过。

所以不要同时运行“VS里的OpenCVCourse调试实例”和桥接。用桥接时停止VS调试或关闭旧预览。若实物舵机在端口空闲、下面这些固件/PWM证据都成立时仍完全不转，检查舵机独立供电、公共地、信号线是否接在PB8，以及舵机是否损坏；那已不是桥接程序能通过串口解决的部分。

## 入口

双击：

```text
run_latest_with_cpp_bridge.bat
```

它先检查是否已有`OpenCVCourse-.exe`在运行；若有，会提示先停止VS调试，不会误报串口写入。没有冲突时启动新版C++桥接。

- `YawBridge.exe`：**新版C++/Win32桥接**，由更新后的`YawBridge.cpp`重新编译。
- `YawBridge.cpp`、`YawBridgeCore.h`：新版C++桥接源码，根目录这一份是当前工作版本。
- `original_cpp\`：最初从YawLink复制来的未改源码和原始二进制备份`YawBridge-original.exe`，只作对照和回退。
- `backup_before_integration_20261218\`：改最新版视觉之前的`main.cpp`、工程和头文件备份。
- `integration_test_logs\`：新版视觉原始协议流、新版桥接真实运行日志和SWD硬件状态证据。
- 没有Python运行时依赖，也没有使用最早的Python原型。

## 新版C++桥接改了什么

保留原来的核心设计：win32原生串口、`YawBridgeCore.h`的增量累加器、0..180°限幅、最多20Hz发`G yaw pitch`、正常退出补发`G 90 90`。改动仅围绕自动连接最新版视觉和错误诊断：

1. 默认角度源改为自己的上一级目录下的`x64\Release\OpenCVCourse-.exe`；如果这个文件不存在，才回退到原同目录`YawSimulator.exe`，所以原YawLink模拟器用途仍兼容。
2. 启动子程序前C++桥接自己设置环境变量`YAW_AIM_STREAM=1`，不必靠bat手动设置。这个变量只让最新版视觉输出`AIM_DELTA`并禁止它打开COM3，保证串口只有桥接一个主人。
3. 启动日志打印实际角度源exe；错误信息明确提示COM口可能被VS调试实例占用。
4. 增加`run_latest_with_cpp_bridge.bat`的前置进程检查。原Python启动脚本和复制来的Python原型已删除，不再混淆入口。

`G yaw pitch`仍是原桥接的yaw控制；第二项固定90，板内固件也忽略它。这不是红外追踪，也不是之前的pitch直发版本。

## 最新版视觉怎么配合

只改了`C:\Users\86138\Desktop\OpenCVCourse-\OpenCVCourse-\main.cpp`：

- 增加`bridge_stream_mode()`，仅`YAW_AIM_STREAM`非空时由`main()`进入；不设置时保持原交互和原直接发送路径。
- 读取最新版原本写死的`C:\Users\86138\Desktop\32cece7519e6d0f9b94b3e71260258b5_raw.mp4`，用同一套`get_status → rcd → mode1 → compute_aim_angles`求每帧绝对yaw/pitch。
- 输出每帧标准差，30fps节拍：
  ```text
  AIM_DELTA,<seq>,<dyaw_rad>,<dpitch_rad>,<t_ms>
  ```
  相邻有效帧的绝对角相减；无效或丢靶帧发0增量保持上次有效角。首帧前累计角为0对应桥接初始90°。
- 桥接模式不打开相机以外的设备、不调`sendmeaage`、不占COM3。`dpitch_rad`按协议也输出，但原C++桥接原设计只用dyaw驱动单轴，pitch仍忽略。
- Release和Debug都由VS/MSBuild x64重新编译成功，产物在外层`C:\Users\86138\Desktop\OpenCVCourse-\x64\Release\OpenCVCourse-.exe`和`x64\Debug\OpenCVCourse-.exe`。原YawLink里的最终源码也同步为改进后的C++桥接，其原始二进制备份在`original_cpp`。

## 实测证据

### 1. 新版视觉输出

模型：原始视频1280×720、30fps、720帧。直接以桥接模式运行视觉并抓stdout：

- 720行`AIM_DELTA`，序号0..719连续，数值全有限。
- 首末时间戳约89..23991ms，平均33.24ms/行。
- 累计yaw约-26.563°～+26.563°，pitch约-26.564°～+26.565°。
- 新版程序原有算法有效帧430/720；其余发0增量。没有替它改检测算法或伪造目标。

### 2. 新版C++桥接真跑COM3

不设置任何环境变量、不传`--sim`，直接运行新版`YawBridge.exe --port COM3`，它自动找到并启动外层Release视觉：

```text
桥接已启动（C++ / Win32）：COM3
角度源=C:\Users\86138\Desktop\OpenCVCourse-\x64\Release\OpenCVCourse-.exe
收到角度帧 720，发送串口命令 359，缺帧 0
```

- 进程退出码0，约24秒。
- 记录到的整数目标变化范围`G 63 90`到`G 114 90`（桥接内部估算最高到+23.8°，对应113.8°，四舍五入114；日志只打印变化或心跳，总发送次数以桥接统计359为准）。
- 无警告、缺帧、写串口失败。

### 3. 不只信PC的“写成功”：直接读STM32内部状态

用ST-LINK SWD只读观察固件`EC_ServoBench_sendmeaage.elf`的RAM变量和TIM4比较寄存器，详见`integration_test_logs\hardware_state_evidence.txt`。关键数据：

| 时刻 | 固件pos/target | vel/maxVel | TIM4 CCR3（PB8） |
|---|---|---|---:|
| 桥接运行前静止 | 106°/106°（此前VS实例留下的M锁存） | 0 / 200°/s | 1500µs |
| 桥接运行中 | 76.824°→目标90° | +189.4°/s / 300°/s | 更新中 |
| 新版桥接运行中 | 115°/115° | 0 / 300°/s | 1796µs（约115°对应脉宽） |
| 桥接正常结束后 | 90°/90° | 0 / 300°/s | 1500µs |

定时器配置：PSC=71 →计数1MHz，ARR=19999 →周期20ms即50Hz；CCR3=1500对应90°，改成1796对应约115.9°。这证明桥接写的G被固件解析，位置规划器运行，TIM4_CH3的PWM比较值真的随目标改变，正常退出回中。**软件和单片机输出链已实测；机械是否实际转动需目视，若不动优先查供电/接线/舵机本体。**
