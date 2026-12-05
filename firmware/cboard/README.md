# 智能救援 · C 板控制接口

适用于大疆 RoboMaster C 型板 STM32F407IGH6。C 板负责轮速、执行器、电源监测、物理启动和停车。MaixCAM2 负责队色和起点选择、目标识别、避障、交付判断与计分。两端通过 USART6 交换带采样时刻的数据。默认构建允许读数和通信，关闭动力。

第一次阅读可先跑[主机回归](../../docs/getting-started.md#2-运行-c-板主机回归)，再看[相机调用 C 板 API](docs/maix-api.md)的命令、单位、状态回读和逐拍交付示例。实物选镜像前先核对用途与线束。 [发布版本与制品](../../docs/getting-started.md#选择固件与相机包)

| 集成任务 | 查阅与调用 |
| --- | --- |
| TB6612 紧凑线束、MaixCAM2、SPT5425LV、换线和上电 | [接线方案与测试命令](docs/compact-wiring.md) |
| 原线束、引脚复用、TIM1/8 编码器、BMI088、IST8310、ADC、指示灯、蜂鸣器、SWD | [板卡手册与测点](docs/board.md) · [board.h](include/rescue/board.h) |
| 物理左／右轮、速度斜坡、前馈与 PI、堵转和反向检测 | [control.h](include/rescue/control.h) · [控制实现](src/control.c) |
| 比赛时钟、按键、命令续期、互锁、故障与状态 | [app.h](include/rescue/app.h) · [现场操作与验收](docs/commissioning.md) |
| 推杆回零、定位、释放、过载、行程超时、扭矩回读；两轮电流、5 V／6 V 监测 | [STS3215 与 ADS1015](docs/devices.md) · [devices.h](include/rescue/devices.h) |
| Maix 串口帧、握手、对时、轮速与推杆命令，以及 STATUS 状态、DIAG 诊断、AUX 惯导、DEVICE 舵机型号与反馈 | [逐字段协议与原始帧示例](docs/protocol.md) · [板端编解码](include/rescue/link.h) · [Python 客户端](host/rescue_link.py) |
| 给定线速度及角速度求左右轮速、编码器里程计与裁判搬车后的位姿重置 | [几何换算与里程计](host/odometry.py) |
| 板型、驱动切换、速度上限、电压与行程标定 | [默认配置](src/config.c) · [TB6612 架空配置](profiles/tb6612_raised.h) · [DRV8874 扩展诊断配置](profiles/drv8874_diagnostics.h) |

## 构建

以下命令在本目录执行。主机需要 C11 编译器、CMake 3.20 或以上和 Python 3.10 或以上。实物固件另需要 Arm GNU Toolchain 的 `arm-none-eabi-gcc`、`objcopy` 与 newlib。无厂商工程、联网下载或板卡连接依赖。

```sh
cmake -S . -B build-host -DCMAKE_BUILD_TYPE=Debug
cmake --build build-host
ctest --test-dir build-host --output-on-failure

cmake -S . -B build-arm -DCMAKE_TOOLCHAIN_FILE=cmake/arm-gcc.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-arm
arm-none-eabi-size build-arm/rescue.elf
```

输出 `rescue.elf`、`rescue.bin`、`rescue.hex` 和 `rescue.map`。Flash 起始地址为 `0x08000000`。构建不会连接下载器。要构建指定接线的独立镜像，可另开一个构建目录。

```sh
cmake -S . -B build-raised -DCMAKE_TOOLCHAIN_FILE=cmake/arm-gcc.cmake \
  -DCMAKE_BUILD_TYPE=Release -DRESCUE_PROFILE="$PWD/profiles/tb6612_raised.h"
cmake --build build-raised
```

`tb6612_raised.h` 允许带截止时间的闭环轮速命令，上限为 ±100 mm/s 和 10% PWM。默认参数中的轮周、PI 与前馈是台架起点。赛用配置应填写实测轮周、控制增益、供电和执行器数据。不同镜像保留各自的 ELF，以便把故障和原始记录追溯到实际配置。

紧凑线束编译时用 `profiles/tb6612_compact_raised.h` 或 `profiles/tb6612_compact_servo.h` 替换上述头文件，分别生成架空轮检或舵机点测镜像。前者短按 KEY 放行轮检，后者长按 KEY 松开进入 SETUP，轮驱锁定。[新线束的两个制品和使用方法](docs/compact-wiring.md#上电顺序)

## 历史台架与当前验证范围

2026-11-23 在这台车上逐轮手拨并架空点测，确认物理左轮接 B/E2/TIM8，右轮接 A/E1/TIM1。两轮各自前进时对应的 TB6612 输入均为 IN1/IN2=0/1。前向采样增量为左 +3326、右 +3273，后退为左 −2646、右 −2542；各主动窗口内，另一侧编码器计数范围均为 0。该台架记录使用了当时的诊断程序。

本目录的新实现从复位入口到通信协议独立编写。软件证据包含主机回归、C/Python 互操作与 Cortex-M4F 构建。新固件的上板复验、实体 USART6 双向通信、负载闭环与推杆验收按[现场顺序](docs/commissioning.md)记录。DRV8874、STS3215 和 ADS1015 属于选配，新接线要单独核对电平和极性。 [各模块的证据与待验证项](../../docs/status.md#可复验的结果)

## MaixCAM2 整车应用

[相机部署、底盘对准与正式联动](../../maixcam2/README.md) · [按实物生成比赛运动配置](docs/match-profile.md) · [C 板与架空固件制品](https://github.com/AUST-A310/EPIAC_rescue/actions/workflows/cboard.yml)
