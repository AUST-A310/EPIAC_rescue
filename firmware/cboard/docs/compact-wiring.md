# 紧凑线束方案 · TB6612、两轮编码器、MaixCAM2、SPT5425LV

本页是 `1727eaa` 一代紧凑线束的接线依据。迁移后的通断、信号电平、轮向和舵机行程按本页上电顺序逐项实测。原线束的台架读数与两种镜像的用途见 [C 板说明](../README.md#历史台架与当前验证范围)。

从车尾朝车头看，左轮接 TB6612 的 B 路、编码器 E2，右轮接 A 路、编码器 E1。换到这版线束后，PWM 排座只用四根编码器信号。换线和刷机时先断开驱动板的 VM 和舵机电源。

## 三根旧线移到哪里

迁移时只动这三根线的 C 板端。

| 驱动板端 | 原 C 板针脚 | 新 C 板针脚 |
| --- | --- | --- |
| BIN1 | PWM 排 C7 | 八针 IO **6 脚** PF1 |
| AIN1 | PWM 排 C3 | 八针 IO **8 脚** PF0 |
| AIN2 | PWM 排 C4 | 外壳 **UART2 四针 1 脚** PB7 |

旧版轮检用 `tb6612_raised.hex`，上述紧凑接线用 `tb6612_compact_raised.hex`。插座的 1 脚用大疆手册的连接器视图和板上标记确认，接头翻面后图上的左右也会翻转。[大疆 C 板手册，第 10–13 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20%E5%BC%80%E5%8F%91%E6%9D%BF%20C%20%E5%9E%8B%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8C.pdf#page=11)

## 电机驱动线束

| C 板 · 八针 IO | MCU | TB6612 |
| --- | --- | --- |
| 1 | PB12 | BIN2 |
| 2 | GND | 逻辑 GND |
| 3 | PB13 | STBY |
| 4 | 默认 3.3 V | 载板支持外供 3.3 V 时可接逻辑 VCC，接之前测电压并检查原供电 |
| 5 | PB15 / TIM12_CH2 | PWMB |
| 6 | PF1 | BIN1 |
| 7 | PB14 / TIM12_CH1 | PWMA |
| 8 | PF0 | AIN1 |

`AIN2` 接外壳 `UART2` 四针 1 脚 PB7。把这根线在两端都标成 **AIN2**，和八针接头的电机信号扎在一起，到四针接头前再分线。左电机两根动力线接 `BO1/BO2`，右电机接 `AO1/AO2`。按本车原极性，正转的 `IN1/IN2` 为 `0/1`，反转为 `1/0`。

裸 TB6612 的逻辑 VCC 用 3.3 V 时可直接收 C 板信号。若载板的 VCC 固定在 5 V，先确认 3.3 V 兼容输入或加匹配的电平转换，IO 4 脚留空。芯片 `VM` 工作上限 13.5 V，满电电压和制动尖峰都要测。电机的电流回路直接回配电地。给 VM 上电前确认 STBY 在 C 板断电、复位和下载期间均为低，必要时补硬件下拉。[东芝 TB6612FNG 数据手册](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG)

## 编码器和相机线束

| 线束 | C 板端 | 对侧 |
| --- | --- | --- |
| 右轮 E1 | PWM 排 C1 PE9、C2 PE11 | 右 GMR 正交 A、B |
| 左轮 E2 | PWM 排 C5 PC6、C6 PI6 | 左 GMR 正交 A、B |
| MaixCAM2 串口地 | 外壳 UART1 **三针 1 脚** | Maix GND |
| C 板发送 | 三针 **2 脚** PG14/TX | Maix **A22/RX** |
| C 板接收 | 三针 **3 脚** PG9/RX | Maix **A21/TX** |

保留已测通的编码器 A/B 顺序和电机六芯插头。编码器 GND 接逻辑地，供电按编码器规格和驱动模块分配，确认 A/B 的高电平与 3.3 V 逻辑匹配。C 板 PWM 排 **A 行是地，B 行是 5 V 供电，C 行是信号**。编码器从驱动模块取电时，B 行留空。C3、C4、C7 空出，C8 是 DBUS。TIM1/TIM8 用于编码器计数，可用 GPIO 加独立定时器扩展其他 PWM。相机串口为 115200 8N1，Type-C 走独立 5 V。[大疆引脚对照](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20%E5%BC%80%E5%8F%91%E6%9D%BF%20C%20%E5%9E%8B%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8C.pdf#page=18) · [MaixCAM2 UART](https://wiki.sipeed.com/maixpy/doc/en/peripheral/uart.html)

## 四针接头和整车供电

| 外壳 UART2 四针 | 接线 |
| --- | --- |
| 1 · PB7，原 RX | TB6612 `AIN2` |
| 2 · PA9，原 TX | SPT5425LV 橙线 `S`，3.3 V PWM |
| 3 · GND | 共地，接舵机降压模块 `OUT−` 或同一配电地点 |
| 4 · 5 V | 空 |

SPT5425LV 红线接独立 **5.0 V 降压 `OUT+`**，棕线直接接该模块的 `OUT−`。推荐 5 V / 5 A，产品资料列出的堵转电流为 2.5 A。主电池经过保险和总开关分为四路。各支路的地在配电处汇合，电机和舵机的回流走供电线。[SPT5425LV 官方规格](http://www.spt-servo.com/Product/1027594540.html) · [整车配电](../../../docs/design/power.md)

~~~mermaid
flowchart LR
    BAT[电池] --> SW[保险和总开关]
    SW --> CB[C 板 XT30]
    SW -->|VM| DRIVER[TB6612 驱动板]
    SW --> CAM5[相机 5 V 降压]
    SW --> SER5[舵机 5 V 降压]
    CAM5 -->|Type-C| CAM[MaixCAM2]
    SER5 -->|红线和棕线| SPT[SPT5425LV]
    CB -->|八针 IO 和四针 1 接控制输入| DRIVER
    DRIVER -->|AO1 AO2 和 BO1 BO2| MOTORS[左右电机]
    ENC[左右编码器] -->|C1 C2 C5 C6| CB
    CB -->|四针 2 到橙线| SPT
    CB <-->|三针 UART1| CAM
~~~

SWD 点检接下载器的 SWDIO、SWCLK 和 GND，按下载器需求另接目标电平参考。CAN、DBUS、相机 FPC 和 5 V 激光口在本线束上留空。如需 ADS1015 或 STS3215，使用对应的[原线束和扩展配置](board.md#候选外设与插座复用)。

## 上电顺序

1. VM、舵机电源先断开。用万用表逐根核对迁移线和地，单独给降压模块上电测红棕之间约 5.0 V，再断开。刷对应 HEX 并读回验证。Maix 的 `doctor --only uart` 报告中 `wiring` 应为 `compact`。
2. **先测舵机。** 选 `tb6612_compact_servo.hex`，它锁定轮驱。脱开连杆、留足舵盘空间，再接舵机 5 V。运行下方命令，长按 KEY 至少 2 秒再松开。先发 1500 µs 中位，再用 1450 或 1550 µs 验方向。模板放行 1400–1600 µs。测出两侧机械限位后，在 `profiles/tb6612_compact_raised.h` 填有余量的限值并重编舵机点测镜像。KEY、串口错误、STOP 和指令超时都会停止发新脉冲。已经开始的高电平到其设定脉宽后拉低，避免舵机把截短脉冲理解成另一个位置。需要确定卸力时独立切断舵机供电。
3. **再验双轮。** 断动力换成 `tb6612_compact_raised.hex`。手拨核对编码器，固定底盘并架空两轮后再给 VM。短按 KEY，逐侧看前后方向、另一侧串动和停车。
4. **上地演练。** 复量带载轮周、轮距、加减速和停距，用 `tools/match_profile.py template --mode rehearsal --wiring compact` 生成现场表。`ads`、`servo` 保持 `null`，填实测轮参后生成 C 板固件和清单。初赛的禁止抓取条款见[比赛规则](../../../docs/competition/rules.md)。

从同次制品的相机应用目录运行。

~~~sh
python3 main.py doctor config/bench.json --only uart --report runs/wiring.json
python3 main.py bench-guide --pulse-us 1500 --duration-ms 700
python3 main.py bench-wheels --wiring compact --case all --speed-mm-s 50 --pulse-ms 160 --log runs/compact-wheels.jsonl
~~~

两份 HEX 和校验文件在 [C 板 Actions 的 cboard-tb6612-compact 制品](https://github.com/AUST-A310/EPIAC_rescue/actions/workflows/cboard.yml)。该次提交的相机 ZIP 在 [MaixCAM2 Actions 的 rescue-maixcam2 制品](https://github.com/AUST-A310/EPIAC_rescue/actions/workflows/maixcam2.yml)。
