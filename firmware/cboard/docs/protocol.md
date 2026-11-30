# MaixCAM2 ↔ C 板串口协议 v1

MaixCAM2 发出车体左右轮目标速度和推杆请求，C 板回报实际轮速、编码器、惯导、供电、机构和停车原因。画面识别、目标编号、己方区域和得分归视觉侧管理；C 板拥有使能、比赛计时和本地停车权。[Maix 业务调用手册](maix-api.md) · [C 端线格式](../include/rescue/link.h) · [Python 编解码](../host/rescue_link.py)

## 接线和首次双向核对

C 板外壳标为 **UART1** 的三针座对应 MCU **USART6**。两侧均为 3.3 V 逻辑，115200、8 数据位、无校验、1 停止位、无流控。连接 1 脚 GND 到 GND、2 脚 PG14/TX 到相机 A22/UART4_RX、3 脚 PG9/RX 到相机 A21/UART4_TX。正电源分别走已设计的供电支路。MaixCAM2 端将 A21、A22 分别复用为 UART4_TX、UART4_RX，对应 Linux 设备 `/dev/ttyS4`。[MaixCAM2 串口与 pinmap 官方说明](https://wiki.sipeed.com/maixpy/doc/zh/peripheral/uart.html)

在本目录的上一级 `firmware/cboard` 使用 Python 3。安装 `pyserial` 后，可从 Mac 的 3.3 V USB-TTL 或已完成 pinmap 的 MaixCAM2 运行前两行。台架使用禁能镜像并断开驱动动力。将串口名换成实际路径。

```sh
python3 host/rescue_link.py listen /dev/cu.usbserial-实际端口 --seconds 5
python3 host/rescue_link.py probe /dev/cu.usbserial-实际端口
python3 host/rescue_link.py decode 000f011044332211feff04030201047805a6ffa89a00
python3 -B -m unittest discover -s tests -p 'test_link*.py'
```

`listen` 只接收。台架命令 `probe` 先握手和对时，再查询状态、诊断、惯导及机构反馈。板端声明扩展能力时，对状态使用 0x09→0x8A 并另读 PROFILE、FEEDBACK。其他 v1 板端用 0x03→0x83 查询状态。结果输出为 JSON。运行中收到新的会话请求会停车，故在比赛前使用。CLI 的 `decode` 和 Python 编解码单元测试可脱离串口运行。板端 TX/RX 的实物验收需在新固件上取得实际双向响应。

## 帧结构

线上完整帧为 `00 || COBS(raw) || 00`。连续 00 表示空边界。COBS 将 raw（含 CRC）按零字节分段，每段先发“非零字节数＋1”，再发该段非零字节，包括末尾空段。raw 最多 79 字节，单帧最多 82 字节。接收满 80 个非零编码字节后若再收到一个非零字节，丢弃至下一 00。长度错误、未知版本或类型、COBS 错误、CRC 错误均不进入命令处理。每个发包的前导 00 可在上个包截断后恢复边界。

所有多字节整数用小端；有符号量用二进制补码。结构体对齐及 `sizeof(rl_frame_t)` 与线格式无关。

| raw 字节偏移 | 类型 | 含义 |
| --- | --- | --- |
| 0 | u8 | version，固定为 1 |
| 1 | u8 | message type |
| 2 | u32 | session，板端分配的非零会话；初始 HELLO 用 0 |
| 6 | u16 | seq，请求标识；命令窗口以模 65536 计算 |
| 8 | u32 | deadline_ms，C 板单调时钟的绝对到期毫秒。查询、STOP 和回复填 0 |
| 12 | u8 | payload 长度 N，当前版本按消息类型严格匹配 |
| 13 | N 字节 | payload |
| 13+N | u16 | CRC-16/IBM-3740，覆盖 raw[0..12+N]，poly 0x1021，init 0xFFFF，非反射，xorout=0；ASCII “123456789” 的校验值为 0x29B1 |

## 请求、响应和时效

下表的偏移从 **payload 首字节** 起算。REPLY/WELCOME/ACK 与显式查询的响应均回送请求 seq。已建会话时主动 STATUS 目标周期 40 ms，使用独立的板端遥测序号。早期 v1 的状态查询与主动状态均用 0x83，两个来源的 seq 可能偶然相等。扩展固件提供独立的 0x8A 应答，要求精确的查询应答时使用 0x09 请求。

类型列使用十六进制，长度单位为字节。

| 类型 | 方向／长度 | 字段 |
| --- | --- | --- |
| 01 HELLO | 相机→C，4 | 客户端非零随机 nonce u32。重试同次握手需原样重发，重新连接用新 nonce |
| 81 WELCOME | C→相机，10 | nonce u32@0，capabilities u32@4，最大允许命令时效 u16@8（ms）。header.session 给出本次会话 |
| 02 SYNC | 相机→C，4 | cookie u32，每次探测独立；本地主机保存发送时刻 |
| 82 SYNC_REPLY | C→相机，12 | cookie u32@0，板端收到完整请求时刻 u32@4，准备回复时刻 u32@8，均为 ms |
| 03 STATE_QUERY | 相机→C，0 | 基础查询，返回 STATUS；与主动 STATUS 共用类型 |
| 04 DIAG_QUERY | 相机→C，0 | 请求一次 DIAG |
| 05 AUX_QUERY | 相机→C，0 | 请求板载三轴陀螺、磁场和温度快照 |
| 06 DEVICE_QUERY | 相机→C，0 | 请求执行器型号、工作模式和新鲜反馈 |
| 07 PROFILE_QUERY | 相机→C，0 | 读取当前固件配置，要求 WELCOME 能力 bit11 |
| 08 FEEDBACK_QUERY | 相机→C，0 | 读取控制器接收的目标、动作进度和带采样时间的反馈，要求能力 bit11 |
| 09 STATUS_QUERY | 相机→C，0 | 严格查询当前状态，要求 bit11，使用独立的 STATUS_REPLY 应答类型 |
| 10 WHEELS | 相机→C，4 | 左轮、右轮有符号 i16@0、@2，单位 mm/s。两轮均以车头为正。协议上限 ±300 mm/s，实车档可更低 |
| 11 PUSH | 相机→C，3 | 操作 u8@0，行程千分比 u16@1。0 释放、1 回零时行程字段置零；2 定位时 0..1000 对应已标定的缩回至伸出。反馈的 ticks 与命令千分比使用不同单位 |
| 12 STOP | 相机→C，0 | 立即撤销轮桥与推杆许可。接收有效 STOP 时不依赖当前会话、时钟同步或新序号 |
| 83 STATUS | C→相机，53 | 运动与健康快照，见下表 |
| 84 ACK | C→相机，2 | 请求 type u8@0，result u8@1。0 已受理，1 会话错，2 序号错，3 已过期／过远，4 当前状态不允许，5 参数越界，6 功能不可用，7 故障 |
| 85 DIAG | C→相机，36 | 复位原因、链路和设备诊断，见下表 |
| 86 AUX | C→相机，22 | 板坐标系原始三轴物理量与磁场样本年龄，见下表 |
| 87 DEVICE | C→相机，20 | 执行器发现和带样本时效的负载、电源、温度、电流原码，见下表 |
| 88 PROFILE | C→相机，41 | 当前配置、端点和周期 |
| 89 FEEDBACK | C→相机，60 | 带采样时间的控制反馈及本地准入状态 |
| 8A STATUS_REPLY | C→相机，53 | 仅应答 09；载荷与 83 STATUS 完全相同 |

**会话与重放。** C 板重新启动或另建会话后，先前的动作帧失效。相同 nonce 的握手重试不能重置动作序号或重启比赛。比赛中不同 nonce 会撤销运动；恢复通信仍受本地起跑和终局规则约束。WHEELS 与 PUSH 共用一个动作序号空间；同一会话已有动作后，新序号须满足 `1 <= (new - last) mod 65536 <= 32767`。序号可从 65535 转到 0。重发完全相同的旧动作不延长有效期，周期目标应使用新序号和新的有效观测。CRC 用于检错。

**动作时效。** 动作帧的 `delta=(deadline_ms−board_now_ms) mod 2^32` 必须满足 `1 <= delta <= 150`，并遵守 WELCOME 的最大时效。到期按板端时钟判定，零速与停车均可主动下发。SYNC、状态查询及 ACK 不续租轮速或推杆。相机建议 30–50 Hz 更新轮速，推送期间持续发 WHEELS(0,0) 保持轮速租期，同时用相同操作和行程、递增 seq 独立续租推杆。先将两侧轮速指令均置零，等两轮实测速率均不超过 15 mm/s 后才可发 HOME/POSITION。释放扭矩后回零资格撤销，下一次定位前须再次 HOME。装有推杆时，恢复非零行驶前还须确认机构回到收拢位置、原点开关有效、位置反馈新鲜并且关扭矩已获回读。调用 Python `Client.wheels()` / `push()` 时同时传入源观测的本机单调时间和当前时间；图像积压跨过时效后直接丢弃。推杆动作受理后，还应检查机构状态、位置、原点、有效位和故障。

**时钟对齐。** Python 端仅接受本次会话、正确 seq 和 cookie 的回复。用本机收包时刻对应板端发送时刻作为板时下界，保留 3 ms 余量，拒绝往返超过 50 ms 的采样以及超过 1 s 未同步的动作。若旧图像距到期已不足一次实测往返延迟和余量，客户端会拒绝发包。视觉定位可自行保存完整四时间戳估计钟差，并在打滑、遮挡时降低观测权重。

**赛场状态。** 0 LOCKED 为诊断锁定，1 READY 为赛前待机，2 RUNNING 为比赛计时，3 STOPPED 为本轮停机，4 SETUP 为准备窗口。起跑由实体 KEY 完成。READY 已握手时长按 KEY 至少 2 s 再松开，配置推杆时进入最长 15 s 的回零准备窗，此期间轮桥禁能，仅允许回零续租或释放。比赛计时上限 180 s。停止原因 0 无、1 本地 KEY、2 远端 STOP、3 指令租期到期、4 传感器或 IO 故障、5 比赛到时、6 控制轮询超时。[状态机与编译配置](../include/rescue/app.h)

## STATUS 载荷

| 偏移 | 类型 | 字段、方向与单位 |
| --- | --- | --- |
| 0、4、8 | u32×3 | 生成快照时的 C 板 ms、本轮已运行 ms、faults 位图。快照内各传感器按各自周期更新 |
| 12、14、15 | u16，u8，u8 | 有效位 valid，比赛状态，推杆状态 |
| 16、20 | i32×2 | 左、右累计编码器计数，车体向前均为正，按模 2³² 解开跨圈差 |
| 24、26、28 | i16×3 | 左右轮速 mm/s、静止零偏修正后的陀螺仪原生 Z 轴角速度 mrad/s |
| 30、32、34 | i16×3 | 板载加速度计三个轴，mg（千分之一标准重力加速度） |
| 36、38、40 | u16×3 | 主电池 mV、左／右桥电流 mA |
| 42、44 | u16，i16 | 舵机反馈实际位置 ticks、舵机反馈电流 mA |
| 46、47 | u8×2 | 输入位（bit0=已消抖 KEY 按下，bit1=读取时原点引脚处于有效电平；bit1 不表示已完成回零）、最近停机原因 |
| 48、50、52 | i16×2，u8 | 速度控制环给出的逻辑左右轮有符号占空请求（‰），STS 返回的错误字节（已锁存报警优先） |

- valid 的 bit0..9 依次对应编码器、已校准且新鲜的陀螺、加速度、标定后的电池电压、左桥电流、右桥电流、推杆位置、推杆电流、原点输入、舵机错误字节。读取每个量之前先检查对应位；缺测量时 0 不能当作测量值。
- capabilities 的 bit0..10 依次为编码器、TB6612、DRV8874、发现陀螺、发现加速度计、电池比例已配、两个桥电流比例已配、推杆已配、原点开关已配、ADS1015 已配、运动档放行。bit11 表示支持 PROFILE、FEEDBACK 和带独立响应类型的 STATUS_QUERY 查询，对应 SDK 的 `Capability.EXTENDED_CONTROL`。能力描述硬件／配置，可用样本由 valid 独立标识。
- faults 的 bit0..11 分别为配置、板级、链路、驱动桥、编码器、堵转、轮向相反、IMU、电池、推杆、控制时序、随机源。推杆状态为 0 OFFLINE、1 IDLE、2 HOMING、3 MOVING、4 HOLD、5 FAULT。[状态与故障定义](../include/rescue/app.h) · [设备状态](../include/rescue/devices.h)

## DIAG 载荷

| 偏移 | 类型 | 字段 |
| --- | --- | --- |
| 0、4、8、12 | u32×4 | MCU 复位标志原值、UART 错误计数、无效帧计数、TX 丢帧计数 |
| 16、18..25 | u16，i16×4 | PF10 原始 ADC 计数，ADS1015 AIN0..3 原始计数 |
| 26、28 | u16×2 | 已标定的 5 V、6 V 支路电压，mV |
| 30、31 | u8×2 | 机构本地故障枚举（DEV_OK 至 DEV_TIMEOUT），诊断有效位 |
| 32、34、35 | i16，u8，u8 | 舵机原始电流码，舵机状态位（bit0 已回零，bit1 本帧的原始电流码有效），机构状态 |

诊断有效位 bit0 为 PF10 原码，bit1..4 为四路 ADS 原码，bit5..6 为两路已标定电压，bit7 表示已确认释放舵机扭矩。舵机原始电流码结合本帧字节 34 的 bit1 判读。PF10 原码与标定电压、ADS 原码与电流值分别提供，便于在通道尚未标定时使用万用表对照。

## AUX 载荷

| 偏移 | 类型 | 字段 |
| --- | --- | --- |
| 0、4 | u32，u16 | 板上 ms、有效位（bit0 三轴陀螺新鲜，bit1 磁场有效，bit2 BMI088 温度有效） |
| 6、8、10 | i16×3 | 板坐标系陀螺 X/Y/Z，mrad/s，未扣静止零偏 |
| 12、14、16 | i16×3 | 板坐标系磁场 X/Y/Z，每单位 0.1 µT |
| 18、20 | i16，u16 | BMI 温度每单位 0.01 °C；磁场样本年龄 ms，缺有效样本为 65535 |

AUX 保留传感器原生坐标系。磁场年龄从此次转换请求发出时算起。车体安装旋转、软／硬铁标定和航向融合由上层处理。STATUS 的单轴角速度扣除静止时测得的 Z 轴偏置；与车体偏航的对应关系须根据实际安装朝向确认。

## DEVICE 载荷

| 偏移 | 类型 | 字段 |
| --- | --- | --- |
| 0、4 | u32×2 | 板上 ms、舵机 UART 错误计数 |
| 8、10、11 | u16，u8，u8 | 型号原码，工作模式原码，标志位（bit0 已读型号、bit1 已读模式、bit2 本帧反馈新鲜、bit3 观察模式） |
| 12、14、15 | i16，u8，u8 | 负载千分比，舵机反馈电压（0.1 V/码）、舵机温度（°C） |
| 16、18 | u16，i16 | 反馈年龄 ms（缺新鲜反馈为 65535），舵机原始电流码 |

型号与模式由实际设备读取后保留。台架 `probe` 输出 `device`，据此记录 `expected_model`。负载、电压、电流和温度均使用 bit2 判断新鲜度。

## 扩展查询的版本协商

PROFILE_QUERY、FEEDBACK_QUERY 和 STATUS_QUERY 是 v1 的可选扩展，帧头版本仍为 1。建立新会话后检查 WELCOME 的 `capabilities & 0x0800`。置位时，空载荷查询使用当前 session、新 seq、deadline_ms=0。C 板以同一 session、同一 seq 按需响应。运动目标、动作租期和比赛时钟由各自原有事件更新。早期 v1 固件（如 `5cc70e9`）未声明该位。与其对接时使用基础查询，并把“可用轮速上限”“已确认本次推杆到位”等缺失信息保留为未知。旧客户端可继续使用原有消息。未知标志位按原值保存，已定义位逐位解释。[C 消息号、长度与标志定义](../include/rescue/link.h) · [板端应答实现](../src/app.c)

### STATUS_REPLY 载荷（0x8A，53 字节）

使用 0x09 STATUS_QUERY 时，匹配当前会话、请求 seq 和响应类型 0x8A。其全部字段、偏移、时钟和有效位见上文 STATUS 载荷。轮速 0、按钮松开及故障原因均沿用同一语义。主动推送仍为 0x83，可独立更新最近状态。早期固件使用 0x03→0x83，客户端只能将匹配帧作为同会话状态快照，无法从帧头证明它由本次读取触发。在策略需要区分刚触发查询与主动上报时，先检查 bit11。[Python 状态快照](../host/telemetry.py) · [请求与主动消息的处理](maix-api.md)

### PROFILE 载荷（0x88，41 字节）

除调度周期和配置标志外，物理参数须先检查 flags bit0。下表偏移均从 payload[0] 起算，线上整数小端、无填充。编码器分辨率和轮周均来自加载的配置。策略侧可用已标定的轮周换算距离，有效轮距另从车体几何标定取得。

| 偏移 | 类型 | 字段 | 单位与解释 |
| --- | --- | --- | --- |
| 0 | u16 | max_wheel_mm_s | 单轮目标速度绝对值上限，mm/s。可接受范围为该值的负值到正值 |
| 2 | u16 | max_pwm_permille | 单轮控制器输出的占空绝对值上限，‰ |
| 4 | u32 | accel_um_s2 | 指令斜坡加速度限值，µm/s²。除以 1000 得到 mm/s² |
| 8、12 | u32 各一 | left_circumference_um、right_circumference_um | 物理左、右轮配置的轮周，µm |
| 16、20 | u32 各一 | left_counts_per_turn、right_counts_per_turn | 左、右输出轮每整转的四倍频计数 |
| 24、26、28 | u16 各一 | home_ticks、end_ticks、tolerance_ticks | 原位和伸出终点的单圈绝对编码值、到位容差，均为 ticks。要求 flags bit2 同时为 1。端点可递增或递减 |
| 30 | u16 | cutoff_mv | 配置的电池低压阈值，mV。0 表示未设置正电压门限 |
| 32 | u32 | match_duration_ms | 比赛时长上限，ms，此版 180000 |
| 36、38 | u16 各一 | control_period_ms、status_period_ms | 轮速控制与主动 STATUS 的目标周期，ms，此版分别为 10 和 40 |
| 40 | u8 | flags | bit0 配置通过板端检查，bit1 配有推杆，bit2 已有通过检查的推杆行程参数，bit3 机构为观察模式 |

bit0 清零时，固定的比赛与调度周期仍可读取，物理参数不作换算依据。bit2 清零时，即便端点字段为 0 也不能据此求行程。bit1 和 bit3 表示固件所选配置，型号是否实际读到见 DEVICE，推杆当前位置见 STATUS 或 FEEDBACK。[配置读取与缺测值定义](../host/telemetry.py)

### FEEDBACK 载荷（0x89，60 字节）

`now_ms` 与四种采样时刻共用 C 板 32 位单调时钟。在一帧内用 `(now_ms - sample_ms) & 0xFFFFFFFF` 计算该样本在板端生成快照时的年龄。收到帧后的缓存时间用 Maix 自身单调时钟从 `received_at_ms` 算起。相机曝光时间与板上采样时间配对前须经 SYNC 映射。数据有效位为 1 时，数值和时间戳 0 均可为真实值，包括计时器回绕时刻。

| 偏移 | 类型 | 字段 | 单位、方向与生效标志 |
| --- | --- | --- | --- |
| 0 | u32 | now_ms | 生成本次快照的板时，ms |
| 4 | u32 | encoder_ms | 最近一次轮速控制采样板时，ms，bit0 |
| 8 | u32 | gyro_ms | 最近一次陀螺采样板时，ms，bit1 |
| 12 | u32 | accel_ms | 最近一次加速度采样板时，ms，bit2 |
| 16 | u16 | flags | 控制器状态及字段有效性，逐位含义见下表 |
| 18、20 | u16、u8 | last_action_seq、last_action_kind | 本会话最近受理的 WHEELS 或 PUSH 的序号和请求类型，bit3。它们共用序号空间，STOP 与查询均不改写此记录 |
| 21、23 | i16 各一 | requested_left_mm_s、requested_right_mm_s | 当前控制器存储的物理左右轮目标，mm/s，向前为正。停车清零。实测轮速在偏移 42、44 |
| 25 | u8 | push_action | 当前有租期的动作，1=HOME、2=POSITION，bit5 |
| 26 | u16 | push_extent_permille | 当前指令目标行程，‰，bit5。HOME 为 0，POSITION 范围 0–1000 |
| 28 | u16 | push_started_seq | 当前 HOME 或 POSITION 第一次获受理的序号，bit5。相同操作和目标续期时保持原值 |
| 30、32 | u16 各一 | wheel_lease_ms、push_lease_ms | 在快照时刻各自的剩余租期，ms。bit4、bit5 分别生效，未生效时相应字段为 0 |
| 34、38 | i32 各一 | left_counts、right_counts | 物理左右轮累计四倍频计数，向前递增，按模 2³² 计算增量，bit0 |
| 42、44 | i16 各一 | left_mm_s、right_mm_s | 同一次轮速采样的左右轮实测速率，mm/s，向前为正，bit0 |
| 46 | i16 | gyro_z_mrad_s | 已扣除静止零偏的传感器 Z 轴角速度，mrad/s，bit1 |
| 48、50、52 | i16 各一 | accel_x_mg、accel_y_mg、accel_z_mg | 传感器坐标系三轴加速度，mg（千分之一标准重力加速度），bit2 |
| 54 | u32 | push_feedback_ms | 最近一次有效推杆位置反馈的板时，ms，bit11 |
| 58 | u16 | push_position_ticks | 该次反馈的舵机实际位置，单圈绝对 ticks，bit11。与目标行程千分比量纲不同 |

| flags 位 | 为 1 的板端条件 | 清零时的处理 |
| --- | --- | --- |
| 0 | 控制器已有双轮采样 | 忽略双轮计数、速度与 encoder_ms |
| 1 | 陀螺已完成 100 个样本的静止零偏校准，最近样本年龄 ≤70 ms | 忽略 Z 轴角速率和 gyro_ms |
| 2 | 加速度样本年龄 ≤70 ms | 忽略三轴值和 accel_ms |
| 3 | 本会话已受理至少一条 WHEELS 或 PUSH | 最近动作序号和类型未知。序号 0 本身合法 |
| 4 | RUNNING 且轮速租期有效。包括物理启动后的初始命令窗口 | 当前快照没有存活的轮速租期 |
| 5 | HOME 或 POSITION 仍有效，包括到位后的续期保持 | 释放、停止、过期或未发起时，忽略动作、目标和首次序号 |
| 6 | 已配置推杆，机构通过板端收拢互锁检查 | 可能未装或尚未收好。轮动准入看 bit10 |
| 7 | 机构已有有效回零记录 | 下一次定位须先完成回零 |
| 8 | 板端已回读关扭矩，且这次核对距今 ≤300 ms | 关扭矩尚未得到新鲜的回读确认 |
| 9 | 活跃动作已进入 HOLD，机构无故障且已回零，新鲜实测位置落入目标容差。目标为原点时还要求实时原点和去抖原点均有效 | 当前目标尚无到位确认。与 bit5、同会话的 push_started_seq 一起判断 |
| 10 | 本帧时刻轮速租期有效、无故障、无活跃推杆，已配置的推杆通过收拢检查 | 暂不具备非零轮速准入条件。置位后，新指令仍须满足自身的范围、序号和时效，并检查 ACK |
| 11 | 推杆位置反馈为有效非负值，样本年龄 ≤100 ms | 实际推杆位置和 push_feedback_ms 均未知 |

**动作确认。** ACK 对应单条请求的受理结果。策略发起 HOME 或 POSITION 时保留首次成功 ACK。同目标续租使用新请求序号，后续 WHEELS 心跳也会更新最近动作。读到新鲜 FEEDBACK 后，以同一会话、bit5 和 bit9 同时置位、push_started_seq 等于首次 ACK 的 seq 确认该动作到位。SDK 提供 `feedback.completed_for(first_ack)`。RELEASE 的物理结果另看 bit8。底盘重新接受非零轮速看 bit10。断线或 ACK 丢失时，保留动作结果未知，查询时检查同一会话与上述证据。执行器到位后的物资落区仍由视觉确认。[Maix 应用调用与异常处理](maix-api.md)

## 互操作样例

以下均为完整线上字节，可在 Mac 上直接喂给 `decode`。C 与 Python 测试共用公开向量，另通过编译出的 C 程序交叉编码／解码随机帧、损坏后恢复、分片读取和整数回绕。

| 用例 | 完整十六进制 |
| --- | --- |
| HELLO，session=0，seq=1，nonce=0x12345678 | `000301010101010201010101010804785634129ffe00` |
| STOP，session=0，seq=0 | `000301120101010101010101010103d55c00` |
| WHEELS，session=0x11223344，seq=65534，deadline=0x01020304，左 +120、右 −90 mm/s | `000f011044332211feff04030201047805a6ffa89a00` |

MaixCAM2 比赛程序通过 `CBoard` 实例握手、同步时钟、调用轮速和推杆，并读取具名反馈。SDK 负责串口分帧、会话和应答匹配。策略层负责采集时间、续期节拍与动作完成判断。板端返回 STOPPED、发生故障或进入新会话后，丢弃上一轮图像与待发动作。[Maix 业务调用手册](maix-api.md) · [CBoard 实现](../host/cboard.py)

## 相机侧差速几何接口

`host/odometry.py` 将 STATUS 的物理左右轮计数积成为局部位姿，也可以把机体速度转换成 WHEELS 指令需要的左右轮 mm/s。车体 x 指向车头，y 指向车体左侧，从上方看逆时针偏航为正。由 `Geometry` 显式传入实测有效轮距和左右带载滚动周长（m）；两轮的默认名义分辨率均为 56000 counts/rev，可分别覆盖。[实现](../host/odometry.py) · [符号与跨界测试](../tests/test_link_odometry.py)

```python
from host.odometry import Geometry, Odometry, Pose

# track_m、circ_l_m、circ_r_m 由本车标定加载。
geometry = Geometry(track_m, circ_l_m, circ_r_m)
odom = Odometry(geometry)
odom.begin_session(client.session, Pose(0.0, 0.0, 0.0))  # 校验 WELCOME 后调用
sample = odom.observe(status_frame)
v_left, v_right = geometry.wheel_targets(linear_m_s=0.08, yaw_rad_s=0.15)
```

积分采用 `ds=(dr+dl)/2`、`dyaw=(dr−dl)/track` 和区间内恒曲率圆弧。位置单位 m，偏航 rad，速度单位 m/s 和 rad/s。累计轮数／板时均按 32 位回绕还原；旧包、重复时间戳、错误会话均不会积入位姿。新会话或经独立观测确定车被搬回起点时重新 `begin_session(session, pose)`。缺测后的首帧、默认超过 250 ms 的间隔或与物理轮速上限不符的突跳会留下事件并保留上一有效位姿；调用方可据此重新定位。该输出是纯轮式里程计，场地绝对定位与打滑补偿由视觉模块负责。

策略层调用 `CBoard.set_twist()` 下发车体速度，在裁判搬车并获得独立位置观测后调用 `CBoard.reset_pose()`。调用顺序与单位见[Maix 业务调用手册](maix-api.md)。

### 标定身份与实体起跑的视觉准备

WELCOME 的 bit12 表示支持 IDENTITY 扩展。bit13 为 `COMPACT_TB6612`，报告编入的接线表。bit14 为 `GUIDE_PWM`，表示本固件提供 SPT5425LV 点测。GUIDE_PWM 只在物理 KEY 长按松开后的 SETUP 受理，此镜像的 WHEELS 禁用。脉宽到期、再次按 KEY、链路故障及 STOP 均退出点测。ACK 表示板端接受脉宽请求，机构位移在实物上量。原有固定长度报文保持兼容。

| 类型 | 负载 | 含义 |
|---|---|---|
| 0x0A IDENTITY_QUERY → 0x8B IDENTITY | 0 → 54 字节 | 回复回显 seq。0 为 schema=1，1 为用途（0 diagnostic、1 raised、2 rehearsal、3 match）。2–33 为完整标定 SHA-256 原始 32 字节，34–53 为干净固件源码 Git ID 原始 20 字节；全零表示未知。 |
| 0x14 GUIDE_PWM → ACK | 2 字节 | 小端 u16 脉宽 µs。500–2500 是协议范围，固件另查本机端点。0 停脉冲并退出 SETUP。需要当前 session、递增 seq 和至多 150 ms 的有效截止时刻。 |
| 0x13 VISION_READY → ACK | 0 字节 | 截止时刻来自当前会话的新鲜相机观测，与其他带时效请求一样最多 150 ms。用于赛前新鲜画面许可。不会设置轮速或推杆、启动计时、改变轮速或推杆的到期时间。 |

场地用 `rehearsal` 和 `match` 均在短按 KEY 释放时复核有效期；正式推杆配置还检查原点开关及其消抖、位置时效和已回读关扭矩。条件不足时保留赛前状态，重新准备后须再次按键。长按仍能进入正式推杆的 SETUP 回零。演练镜像的舵机端口不启用，诊断默认锁定。图像准备失效、STOP、换会话不能复用过去的许可；准备帧在 RUNNING 或 SETUP 状态收到时仅确认，不触发动作。
