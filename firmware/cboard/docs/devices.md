# 推杆、原点与外置采样

默认关闭选配端口。装车时分别配置推杆与外置 ADC。底盘使用 TB6612 时，轮桥电流、推杆电流、5 V 和 6 V 遥测各自的有效位取决于所装传感器与实测标定。

## 接线

| 接口 | 接线与职责 |
| --- | --- |
| STS3215 半双工总线 | USART1 TX/RX 对应 PA9/PB7，PE0 控制外部三态驱动器方向，PE1 读低有效原点。USART TC 确认最后一个停止位送出后切回接收。单线舵机经电平匹配的收发器接入，抑制本机回显。独立 6 V 支路给选定的 7.4 V 版本供电，与 C 板信号共地。针号详见[板级接线](board.md)。 |
| 原点与行程 | 原点开关触发时 PE1 拉低，板端上拉。独立机械端挡配合导轨，调整原点使开关在触及端挡前稳定动作。收回和完全推出的绝对位置均落在单圈 0–4095 内，允许伸出时计数递减。 |
| ADS1015 | PF1/SCL、PF0/SDA，3.3 V 开漏上拉，7 位地址 0x48–0x4B。AIN0/1 分别采物理左/右 DRV8874 电流感测端，AIN2/3 分别采分压后的 5 V、6 V 支路。输入电压须符合 ADC 实际供电和输入限制。 |

## 策略层调用

单个前台循环每 1–5 ms 调用一次 `devices_step()`，传入板时钟、原点开关和本地动作授权。先请求 HOME，观察 `homed && state == DEV_HOLD`，然后请求 POSITION。0–1000 是从原点到标定终点的千分比。有效行程 80 mm 时，500 对应 40 mm。动作完成后用 RELEASE 解除扭矩，再次定位前需重新回零。动作接受、实际到位、已证实解除扭矩分别有独立结果。装有推杆时，轮动准入可调用 devices_is_stowed()：空闲状态下扭矩寄存器每 200 ms 重读，读回关闭须在 300 ms 内，位置反馈在 100 ms 内，实时和去抖原点均需成立。

未装舵机时，令 `servo_enabled=false`。初装已接舵机但端点和电流尚未标定时，按下表选择观察配置；只有 ADC 时可单独启用 `ads_enabled`。这两项应与板级配置相符。调试人员使用能力位和测量有效位决定能否进入交付步骤。清晰的 C 单位、字段时效与调用时机见[设备接口](../include/rescue/devices.h)。

### 初装时只读量测

在选用的静态整车配置中保持 `allow_motion=false`，设置 `board.servo_present=true`、`devices.servo_enabled=true`、`devices.servo_observe_only=true` 和已接舵机的单播 ID（0–253）。`expected_model=0` 开放型号发现，填入已知型号则进行比对。该配置主动发送扭矩关闭、读回确认和状态查询；即使误发 HOME 或 POSITION，也不会发出目标写入与扭矩开启包。

使用与烧入镜像匹配的带符号 ELF，通过 SWD 查看板上 `devices_t` 实例。先看 `model_seen / observed_model / model_ms` 和 `mode_seen / observed_mode / mode_ms`，时间戳为读到型号、模式的板端毫秒。再检查 `torque_off_confirmed`、`feedback.valid`、`feedback.position_ticks`、`feedback.current_raw`、`feedback.status_ms` 和 `home_stable`。型号读数保留供追踪，在线状态由新鲜的反馈与扭矩读回判断。脱开齿条或驱动传动可安全手动移动时，分别记录原点开关动作附近、工作端与机械止挡前的反馈位置；电流上限、力及速度还需由独立限流台架逐步定值。把核准值写入运动配置后再关闭观察模式。

## 舵机时序与保护

单独连接一个舵机，用厂家工具读取 ID、型号字和工作模式，核实波特率 1 Mbaud、8N1，读写均应答。把 ID 与型号字分别写入 `servo_id` 和 `expected_model`。EEPROM 33 的位置模式值为 0。驱动启动时先请求关闭扭矩，读回寄存器 40，核对型号及模式。后续只改动 RAM。[飞特 STS3215 规格](https://www.feetechrc.com/Data/feetechrc/upload/file/20200611/6372749961523760249976542.pdf) · [厂家寄存器表](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h)

| 事务 | 实现与验收 |
| --- | --- |
| 定位与限幅 | 连写 RAM 41–49，加速度、目标位置、时间 0、速度（tick/s）和输出上限（千分比）。目标写入得到应答后才允许开启扭矩。连续绝对目标最多跨 256 tick，抵达前一段容差内再发下一段。端点之间的有效行程不得横跨编码器零点。 |
| 确认原点 | 输入去抖 15 ms，反馈位置也必须落入 home_ticks ± tolerance_ticks。开关和位置矛盾、超出行程、超时、应答错误、过流均记录故障并请求解除扭矩。校准位置上限位于远端机械止挡之内。 |
| 周期读取 | 连读 56–70，取得位置、输出负载、输入电压、温度和电流，当前应答的原始报警字节及时间分别保存在 feedback.error、error_ms，error_valid 时有效；latched_servo_error 累积已观测到的报警位，直到重新初始化。位置、电流的符号位为 bit15，负载的符号位为 bit10。负载表示驱动输出，末端推力须用力计实测。max_current_raw 参照该机构的测量结果设定；current_uA_per_count 为 0 时，保留原始数且电流 mA 无效。 |
| 解除扭矩 | 失去动作授权或收到 RELEASE 后，将寄存器 40 写 0，隔离旧应答后查询该寄存器，读回 0 才置 torque_off_confirmed。每次只容许一个未完成事务。无应答时重试解除扭矩并锁存故障，断线时物理停机需要独立断电的舵机支路或硬件使能。C 板复位期间，舵机自身通电行为由其上电设置和外部电路决定。 |

正常反馈轮询周期约 20 ms，100 ms 未更新则清有效位；单项请求 15 ms 未收合格应答即触发通信故障。正常解除扭矩后可在重新授权时回零，锁存故障先查明原因，再重新初始化。总线格式与有符号反馈的核对来源为[飞特通信层](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SCS.cpp)和[飞特反馈解码](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.cpp)。

## ADS1015 量程与标定

四路按 AIN0→AIN3 轮询，采用单端单次转换、±4.096 V PGA、1600 SPS。先写配置，在后续前台调度中检查转换完成位及通道设置，再读取转换寄存器的高 12 位。1 LSB 为 2 mV。各通道独立保存 raw、raw_valid、scaled、valid 和板端时间 stamp_ms。单次 I²C 失败或转换超时会清该通道有效位，后续继续采其他通道；100 ms 无新样本也清有效位。[TI ADS1015 数据手册](https://www.ti.com/lit/ds/symlink/ads1015.pdf)

1. 两路电流分别在空载及已知电流下与电流表比较，确认归属、偏置和增益。5 V 和 6 V 在两个电压点与支路插座处的万用表读数比较。
2. 对每路设定 raw_zero 与 units_per_kcount，换算式为 `scaled = (raw - raw_zero) × units_per_kcount / 1000`。桥电流单位 mA，支路电压单位 mV，比例包含外部分压。斜率为 0、换算溢出或满刻度时只提供原始读数。标定后用第三个点核对误差。
3. 快速过流保护由轮桥和供电支路承担。启动尖峰、回生与掉电需要同步示波器或电流探头。

## 上车验证

先断执行器动力，用逻辑分析仪验证方向、1 Mbps 波特率、应答和无本端回显。随后独立限流供电、脱开齿条，验证目标写入和解除扭矩回读。装上导轨后验证回零、半行程、全行程、回缩，再分别模拟原点开路、目标超时与通信中断。记录镜像、标定值、实测推力与距端挡余量。[设备主机测试](../tests/test_devices.c)
