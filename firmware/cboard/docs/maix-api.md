# MaixCAM2 调用 C 板 · Python API

视觉与策略程序导入 `rescue_cboard.CBoard`。它负责建立 UART 会话、对时、关联应答、解析有效位和换算单位。一个进程中的一个控制循环持有串口。摄像头线程可以提交带时刻的观测，由串口所有者决定每一拍要发什么。C 板执行已受理的轮速和推杆指令，并拥有启停权。[公开入口](../host/__init__.py) · [方法签名与注释](../host/cboard.py) · [返回类型与枚举](../host/telemetry.py)

## 接上相机后的第一段程序

将仓库的整个 `firmware/cboard/host` 目录复制到 Maix 应用的 `main.py` 旁，目录名改为 `rescue_cboard`，保留其中的 `__init__.py`。也可在具备 setuptools 的 Python 3.10+ 环境中从 `firmware/cboard` 执行 `python3 -m pip install . --no-build-isolation`。也可以从[已成功的工作流运行](https://github.com/AUST-A310/EPIAC_rescue/actions/workflows/cboard.yml)下载 `rescue-cboard-maix-sdk` 制品，解压后在相机上执行 `python3 -m pip install --no-deps ./rescue_cboard-1.2.0-py3-none-any.whl`。相机使用自带的 MaixPy UART。Mac 可选用 pySerial，把已打开的端口传给 `CBoard(port)`。两种接法使用相同的上层 API。传入的 pySerial 端口会被设成非阻塞读写，默认由打开者关闭。

```python
from rescue_cboard import CBoard, Capability

with CBoard.open_maix() as board:
    info = board.connect()
    state = board.read_status()
    print(info.session, state.match_state, state.faults, state.battery_mv)
    if board.supports(Capability.EXTENDED_CONTROL):
        f = board.read_feedback()
        print(board.profile.max_wheel_mm_s, f.left_mm_s, f.right_mm_s, f.encoder_age_ms)
```

这段代码只握手、对时和查询。首次握手应放在调试阶段；运行中另建会话会让本轮停车。MaixCAM2 的 A21/TX 接 C 板外壳 UART1 的 3 脚 RX，A22/RX 接 2 脚 TX，GND 接 1 脚。SDK 打开 UART4 的 `/dev/ttyS4`，115200 8N1。[完整上电检查程序](../examples/maix_preflight.py) · [Sipeed 官方引脚与串口示例](https://github.com/sipeed/MaixPy/blob/main/docs/doc/zh/peripheral/uart.md)

## 策略侧方法清单

以下 `observed_at_ms` 一律是产生本次决策依据时的 **Maix 单调毫秒**。运动方法按关键字传入，`lease_ms` 默认 100，板端最大值从 WELCOME 读取，现版为 150。所有发包的动作一次只提交一次；重复运动由策略用新鲜观测再次明确调用。所有带应答的方法都是同步的，有单次请求时间预算；`poll()` 与 `latest_status()` 可在主循环中非阻塞使用。

| 意图 | 在 Maix 上调用 | 可用条件、返回和可见效果 |
| --- | --- | --- |
| 打开和连接 | `CBoard.open_maix(geometry=…, timeout_ms=32)`、`connect()` | 打开端口与握手分开。返回 Welcome，含 session、能力位、最大租期。扩展固件同时读取并缓存实际配置到 `board.profile`。再次调用 connect 复用已建立的会话。 |
| 板卡能力、配置 | `supports(Capability…)`、`read_profile()` | Profile 含轮速／PWM 上限、两侧每圈计数、轮周、速度斜坡、推杆端点、公差、欠压门限、比赛／控制／遥测周期。先看 config_valid 和 push_calibrated。 |
| 给相机与编码器对时 | `now_ms()`、`sync_clock()`、`board.clock.host_interval(board_ms, now_ms=…)` | ClockSync 包含主机发送、板收、板发、主机接收四时刻和 RTT。host_interval 返回近期板端采样时刻在 Maix 时钟上的估计区间。运动调用在同步达到 500 ms 时自动刷新。 |
| 等待裁判发车 | `wait_for_start(timeout_ms)` | 等待实体 KEY 使状态进入 RUNNING，返回 Status。STOPPED 抛异常，超时抛 TimeoutError。返回后马上给首个轮速或零速。准备窗口 SETUP 另通过 read_status 观察。 |
| 读比赛进度／停机 | `read_status()`、`poll()`、`latest_status(max_age_ms=100)` | Status 含状态、已运行毫秒、首次停车原因、故障位、KEY 与原点。扩展固件显式查询有专用应答；主动状态约 25 Hz。缓存时间不合格返回 None。 |
| 左右轮速 | `set_wheel_speeds(left_mm_s, right_mm_s, observed_at_ms=…, lease_ms=…)` | 有符号整数 mm/s，轮胎顶面向车头为正。超出当前板端轮速上限时本地报错。RUNNING 下返回本帧 Ack；测得的速度在 Feedback。 |
| 车体速度／转向 | `set_twist(linear_m_s, yaw_rad_s, observed_at_ms=…, lease_ms=…)` | 使用实测 Geometry 换算差速。线速 m/s，左转角速度为正 rad/s。直行给零角速度，原地转向给零线速。两轮任一越限，整条命令拒绝。 |
| 临时停稳 | `hold(lease_ms=…)` | 本拍给两轮零速，比赛继续计时。读取左右实测轮速确认已静止。临时等待、裁判搬车和推送期间都要显式维持零速租期。 |
| 回零、推出、缩回 | `home_pusher(…)`、`position_pusher(extent_permille, …)`、`retract_pusher(…)` | 均要求 observed_at_ms，返回 Ack。HOME 在 SETUP 或 RUNNING 使用；定位仅在 RUNNING，范围 0–1000，须完成回零。缩回等于定位到 0，仍需显式释放。 |
| 同一拍保持零速并推送 | `push_cycle(extent_permille, observed_at_ms=…, lease_ms=…)` | RUNNING 下先给零轮速，再发推杆请求。None 表示 HOME，整数表示定位。返回推杆 Ack。两次写入分别应答，第二次失败时第一条零速可能已生效。SETUP 单发 home_pusher。 |
| SPT5425LV 台架开合 | `set_guide_pulse(pulse_us, observed_at_ms=…, lease_ms=100)` | 副本标为 `GUIDE_PWM` 的舵机镜像上使用，长按 KEY 进入 SETUP 后才受理。单位 µs，0 停输出并退出 SETUP。ACK 确认受理，舵盘角度由实物核对。 |
| 确认到位、释放、退出 | `read_feedback()`、`feedback.completed_for(first_ack)`、`release_pusher()` | 到位与动作首次受理序号对应，重复续租沿用此动作身份。RELEASE 请求撤扭矩；板端的 pusher_stowed 同时检查原点、位置、状态和新鲜的关扭矩回读。退出前再看 wheels_permitted。 |
| 编码器、闭环与动作执行 | `read_feedback()` | 返回严格应答 Feedback，含目标／实测左右轮速、累计计数、采样时刻、剩余租期、当前推杆目标、最近受理动作类型／序号。用于判断视觉下发的命令是否进入执行环。 |
| 惯导、供电与设备健康 | `read_auxiliary()`、`read_diagnostics()`、`read_servo()` | 分别读三轴角速度／磁场／温度，串口错误／四路 ADC 原值／5 V 和 6 V 支路，以及舵机型号／模式／负载／电压／温度。电池、双桥电流和推杆电流在 Status。 |
| 按部件直接读取 | `read_wheels()`、`read_imu()`、`read_power()`、`read_pusher()` | 返回 Wheels、Inertial、Power、PusherReport。每个报告保留组成它的各份带会话及接收时刻的快照。以扩展固件计分别需要 2、3、2、4 次查询。运行中只需本拍闭环数据时可直接 read_feedback；联合报告适合联调和低频采样。[按部件返回的数据](../host/measurements.py) |
| 位姿与裁判搬车 | `board.odometry`、`reset_pose(Pose(x_m,y_m,yaw_rad))` | 打开时注入实测 Geometry，或在 connect 后调用 `use_board_geometry(track_m, pose=…)`，把实测有效轮距与 C 板当前轮周、每圈计数配对。扩展固件每次 read_feedback 用 encoder_ms 更新里程计，基础版以 STATUS 快照时刻近似。搬回后用独立定位结果重设原点并重新读取计数基线，保留会话和比赛时钟。 |
| 终止和释放资源 | `emergency_stop()`、`reconnect()`、`close()` | STOP 可在握手和对时前调用。RUNNING 下终止本轮；显式 reconnect 会清除缓存、时钟和里程计，运行中另建会话也会停车。close 关闭 SDK 自己打开的端口。 |

故障用 `Fault` 位组合，状态用 `MatchState`、`PushState` 等枚举。未来版本的未知枚举会保留其整数。调试日志若需要同时兼容未来值，可直接打印该值。未安装、未标定或未获有效读数的数值字段返回 `None`。例如双桥电流未接时 `left_ma is None`，测得零电流则为 `0`。[字段的精确类型和单位](../host/telemetry.py)

日常调试可直接用 `board.read_wheels().left_mm_s` 查看物理左轮速度，`board.read_power().battery_mv` 查看标定后的电池毫伏值，`board.read_imu().accel_mg` 读取三轴加速度，`board.read_pusher().stowed` 查看板端收拢判定。每份联合报告保留各个来源；做相机融合时应使用编码器、陀螺和加速度各自的采样时刻。

## 一拍运动命令怎么写

```python
from rescue_cboard import MatchState

# board 已 connect，构造时传入 Geometry(实测轮距_m, 左轮周_m, 右轮周_m)。
# 这段函数由比赛主循环在每个新观测后调用。stamp_ms 由采集端提供。
def navigation_tick(board, stamp_ms, linear_m_s, yaw_rad_s):
    board.poll()
    state = board.latest_status()
    if state is None or state.match_state != MatchState.RUNNING:
        return None
    return board.set_twist(linear_m_s, yaw_rad_s, observed_at_ms=stamp_ms)
```

有曝光时间戳时先换算到 Maix 单调时钟；取得的图像可能已经在设备队列中等待，需实测队列时延。丢失当前观测可以立即 `hold()`。不要把旧图像的时刻改成推理完成时刻。运行期间建议 30–50 Hz 发轮速，计入推理、串口传输和应答的最坏耗时。查询、对时和读反馈都不会延长执行器租期。

赛前对时后，`s = board.wait_for_start(…)` 返回 RUNNING 随即调用 `board.hold()`，再进入视觉决策循环。比赛剩余毫秒可取 `max(0, board.profile.match_duration_ms - s.elapsed_ms)`。车体 x 指向车头，y 指向车体左侧；IMU 轴为传感器本体轴，按实车安装旋转后才用于航向融合。

`bench-guide` 会按拍下发同一脉宽并在结束时发 STOP。默认镜像允许 1400–1600 µs。按实体 KEY、链路错误或超过指令时效时 C 板停脉冲。完成配线和机上行程测量再调模板限值。[PWM 舵机接线和点测](compact-wiring.md)

## 推杆交付的四个可区分结果

1. 两轮零速且实测速率均不超过 15 mm/s。保存第一次 HOME 的 Ack；之后按拍续发相同目标。用 `read_feedback().completed_for(first_ack)` 确认这一动作已经达到原点。
2. 发指定行程的定位，保存这次**首次** Ack；逐拍维持轮、杆两份租期。用该 Ack 验证到位。标定行程用千分比，反馈位置用编码器 ticks。
3. 以相同步骤退到 0，确认到位后发 RELEASE。等 `pusher_stowed`，并复查 `wheels_permitted` 再申请非零轮速；最终仍以新轮速请求的 Ack 为准。
4. Maix 用新帧确认物体全足迹留在己方正确区域后才记交付。裁判干预时保留己方颜色、首件和计分记录；在同一会话内停车、重定位，获准后继续。[可导入的逐拍交付实现](../examples/match_io.py)

## 错误、超时与版本

| 调用结果 | 策略侧处理 |
| --- | --- |
| 返回 Ack，accepted 为真 | 板端已受理这个 seq。用 read_feedback 复核实际轮速、当前目标、互锁和到位；受理本身不产生得分。 |
| CommandRejected | 读取 result、request_kind、seq、session。AckResult.SESSION 表示需在合适时机重新建会话；SEQUENCE/EXPIRED 检查指令来源、时序与时钟；STATE/UNAVAILABLE/FAULT 读状态、能力及诊断；RANGE 检查当前 profile。 |
| OutcomeUnknown | 已尝试写出动作，响应丢失或 I/O 中断。带 request_kind、session、seq。链路可用时查 last_action_kind/last_action_seq、目标和状态；仍不确定时按现场需要给新零速或 STOP。SDK 不会重放动作。 |
| ReplyTimeout／TransportError | 握手、对时或读取未完成。动作前为刷新时钟而失败也会得到此类错误，动作尚未写入。握手应答丢失可再调 connect，复用同一 nonce。 |
| ValueError／UnsupportedFeature | 前者表示本地参数、过期观测或无效时钟；后者表示对端未公布扩展。无需发送不兼容请求。 |

基础 v1 固件支持握手、基础状态、双轮、推杆、STOP 和四类基础遥测。带 `Capability.EXTENDED_CONTROL` 的固件另支持实际配置、带样本时刻的控制反馈以及独立的状态查询应答。基础版无法回传配置限速，SDK 仅检查协议上限 ±300 mm/s，实际固件可进一步拒绝。基础版查询状态时先用带 cookie 的 SYNC 排空更早的广播，避免把串口积压的 RUNNING 当作当前状态。

单次请求默认预算 32 ms，可按实测 UART 和系统调度调整。MaixPy 底层 write 没有独立的硬超时参数，Python 无法抢占被阻塞的驱动。一次 push_cycle 包含两个请求，自动刷新时钟还会增加一次往返。读取 PROFILE、舵机型号和支路 ADC 应放在低频诊断路径。时间对齐是带 RTT、板时漂移和毫秒量化误差的估计；FEEDBACK 给出的时刻为 C 板轮询取得样本的时刻。[线协议与字节定义](protocol.md)

`Capability.IDENTITY` 对应 `board.read_identity()` 和赛前 `board.vision_ready(observed_at_ms=图像时刻, lease_ms=期限)`。用途是字符串 `diagnostic`、`raised`、`rehearsal`、`match`。`identity.profile_sha256`、`identity.source_revision` 以十六进制或 None 表示。场地模式逐帧提供准备证据且需要实体 KEY 短按；架空配置保留无需相机的逐轮启动。只读属性 `board.host_rx_bad_frames` 统计本机串口解码器拒绝的不完整或损坏报文块，与 C 板 DIAG 的接收计数独立。
