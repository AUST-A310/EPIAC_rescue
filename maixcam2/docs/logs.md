# 赛后读日志

在仓库的 `maixcam2/` 目录执行以下命令。工具只需 Python 标准库，可在 Mac 或相机上读取一场训练留下的 JSONL。

```sh
python3 -m rescue_vision.inspect_log runs/bench.jsonl
```

先看 `journal`。正常关闭会写入唯一的末行 `end_log`，`writer_dropped` 是写盘队列已满时丢弃的**事件条数**。空值表示缺少可信收尾。损坏的行号在 `invalid_lines` 中，`rows` 为可解析的事件行数。日志缺行、断电或旧版本缺少字段都会缩小后续指标的样本数。每次运行应单独分析。

| 输出 | 采样口径与读法 |
|---|---|
| `events` | 按名称统计所有可解析事件。发生在决策前的陈旧帧过滤、丢失的相机帧都可能没有对应的决策事件。 |
| `decision_frame_age_ms` | 汇总起步通道及常规决策。每条含有效 `now_ms >= scene.captured_ms` 的决策贡献一个样本。两者均为 Maix 主机单调时间，分别为策略入口时刻和由采集时间及相机延迟校准得到的画面时间估计。P50、P95 按升序第 ceil(分位数 × 样本数) 个值计算。 |
| `acknowledgments.matched_drive_decisions / wheel_commands` | 分母是日志中实际收到成功 ACK 的轮速命令。分子要求在前面出现同 session、同 frame_id、同画面时间的 drive 决策。控制器主动发的零速保持、推杆和 STOP 另有事件。指令超时、拒绝或事件丢失会使该命令没有成功应答记录，不能用此比例估计通信成功率。 |
| `host_call_to_ack_ms` | 每条有效轮速记录取 `received_at_ms − called_ms`。起点是 Python 调用轮速接口前，终点是 SDK 读出并匹配 ACK 时的 Maix 单调时钟。跨度包含本机调度、SDK、可能的时钟同步、两端排队及串口事务。测量线路上的电气延迟需要独立的仪器或端点时间戳。 |
| `feedback_matched_to_command / feedback_with_wheel_action` | 反馈日志最多约 5 Hz。分母要求其最后动作类型为轮速且序号与会话有效。分子要求记录中先前出现同会话同序号的轮速 ACK，且从 ACK 接收到这条反馈接收时间不超过 250 ms。窗口用于避免跨序号回绕误配。中间的零速保持也会更新最后动作序号。 |
| `wheel_feedback` | 左右独立，单位 mm/s。每侧各统计板报请求、板报实测和同一反馈行内的绝对偏差。负数为后退，缺失传感器读数不会充当零。每项的 `n` 是自己的有效样本数。反馈中的 `board_ms` 和 `encoder_ms` 属于 C 板，同一帧中的 `received_at_ms` 属于 Maix。跨设备直接相减没有意义。 |
| `feedback.left_counts / right_counts` | 有符号 32 位左右轮累计计数，物理前进为正。与本行的 `session`、`encoder_ms` 一起用于电脑重建轨迹。无效采集写为 `null`。早期日志缺少这两个字段。见[场地定位台](https://github.com/AUST-A310/EPIAC_rescue/blob/main/tools/field_viewer/README.md)。 |
| `policy_hold_decisions`、`runtime_hold_entries` | 前者计每个策略主动选择 hold 的决策。后者统计调度器写出的原因变化事件，可包括过期、轮速互锁或观测缺失。连续相同保持原因已去重，条数不能换算为停留时长。 |
| `pusher_phases`、`actuator_cycles_finished` | 前者依次列出阶段切换时刻以及最近一次 C 板轴位置与收拢反馈。旧日志无此反馈时显示 null。该采样是本次决策使用的读数，推进新阶段后的实际结果须看后续反馈。`delivery_finished` 只计机构已完成收拢和释力的周期；得分还需后续画面复核。 |
| `pose_lost`、`relocated`、`stop_events` | 分别按丢位原因、修正来源计次，并按文件顺序列出主机 STOP、C 板终止原因和推杆中止。一次中止可能同时留下多条事件。板端终止代码为 1 KEY、2 主机 STOP、3 租期、4 故障、5 比赛时间、6 板端控制周期超时（RUNNING 中相隔超过 30 ms）；保留 `faults` 原始位图供核对。 |

例如图像帧龄 P95 接近配置的 `max_scene_age_ms`，同时 `vision_missing_or_stale` 频繁出现，可以复查曝光延迟标定和板上推理负载。如果每次识别都有新决策，但实际轮速始终为零，再查看 `wheel_interlock`、`pusher_phases` 和 C 板反馈。原始遥测单位、有效位与故障位见[下位机串口规范](https://github.com/AUST-A310/EPIAC_rescue/blob/main/firmware/cboard/docs/protocol.md)。

## 现场访问证据和整场报告

`run_profile` 记录运行模式、来源和相机配置及地面图的摘要，`connected` 带板端配置指纹和固件版本。`prestart` 记录等板上 READY、等推杆回零、等视觉帧或可以按键。机器人开始计时以 C 板进入 RUNNING 为准。记录中的 `now_ms` 为单调时钟，可用于同轮求差。

`rehearsal_visit` 含目标端和己方区域端的观察。程序在实际相机采集进程中暂存有限数量的 RGB 原图，按帧号与曝光时间匹配。阶段切换和访问时异步写出无叠加 PNG，`frame_evidence` 给出落盘结果。把 `round.jsonl` 与旁边的 `round.jsonl.frames/` 一起带回。后台写入来不及、原图被覆盖、拷贝后文件缺失或被修改时，复盘报告会标注原因。报告的配对访问和程序估分均须对照实物录像。

```sh
python3 main.py replay config/rehearse.json runs/round.jsonl --compare
python3 main.py report runs/round.jsonl --output reports/round
# 正式比赛后用现场记录填写 scores.json，例如 {"match-A.jsonl":5,"match-B.jsonl":0}
python3 main.py report runs/match-A.jsonl runs/match-B.jsonl --referee scores.json --output reports/matches
```

`report.md` 列出各轮起跑后时长、停车原因、访问和估分，附原始端点图链接。`rounds.json` 另含分阶段帧号、首绿用时、交付周期及误差统计。最长停轮只使用带独立编码器采样的读数，时间间隙超过 400 ms 时重新计段。完整日志要求有效结束记录且无丢行。实车正式场次从起跑就进入成功率分母，含中断和零分轮；首绿 P95 基于日志完整的成功样本。手填裁判分只进入有实际起跑记录的正式轮次。

带摘要的实车日志在 `replay --compare` 时校验当时部署的配置与地面图。请从同一套相机部署包取这两份文件。去掉 `--compare` 可观察参数调整对旧场景的影响，输出含 `source_files_match`。
