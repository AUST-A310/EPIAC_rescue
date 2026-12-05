# 架构与学习路线

[文档导航](README.md) · [使用与复现](getting-started.md) · [项目进度](status.md)

本项目适合用来学习一个小型移动机器人如何把感知、运动控制和验收记录连在一起。固定机械和场地后，系统仍须处理串口失联、帧滞后、编码器跳变、轮胎打滑和机构到位等独立问题。下面的路线都能在仓库中找到对应实现与验证入口。

## 从曝光到停轮

```mermaid
flowchart LR
    CAM["MaixCAM2 摄像头与检测器"] --> OBS["曝光时间、实例轮廓与接地证据"]
    OBS --> PLAN["MaixCAM2 位姿与任务状态"]
    PLAN -->|"带会话、序号和截止时间的请求"| MCU["C 板控制与安全状态机"]
    KEY["实体 KEY、供电与故障"] --> MCU
    MCU --> MOTOR["轮桥与执行器"]
    MOTOR -->|"编码器及设备反馈"| MCU
    MCU -->|"板端采样、状态与配置指纹"| PLAN
    PLAN --> LOG["决策 JSONL 与原始帧回执"]
    LOG --> VIEW["离线回放、报告、电脑定位台"]
```

| 责任 | 代码入口 | 看完能回答什么 |
| --- | --- | --- |
| 帧的格式与接收边界 | [C 板 `link.c`](../firmware/cboard/src/link.c) · [Python `rescue_link.py`](../firmware/cboard/host/rescue_link.py) | 长度、版本、COBS 与 CRC 如何在动作解析前检查 |
| 实体允许和及时撤销 | [C 板 `app.c`](../firmware/cboard/src/app.c) · [寄存器层 `board.c`](../firmware/cboard/board/board.c) | READY、实体 KEY、会话、动作租期和本地断动力如何协作 |
| 视觉事实和动作请求 | [`perception.py`](../maixcam2/rescue_vision/perception.py) · [`mission.py`](../maixcam2/rescue_vision/mission.py) | 识别结果如何提供可通行、可接触与完整入区的证据 |
| 反馈时钟与执行边界 | [`runtime.py`](../maixcam2/rescue_vision/runtime.py) · [`cboard.py`](../firmware/cboard/host/cboard.py) | 相机帧怎么关联到同一时刻的车体位姿，动作结果怎么与反馈配对 |
| 复盘与移植 | [`replay.py`](../maixcam2/rescue_vision/replay.py) · [`round_report.py`](../maixcam2/rescue_vision/round_report.py) · [`odometry.js`](../tools/field_viewer/odometry.js) | 哪些统计可被独立重算，哪些物理量需要额外证据 |

## 学习路线一 · 把停机留在动作发生的那一侧

从 [`test_app.c`](../firmware/cboard/tests/test_app.c) 的状态与故障测试开始，再对照 [C 板应用](../firmware/cboard/src/app.c) 和 [协议说明](../firmware/cboard/docs/protocol.md)。相机按能接受的新帧与当前状态产生短时请求。C 板独立检查启动许可、会话、动作序号和最迟执行时间。有效的旧帧重发仍保留原时限。板端还有独立输出租期和断链处置。

同样一条 ACK 在不同阶段表达的事实不同。请求被接收后，还要看轮速反馈、位置有效、原点、扭矩及实际到位条件。读 [`SingleDelivery`](../firmware/cboard/host/delivery.py) 和 [互操作测试](../firmware/cboard/tests/test_sdk_end_to_end.py)，对照停轮、回零、伸出、回缩和视觉复核的交接条件。SPT5425LV 的舵机点测只提供 PWM 试验路径，实际中位和行程靠测量。反馈推杆是另一种配置。

**练习。** 跑完 [C 板主机回归](getting-started.md#2-运行-c-板主机回归)，挑一个超时或错误会话的断言，从 Python 发包追到 C 端解析、状态机与输出撤销。移植时保留状态和协议层，先替换 HAL 与本车参数，再按受控上电顺序重复测试。

## 学习路线二 · 用可检查的数据做里程计

看 [Python 差速里程计](../firmware/cboard/host/odometry.py) 和 [网页里程计实现](../tools/field_viewer/odometry.js)。两者均从带时间戳的左右累计计数取增量，用有效轮径和每圈计数换算轮程，再按有效轮距积分圆弧。板端 `encoder_ms` 表示采样时刻。SSH 或 HTTP 到达时刻只反映传输与显示时延。

- **单位要写进接口。** 电控速度用 mm/s，任务和场地图用 m、rad。车体坐标以轴心为原点，x 向前，y 向左。场地坐标的原点、方向和起点需约定。
- **遇到数据断点先保护位姿。** 回绕、重复、跳变、新会话和长时间缺测有各自处理。网页与控制 SDK 的缺测阈值服务不同用途，分别查实现与文档。
- **保留两条轨迹。** 网页中的校正通过带时间戳的绝对位姿更新坐标变换，同时保留原始轨迹，方便量化轮径误差和打滑。可信地标、相机姿态与场地坐标一致性要用独立实测评价。

**练习。** 导入[合成记录](../tools/field_viewer/examples/synthetic-odometry.jsonl)，先改左右轮径，再改有效轮距，比较直线段和转弯段的变化。找到延迟位姿观测进入的位置，以及采集间隔超限的断点。随后看 [JS 测试](../tools/field_viewer/test_odometry.js)，手算一圈和原地转向。

## 学习路线三 · 让视觉输出带上几何与时效

从 [相机检测](../maixcam2/rescue_vision/perception.py) 读 `Scene` 的采集时刻、实例轮廓与接地边，再看 [地面单应](../maixcam2/rescue_vision/geometry.py) 如何把像素换成车体平面上的米。运行时用曝光对应的历史位姿转到场地坐标。车体俯仰、遮挡、光照变化和不同类型的区域会改变可用证据。

- **颜色与实例分割承担不同任务。** LAB 观察适合早期找色、架空对中和复核危险色斑。AX 实例分割用于多物件及区域观察，部署需要专用模型描述和两份 AX 产物。
- **独立场次用来评价泛化。** [数据准备](../maixcam2/training/dataset.py) 按场次划分 train、val、test，检查重复图并保存摘要。[实例评估](../maixcam2/training/evaluate_instances.py) 依照原图与同类 mask 匹配，报告漏检、粘连和把危险品判成通行地面的情况。
- **落区要核对完整足迹。** 对象中心、边界、所属半区与退出后的新帧证据要一致。安全决策遇到未知视野、失去目标或时效超限时，会选等待或停轮。[任务策略](../maixcam2/docs/strategy.md)

**练习。** 用 [短回放](getting-started.md#3-回放短用例并生成整轮报告) 的 `events.jsonl` 找到危险品进入观察范围、单件推行或入区核验的帧。选择一个情况，对照[任务测试](../maixcam2/tests/test_mission.py)检查是哪一条输入改变了 `Intent`。再用[地面点选工具](../maixcam2/assets/ground-editor.html)了解像素点、车体米制坐标和独立测点的关系。

## 把一次失败变成可回放的输入

| 要追的问题 | 先查 | 再查 |
| --- | --- | --- |
| 车辆为什么在本拍停轮 | `decision`、帧龄、意图和停止原因 | 对应的反馈、串口状态、已保存的同帧图像 |
| 命令接收后机构为什么没有到位 | 动作 ACK、会话和命令序号 | 原点、位置、扭矩回读、超时和供电实测 |
| 重放和现场结果为何不同 | 同一轮的 profile、地面图摘要和日志完整性 | 关键帧缺失、外部录像、轮胎打滑、外部触碰 |
| 是否真正获得得分 | 模式、完整入区与退出后的连续证据 | 裁判分及整场条件，单独登记 |

去掉界面和硬件后，`replay` 用记录中的场景、位姿、时刻和反馈重算决定。用 `--compare` 核对已记录的意图；用 `report` 检查首绿、访问、长时间停轮、数据缺口和裁判分登记条件。记录时同时保留配置、日志、同名 `.frames/` 目录和外部录像，后续复盘才能区分输入变化、策略差异和真实机械问题。[日志字段与统计](../maixcam2/docs/logs.md)

## 换到自己的项目

1. 差速底盘先复用数据校验、轮速控制和测试夹具。按自己的轮向、编码器和有效尺寸改板端配置，测量实车停车，再进行带载控制。
2. 换相机后复用采样格式、地面点选和留出点误差检查。重新测镜头、分辨率和曝光时延，用同一物理坐标生成可重复的标定记录。
3. 换赛题后保留两板分工、状态机、日志和回放入口。从规则重写场地、类别和交付条件，然后加一条能稳定重放的新用例。
4. 选一个单次失败，用原始输入、预期与实际输出写成可复现案例，再扩展运行条件。优先补覆盖到实车风险的证据。[待验收项与改进路线](status.md)
