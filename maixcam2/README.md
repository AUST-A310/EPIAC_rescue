# MaixCAM2 智能救援上位机

相机负责分割、估计场地位姿、生成任务意图和确认落区。大疆 C 板负责轮速闭环、执行器位置与原点、命令超时和实体 KEY。运行时把相机的采集时刻与 C 板采样对齐，用新鲜证据生成短时动作请求。先用[电脑离线回放](https://github.com/AUST-A310/EPIAC_rescue/blob/main/docs/getting-started.md#3-回放短用例并生成整轮报告)了解输入输出，再按[整车联调手册](docs/field-day.md)分阶段验证接线、实地测量、帧龄与控制。 [当前证据](https://github.com/AUST-A310/EPIAC_rescue/blob/main/docs/status.md)

## 安装到相机

在电脑仓库根目录执行下列命令，可生成包含相机 App、配置、文档和匹配版 C 板 SDK 的离线包。也可下载 GitHub Actions 制品 `rescue-maixcam2`，解开制品外层后取得同名应用 ZIP。把应用 ZIP 解压后的整个 `rescue-maixcam2/` 目录传到 MaixCAM2 4GB，保留子目录。[GitHub 构建与下载](https://github.com/AUST-A310/EPIAC_rescue/actions/workflows/maixcam2.yml)

```sh
python3 maixcam2/bundle.py maixcam2/dist/rescue-maixcam2.zip
```

以下命令在相机应用目录内执行。使用 MaixCAM2 的 MaixPy 系统 Python（需 Python ≥3.10）。先确认板上模块，再执行默认入口。MaixVision 运行整个应用目录的 `main.py` 也会读取 `launch.json`，默认只预览并记录颜色分割。在 MaixVision 选择“打开文件夹/项目”，打开整个解压目录并点击“运行项目”。第一次接线时保持默认配置。[MaixVision 多文件项目](https://wiki.sipeed.com/maixpy/doc/en/basic/maixvision.html)

```sh
python3 -c "from maix import app, camera, image, display, nn, uart; import cv2, numpy, rescue_cboard"
python3 main.py --help
python3 main.py
```

## 初次底盘与相机联调

| 顺序 | 操作 | 通过条件 |
| --- | --- | --- |
| 1 · 接线 | 两板断电接线。Maix A21/TX → C 板外壳 UART1 的 3 脚 RX，A22/RX ← 2 脚 TX，GND ↔ 1 脚。两板使用各自合适的电源，三针座只接信号和地。 | Maix 打开 UART4 `/dev/ttyS4`，115200 8N1；C 板此插座对应 USART6。 |
| 2 · 握手 | TB6612 的 VM 保持断开。C 板运行本仓库二进制协议固件，接通 C 板和相机电源，执行下面的 `probe`。 | 收到 WELCOME、STATUS，并在扩展控制协议下读到 PROFILE、FEEDBACK。旧工程的串口文本或独立台架固件需先换为仓库配套镜像。 |
| 3 · 采图 | 在镜头最终安装位置放真实绿块。分别采近处、远处、强反光和空场图。 | 原图及帧号写入新目录，画面能分辨绿块接地边。 |
| 4 · 调色 | 从原图中选绿块内部 ROI，计算 LAB 范围并写入 `config/bench.json` 的 `vision.lab_thresholds.green`。执行 `observe`。 | 左、中、右放置时，轮廓分别出现在对应位置；移走后消失。示例阈值只作初次观察。 |
| 5 · 架空对准 | 按[线束手册](https://github.com/AUST-A310/EPIAC_rescue/blob/main/firmware/cboard/docs/compact-wiring.md)选对应轮检配置，紧凑线束用 `tb6612_compact_raised.h`，量左右轮接地中心之间的距离。在 bench 配置副本中填写实测相机输入延迟。固定车身、两轮悬空，接通驱动电源，启动 `align`。C 板 READY 后短按并松开实体 KEY。 | 绿块在右时给向右原地转向，在左时反向；居中、丢失或同时出现两块时归零。首次观察至少三帧。再按 KEY 终止本轮。 |

```sh
python3 main.py probe
python3 main.py capture config/bench.json sessions/day1-green --count 100 --interval-ms 250 --display
python3 main.py observe config/bench.json runs/green-check --count 150 --save-overlays --display
# 将实测轮距作为参数值，例如在终端输入 TRACK_MM=实测毫米数 后执行
# config/bench-measured.json 为填入实测 camera_lag_ms 的本车副本
python3 main.py align config/bench-measured.json --track-mm "$TRACK_MM" --log runs/align-01.jsonl
```

`probe` 适用于赛前调试。它会建立新会话，运行中不要同时打开第二个进程占用串口。采图、调色和预览可以在相机单独供电时做。若握手成功但不能启动，先读 PROFILE 的运动许可，再看 STATUS 的准备状态、故障位和 IMU 静止校零。GitHub 的 C 板工作流提供 `cboard-tb6612-raised` 架空固件制品和校验和。驱动使能、方向和实轮停车距离在架空试验后单独确认。[相机采集与调色命令](docs/models.md) · [C 板镜像、接线与联调](https://github.com/AUST-A310/EPIAC_rescue/tree/main/firmware/cboard)

## 从训练到比赛

1. 采集多个完整场次，用十类实例多边形标注物资、危险品、两方目标半区、对手与可通行地面。分开训练、验证、最终测试场次。三根出发减速带在证实可通行的部位也要标注；地面遮挡处留空。训练从 YOLO11n-seg 结构随机初始化。选定权重后，按五输出 ONNX → Pulsar2 AX620E → 两个 AXMODEL + 一个 MUD 的顺序部署。[标注表、训练和转换命令](docs/models.md)
2. 将实测图像点填入 `config/ground-points.template.json` 的副本，固定图像宽高。每行是 `[u_px,v_px,前向米,左向米]`，原点为两轮轴线中点的地面投影。使用至少 4 个不共线拟合点和 2 个独立检查点，覆盖要使用的地面。部署新配置时还要分别量推口、中央和入口的独立检查点，按整车联调手册关联相机安装编号。
3. 复制 `config/match.template.json` 为 `config/match.json`。填队色、抽签起始位姿 `[场地x米,y米,朝向弧度]`、四个半区的沿口、搜索点、车体扫掠半径、接触距离、可达推程、轮距、推送行程千分比及分阶段超时。由 prepare-field 绑定对应板端用途和测量清单指纹。实际相机延迟、水平放置的三轴重力读数必须测量，将投影误差限与本车过沿余量对照。应用先校验配置，再打开 UART。场地字段及可选地标定位见策略文档。[比赛策略与坐标](docs/strategy.md)
4. 在实测起点需要过三根减速带时配置下文的 `start_lane`。安装推杆后测实际舵机型号、行程、原点和位置反馈，生成并构建专用 C 板配置。正式任务使用同一套 Python 接口，先停轮，再回零、推出、回收和释力，最后由图像复核目标是否完整越沿、稳定留在己方正确半区。[C 板实测配置生成器](https://github.com/AUST-A310/EPIAC_rescue/blob/main/firmware/cboard/docs/match-profile.md)
5. 先用无动力预览核对 AX 模型输出并测试过期图像和遮挡场景，再从单件转运进入完整摆阵。启动 `match`，按 C 板说明在 READY 长按 KEY ≥2 s 后释放，完成 SETUP 回零；返回 READY 后短按释放开始计时。每轮使用新的日志路径。

```sh
python3 main.py calibrate config/my-ground-points.json config/ground.json
python3 main.py check-profile config/match.json
python3 main.py observe config/match.json runs/model-check --save-overlays --display --count 150
python3 main.py match config/match.json --log runs/match-01.jsonl
python3 main.py replay config/match.json runs/match-01.jsonl --compare
```

### 起点减速带

`start_lane` 为可选对象。台架与从普通平地单项起跑可保留 `null`。完整赛场应测定这段数据。以实际抽签姿态、最终镜头和带载胎径在三带上实测。触地后不需要切换操作员模式。

| 字段 | 实测含义 |
| --- | --- |
| `length_m`、`speed_m_s`、`timeout_ms` | 从起跑轴心到全车越过最后一根带且恢复平地的距离、可稳定越带的低速及整段最长时间。 |
| `corridor_uv` | 原图归一化 `[左,上,右,下]`。向前短周期扫掠到的车体通道在测得俯仰范围内均须可见。逐帧检查占据和地面掩膜。 |
| `max_tilt_deg`、`exit_tilt_deg` | 减速带上允许的倾斜上限、出口重回平地的较小上限。 |
| `max_lateral_m`、`max_heading_deg` | 允许的横向偏离及航向误差。超限、超时、出现物体或丢失地面证据会停轮。 |

跨带时使用轮里程和航向闭环，相机只核对正前方通道。越带后再使用地面单应投影。轮子空转会使编码器高估行程，须在实地用尺和录像验证四个起点及出口条件。

## 查联调记录

每轮保留 JSONL 原始记录。在相机或电脑上运行 `python3 -m rescue_vision.inspect_log runs/align-01.jsonl`，可按帧检查视觉决策年龄、轮速请求与实测、停轮原因及推杆阶段。[日志字段和统计口径](docs/logs.md)

## 程序接口

| 调用 | 输入与输出 | 责任 |
| --- | --- | --- |
| `open_perception(config).read()` | 原始相机图像 → `Scene(frame_id,captured_ms,width,height,detections)` | 单缓冲同步推理。每个实例含标签、置信度、原图轮廓、接地轮廓、是否可作精确证据。 |
| `GroundMap(pixel)`、`GroundMap.image(point)` | 像素 ↔ 车体前向、左向米 | 仅在实测覆盖区内投影，用曝光时刻的车体位姿转入场地坐标。 |
| `Mission.step(scene,pose,now_ms,remaining_ms)` | 场地图与新帧 → `Intent` | 返回 `hold`、`drive` 或 `deliver`。速度单位 m/s，逆时针角速度 rad/s。 |
| `VisionWorker`、`run_match(...)` | 独立视觉进程 → UART 唯一持有者 | 核对帧龄、能力、轮锁、物理 KEY 和授权期限。损坏图像、失联与动作反馈超时均有停止路径。 |
| `SingleDelivery.tick(...)` | 行程、短期授权、原点与实测位置 → 动作完成 | 同一动作可续期。动作完成只提交给视觉复核；裁判记分独立于程序估分。 |
| `replay` | 同配置、决策帧、时间、位姿及执行器事件 → 意图和估分 | 输出比对条数与偏差，可定位某次误判来自分割、坐标还是状态转换。 |

仓库自带合成场景，电脑即可运行。八个固定关键帧覆盖搜索、停障、单件推送与完整入区。真实板端的耗时与累计误差须用自己的回放量化。

```sh
# 从仓库 maixcam2/ 或部署包目录运行，输出指向尚未使用的目录。
python3 examples/replay/generate.py /tmp/rescue-replay
python3 main.py replay /tmp/rescue-replay/replay.json /tmp/rescue-replay/events.jsonl --compare
```
