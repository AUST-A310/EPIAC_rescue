# 从第一次接线到一轮 180 秒演练

本手册记录装车后的实地联调流程。无接触演练固定场上物块，车在首绿外停稳观察，再空车到己方物资区外停稳观察。完成两个端点才记一次访问。后续黑件对应物资区，伤员对应医疗区。安装并验收反馈推杆后，可用同一套视觉和底盘接口试验正式转运。 [已验证和待补证据](https://github.com/AUST-A310/EPIAC_rescue/blob/main/docs/status.md)

| 当天要得到的证据 | 使用位置 | 通过后保留 |
| --- | --- | --- |
| 看见原图、会话中两板能互读 | 相机，动力断开 | 采集场次及双板诊断 JSON |
| 四种轮向与编码器一致 | 相机，轮胎稳固架空 | 四次读数、停车原因和人工看到的物理轮向 |
| 地面坐标、速度、时延可信 | 本车、实场、Mac | 底盘测量表、安装编号、独立测点残差、现场配置 |
| 实例模型在相机上可用 | Mac 训练；相机运行 AX | 三个部署文件、留出场次的逐实例报告和板端时效 |
| 完成一次无接触任务 | 标准场地、固定道具 | 完整日志、原始关键帧、外部录像、回放报告 |
| 完成真实得分交付 | 安装且验收前部推杆后 | 完整入区、收回后留在区内的证据和裁判分 |

## 1. 接线、采图和采样

使用紧凑线束或安装 SPT5425LV 时，从[整车针脚、供电与上电顺序](https://github.com/AUST-A310/EPIAC_rescue/blob/main/firmware/cboard/docs/compact-wiring.md)开始。四针 UART2 分给 AIN2 和舵机，MaixCAM2 走三针 UART1。舵机中位和架空轮检分别使用对应镜像。

从对应版本下载 `rescue-maixcam2.zip`，将解压后的整个目录传到相机。换紧凑线束用同一次提交的相机包和 C 板制品。在相机目录执行下面的命令。校验能发现漏传、传错和文件损坏。每个输出使用新路径。C 板固件按用途选取，第一次上电用 `diagnostic.hex`。覆盖旧镜像前保留原始 Flash 备份，烧录后用下载器做读回验证。串口使用 3.3 V、115200 8N1，两板各自供电。Maix A21/TX → C 板外壳 UART1 的 3 脚 RX，A22/RX ← 2 脚 TX，GND ↔ 1 脚。此接口对应 STM32 USART6。[固件接线与测点](https://github.com/AUST-A310/EPIAC_rescue/blob/main/firmware/cboard/docs/board.md) · [MaixCAM2 官方 UART 引脚表](https://wiki.sipeed.com/maixpy/doc/en/peripheral/uart.html)

```sh
python3 -m rescue_vision.package_check
python3 main.py doctor config/bench.json --only camera --samples 40 --report runs/01-camera.json
python3 main.py doctor config/bench.json --only uart --samples 40 --report runs/02-uart.json
python3 main.py doctor config/bench.json --report runs/03-both.json
python3 main.py capture config/bench.json sessions/day1-red-a --count 250 --interval-ms 250 --display
```

先看相机报告的样本数、读取/推理时间、帧龄 P95 和最大值，再看串口报告的模式、固件提交、配置指纹、编码器、同步 RTT、板端错误和主机坏帧增量。只接相机也可直接采图。采到原图、UART 连通与“视觉时效可驱动”是三个独立结果。默认的 `camera_lag_ms` 留空，测定后写进本车配置；运行实际 AX 模型时再采一次双板报告，检查 `combined_motion_timing_ok`。每个硬件端口同一时间只运行一个程序。

镜头安装固定后给它一个 `mount_id`，用同一分辨率、曝光和白平衡设置拍多个场次。红蓝方、两种区域、另一台车、相邻物件、危险品贴边、减速带、反光、空场及镜头前端遮挡都应入镜。单一颜色阈值可以先查接地边；整场导航还需要识别十个类别，特别是可通行地面和四个半区。

## 2. 四次架空轮检和实测车身

断开 TB6612 动力。紧凑线束刷同一提交的 `tb6612_compact_raised.hex` 并读回核对，执行如下命令。使用原线束的车选 `tb6612_raised.hex`，将参数改成 `--wiring legacy`。固定底盘使两驱动轮完全离地，再接驱动电源。运行命令后按提示在 READY 时短按并松开 C 板 KEY。

```sh
python3 main.py bench-wheels --wiring compact --case all --speed-mm-s 50 --pulse-ms 160 --log runs/04-wheel.jsonl
```

按提示从车尾面向车头看，分别记录轮胎顶面朝车头或车尾。每次仅一轮获得非零指令；工具同步检查主动通道符号、另一轮在整个过程中的最大串动和停车回读。物理左轮是 B/E2/TIM8，右轮是 A/E1/TIM1。方向不符时保存该次日志，回查线束和编码器极性。结束本轮后，下一次独立发车需要板端复位和重新握手。用绿色物块检查架空视觉对中时，先把实测输入延迟填进 bench 配置副本，再执行 `align`。[上板与闭环标定](https://github.com/AUST-A310/EPIAC_rescue/blob/main/firmware/cboard/docs/commissioning.md)

| 现场填写项 | 量法与单位 |
| --- | --- |
| 有效轮周和每圈计数 | 左右轮分别量。按带载状态推行多个整圈，以总距离 mm、计数增量除以圈数。当前轮径 65 mm、轮距 190 mm 为起始值。56000 计数/圈可用来发现数量级错误。 |
| 有效轮距、速度和净距 | 用已知转角与两轮轮程差复核轮距 m。用实际电池、地面及载荷试启停，测低速起动、直线偏差、刹停距离、低电量表现。以实测结果定 PI、前馈、加速度、PWM 限值和低进展检测窗口。 |
| 水平姿态、图像输入滞后 | 底盘在场地水平静置，记录 FEEDBACK 三轴 mg。用同步闪灯和独立时间对照测图像输入延迟，保守取整到 ms。旋转支架后重新标定。 |
| 车体和区域 | 以轮轴中点为车体原点，量含导片、轮胎、线束的最远外伸及车头接触距离。用同一场地坐标量四个半区的坡脚中点、向内方向 rad、净宽、深度、坡段长 m。 |
| 起点与搜索 | 每个实际起点分别量轴心 `[x,y,yaw]`，填至少一个可达搜索点。量三条起始减速带上的全车通道、越带长度及允许姿态。先单独过带验收，再用于整场。 |

## 3. 在 Mac 训练并编译 MaixCAM2 模型

首次按[模型手册](models.md#训练导出和部署)准备 Python 3.12、训练环境和 Pulsar2。沿用其中设定的 `py` 作为训练解释器，并确保目标 Lima 或 Docker 容器可启动编译器。在源码仓库内执行下列命令。工作目录示例用 `mktemp` 创建，长期保存测量时可改成自己的目录。

```sh
REPO_ROOT="$(git rev-parse --show-toplevel)"
cd "$REPO_ROOT/maixcam2"
FIELD="$(mktemp -d)"
RESCUE_PY="$py"
"$RESCUE_PY" training/mac_pipeline.py doctor --runtime auto
```

把板上各场次放到 `$FIELD/sessions/<场次>/images/`，在相邻的 `labels/` 放同名 YOLO 实例多边形。按整场分 train、val、test 三组并写成 `$FIELD/split.json`。量化至少需要 20 张训练组原图；这只决定标定工具能否运行。模型质量用独立留出场次判定。

```sh
"$RESCUE_PY" training/dataset.py "$FIELD/sessions" "$FIELD/split.json" "$FIELD/prepared"
"$RESCUE_PY" training/mac_pipeline.py all "$FIELD/prepared/dataset.yaml" "$FIELD/train-01" --epochs 100 --runtime auto
```

训练结束后可先生成专用观察包，直接查看真实 NPU 输出与推理延时。MaixVision 运行这个包的整个项目即可预览所带的模型。默认原图尺寸为 384×288，其他训练尺寸通过 `--input-size 宽 高` 指定。

```sh
# Mac
"$RESCUE_PY" bundle.py "$FIELD/observe-kit.zip" --observe-model "$FIELD/train-01/ax-job/deploy/rescue.mud"
# 将解压目录传到相机后
python3 main.py observe config/observe.json runs/ax-preview --count 100 --save-overlays --display
python3 main.py doctor config/observe.json --only camera --report runs/ax-camera.json
```

取 `$FIELD/train-01/ax-job/deploy/rescue.mud` 及同目录两份 AXMODEL。在板上用相同留出图检查每类实例和区域掩膜，再用真实相机 `observe` 看动态帧龄。优先查危险品漏检、两个绿块粘连、半区判反、坡脚和物块边缘被判作自由地面。按类对照 PT/INT8 的命令、标注顺序、编译恢复和仅观察的 CPU 路径见[模型手册](models.md)。

## 4. 把实测值装进同一套双板配置

选一张最终安装姿态下的原图，记为 `$FIELD/original.jpg`。点选工具在 Mac 浏览器本地运行。拟合点至少四个且不共线，覆盖真实工作区外围；另在推口、中央摆阵、区入口各量独立点。把网页下载的 `ground-points.json` 放到 `$FIELD/`。检查叠加图上的点序号与残差，特别是入口误差是否已经吃掉过沿余量。

```sh
"$RESCUE_PY" main.py ground-pick "$FIELD/original.jpg" "$FIELD/survey.html"
open "$FIELD/survey.html"
"$RESCUE_PY" main.py calibrate "$FIELD/ground-points.json" "$FIELD/ground.json" \
  --image "$FIELD/original.jpg" --report-dir "$FIELD/ground-review"
```

先生成只含轮驱的板端表单，填好第 2 步实测值再编译。电脑的 `PATH` 需能找到 CMake 和含 newlib 的 Arm GNU Toolchain。测量表和生成的镜像留在工作目录。 [构建与制品指南](https://github.com/AUST-A310/EPIAC_rescue/blob/main/docs/getting-started.md#5-构建并核对分发包)

```sh
CBOARD="$REPO_ROOT/firmware/cboard"
"$RESCUE_PY" "$CBOARD/tools/match_profile.py" template --mode rehearsal --wiring compact > "$FIELD/wheels.json"
# 填好 wheels.json 后执行
"$RESCUE_PY" "$CBOARD/tools/match_profile.py" build "$FIELD/wheels.json" "$FIELD/wheels.h" \
  --mode rehearsal --manifest "$FIELD/wheels-manifest.json"
cmake -S "$CBOARD" -B "$FIELD/arm-rehearsal" -DCMAKE_TOOLCHAIN_FILE="$CBOARD/cmake/arm-gcc.cmake" \
  -DCMAKE_BUILD_TYPE=Release -DRESCUE_PROFILE="$FIELD/wheels.h"
cmake --build "$FIELD/arm-rehearsal"
```

在连接下载器前准备 pyOCD 和匹配的 STM32F4 CMSIS-Pack，将 `PACK` 设为该文件的绝对路径。用新建的备份目录双读 1 MiB 用户 Flash 并比对。烧录阶段保持 VM 断开、C 板单独供电。示例中构建目录来自同一套 HEX/BIN，pyOCD 的 compare 会读目标 Flash 并逐字节比较。切换 diagnostic 或 raised 时，将命令中的文件名换为同次发布的一对文件。

```sh
(
  set -e
  : "${PACK:?请先把 PACK 设为 STM32F4 CMSIS-Pack 的绝对路径}"
  test -f "$PACK"
  pyocd list --no-config
  mkdir "$FIELD/before-rehearsal"
  cd "$FIELD/before-rehearsal"
  pyocd commander --no-config --pack "$PACK" -t stm32f407ighx -f 1000000 \
    -c "halt" -c "savemem 0x08000000 0x100000 first.bin" -c "savemem 0x08000000 0x100000 second.bin"
  cmp first.bin second.bin
  test "$(wc -c < first.bin)" -eq 1048576
)
```

确认备份核对通过、仅连接本车探头且已断开动力后，再执行烧录。检查读回比较结果并保留记录。

```sh
(
  set -e
  cmp "$FIELD/before-rehearsal/first.bin" "$FIELD/before-rehearsal/second.bin"
  test "$(wc -c < "$FIELD/before-rehearsal/first.bin")" -eq 1048576
  cd "$FIELD/arm-rehearsal"
  pyocd load --no-config --pack "$PACK" -t stm32f407ighx -f 1000000 -e sector rescue.hex
  pyocd commander --no-config --pack "$PACK" -t stm32f407ighx -f 1000000 \
    -c "halt" -c "compare 0x08000000 rescue.bin" -c "reset"
)
```

保持动力断开，用 `doctor` 读板上 `mode=rehearsal` 及 `profile_sha256` 与清单核对。复制 `config/rehearse.template.json` 为 `$FIELD/measurements.json`，填写第 2 步的场地测量、同一安装编号、延迟、队色、起点和搜索点。净距应覆盖实测制动、定位、投影误差和余量。完整场地把 `start_lane` 的所有实测项填入；平地单项调试可以保留空值。两种工况在记录中写明。[起点各字段](../README.md) · [场地策略与重定位](strategy.md)

```sh
"$RESCUE_PY" main.py prepare-field "$FIELD/measurements.json" --ground "$FIELD/ground.json" \
  --board "$FIELD/wheels-manifest.json" --model "$FIELD/train-01/ax-job/deploy/rescue.mud" \
  --output "$FIELD/config/rehearse.json"
"$RESCUE_PY" main.py check-profile "$FIELD/config/rehearse.json"
"$RESCUE_PY" bundle.py "$FIELD/rehearsal-kit.zip" --field "$FIELD/config/rehearse.json"
```

要在没有网络的现场部署，把本车配置、镜头测量、固件 HEX、清单与队色起点对应保存。把新 ZIP 解压后的整个目录传到相机。此包内含该模型的两个 AX 文件、地面图、相机配置和匹配的 SDK。相机上跑 `python3 -m rescue_vision.package_check`，再跑 `python3 main.py check-profile config/rehearse.json`。前者按文件校验摘要，后者验证字段、场地边界、模型描述和投影。任何镜头移动、模型更换、控制系数或起点改变，都要按受影响的步骤重新出包。

## 5. 起跑、复盘和升级到正式转运

1. 固定标准物件，标记初始轮廓，用俯拍记录净距与位移。车放在与实测配置一致的起点，确保车体扫过的盲侧有净空。用已部署的 AX 配置再跑 `doctor`，观察真实整条链路的帧龄与串口 RTT。准备好时启动 `rehearse`；根据终端状态等待 IMU 与新鲜识别，READY 后短按、松开 C 板 KEY。
2. 看首绿是否在车头外停稳确认、随后是否空车到己方物资半区外。后续黑件和伤员分别到对应半区。每次同时检查实物未移、无机构动作、日志有双端访问证据。车未获得可信通路时会停轮；查日志中第一条持续的 hold 及对应帧，修正标注、视野、路点或测量再跑。
3. 运行 180 秒或记录真实提前终止原因，再将 **JSONL 与同级的 `<日志名>.frames/` 目录**一起带回 Mac。报告按帧号、采集时刻和 SHA-256 匹配原图，缺帧会给出原因。比较 `replay` 的决策、逐轮统计和外部录像。演练访问数用于导航验收，得分列应为 0。正式比赛的 15 秒停运、错区和终局等规则仍以裁判为准。

```sh
# 相机应用目录
python3 main.py doctor config/rehearse.json --report runs/05-field-timing.json
python3 main.py rehearse config/rehearse.json --log runs/red-a.jsonl
python3 main.py replay config/rehearse.json runs/red-a.jsonl --compare
python3 main.py report runs/red-a.jsonl --output runs/red-a-report
```

安装反馈推杆后，按板端 `match` 表单测行程、原点、扭矩释放、堵转及超时，按 `match.template.json` 填接触几何、实际推程和动作限时。用相同 `prepare-field` 和 `bundle.py --field` 换入这套实测数据，刷对应的 match 固件。READY 长按 KEY 至少 2 秒后松开进入 SETUP；回零、释力后返回 READY，短按释放正式起跑。检查首件单绿完全进入己方物资区，再验证黑件与伤员。用 `python3 main.py match config/match.json --log runs/match-01.jsonl` 启动；`report --referee scores.json` 可传入按日志文件名登记的真实裁判分。单件和图 6 完整密排分别统计。[反馈推杆和本地 KEY 操作](https://github.com/AUST-A310/EPIAC_rescue/blob/main/firmware/cboard/docs/commissioning.md) · [评分和终局条件](https://github.com/AUST-A310/EPIAC_rescue/blob/main/docs/competition/rules.md)

电脑上可以先复核两种模式的决策链。在解压目录用新的输出路径执行下例；合成输出以 synthetic 标记，便于和实物轮次分别统计。

```sh
python3 examples/replay/generate.py /tmp/rescue-match-example
python3 main.py replay /tmp/rescue-match-example/replay.json /tmp/rescue-match-example/events.jsonl --compare
python3 examples/replay/rehearse.py /tmp/rescue-field-example --team blue
python3 main.py replay /tmp/rescue-field-example/rehearse.json /tmp/rescue-field-example/events.jsonl --compare
```
