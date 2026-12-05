# 使用与复现

[文档导航](README.md) · [架构与学习路线](learning-guide.md) · [项目进度](status.md)

## 取得源码并选入口

以下命令以 bash 或 zsh 为例。命令块默认在仓库根目录执行，板端的命令另有标注。

```sh
git clone https://github.com/AUST-A310/EPIAC_rescue.git
cd EPIAC_rescue
git rev-parse --short HEAD
```

| 想做的事 | 需要什么 | 得到什么 |
| --- | --- | --- |
| 看轨迹、导入编码器记录 | 桌面浏览器 | 原始和校正轨迹、会话断点、左右计数 |
| 复现 C 板状态与协议 | C11 编译器、CMake 3.20+、Python 3.10+ | CTest 报告和模拟寄存器验证 |
| 回放策略 | Python 3.10+ | 128 帧短用例、红蓝各一轮合成演练及其报告 |
| 运行完整视觉回归 | Python 3.10+、主机依赖与配套 C 板 SDK | 视觉、标定、数据分组、任务与运行时测试 |
| 生成镜像或部署到板 | Arm GNU Toolchain、与目标接线匹配的配置 | ELF、HEX、BIN、相机 ZIP 和校验记录 |

## 1. 离线看轨迹

用浏览器打开仓库里的本地文件 **`tools/field_viewer/index.html`**，同目录的 JS、CSS 一起保留。如果使用本地 HTTP 服务，可在根目录执行下列命令，并在浏览器访问 `http://127.0.0.1:8000/`。

```sh
python3 -m http.server 8000 --bind 127.0.0.1 --directory tools/field_viewer
```

1. 点「演示」，拖动时间轴，先观察等轮速直线和左右计数不等时的转弯。
2. 点「导入记录」，选择 [合成编码器记录](../tools/field_viewer/examples/synthetic-odometry.jsonl)。它自带起点、轮径、轮距和每圈计数。前两段同向滚动合计一圈，按 65 mm 轮径换算约 0.204 m。
3. 查看纯轮式轨迹与校正轨迹。样例的位姿观测在 1,400 ms 样本之后到达，观测时刻为 1,300 ms。之后的 550 ms 采样间隔会断开轨迹，定位台提示重新确认起点。
4. 点「导出本轮记录」，在副本中改轮距或左右轮径后重新导入，同一段计数可以用不同标定对照。设备接入和现场标定见[定位台手册](../tools/field_viewer/README.md)。

Node.js 18+ 可检验里程计。桥接测试用 Python 标准库。

```sh
node --test tools/field_viewer/test_odometry.js
(cd tools/field_viewer && python3 -m unittest test_bridge)
```

如要验证桥接的数据入口，在一个终端运行下列第一行，在另一个终端读取帧。静态样例读完后，`state` 为 `ended`，`rows` 仍保留已解析采样，`bad_lines` 为 0。桥接仅监听本机回环地址。

```sh
python3 tools/field_viewer/bridge.py < tools/field_viewer/examples/synthetic-odometry.jsonl
curl -fsS 'http://127.0.0.1:8765/api/frames?after=0'
```

## 2. 运行 C 板主机回归

```sh
python3 --version
cmake -S firmware/cboard -B build/cboard-host -DCMAKE_BUILD_TYPE=Debug \
  -DPython3_EXECUTABLE="$(command -v python3)"
cmake --build build/cboard-host --parallel
ctest --test-dir build/cboard-host --output-on-failure
```

CTest 有 9 项，包含帧编解码、控制与设备、状态机、Python 协议及 SDK 互操作，还有四组模拟寄存器检查。编译使用主机 C 编译器。查 ARM 目标镜像见[固件手册](../firmware/cboard/README.md#构建)。

## 3. 回放短用例并生成整轮报告

生成器会创建新目录。同一次运行的配置、地面图与 JSONL 一并保留，便于重放比较。

```sh
scratch="$(mktemp -d)"
(
  cd maixcam2
  python3 examples/replay/generate.py "$scratch/short"
  python3 main.py replay "$scratch/short/replay.json" "$scratch/short/events.jsonl" --compare

  for team in red blue; do
    trial="$scratch/$team"
    python3 examples/replay/rehearse.py "$trial" --team "$team"
    python3 main.py replay "$trial/rehearse.json" "$trial/events.jsonl" --compare
    python3 main.py report "$trial/events.jsonl" --output "$trial/report"
  done
)
printf '%s\n' "$scratch"
```

短用例有 128 个决策帧，其中 8 个带预置期望意图。长回放每方 4,500 个决策，预期 `changed_decisions=0`、`dropped=0`、`visits=3`、`score=0`。报告目录含 `report.md` 和 `rounds.json`。访问表示无接触演练的双端步骤完成，这组输入由程序生成。实车报告还应带回与 JSONL 同级的 `<日志名>.frames/` 和原始配置。[日志字段](../maixcam2/docs/logs.md) · [回放原理](learning-guide.md#把一次失败变成可回放的输入)

## 4. 安装主机视觉依赖并运行完整回归

从仓库根目录创建虚拟环境。这里的依赖与 MaixCAM2 工作流一致，训练另有[独立依赖](../maixcam2/training/requirements.txt)。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r maixcam2/requirements-host.txt ./firmware/cboard
(cd maixcam2 && python -m unittest discover -s tests -v)
```

安装 firmware 目录会提供导入名 `rescue_cboard`。它与这个 checkout 的消息格式和能力字段配套。视觉回归包含分割轮廓、时效、配置校验、留出集核对和 C/Python 联动，现场图像质量和时延按[相机手册](../maixcam2/docs/field-day.md)另行记录。

## 5. 构建并核对分发包

先在电脑生成或下载相机包。ZIP 会解压出完整应用目录，内含匹配的 SDK、MIT 许可证和文件摘要。

```sh
package_dir="$(mktemp -d)"
python3 maixcam2/bundle.py "$package_dir/rescue-maixcam2.zip"
python3 -m zipfile -e "$package_dir/rescue-maixcam2.zip" "$package_dir"
(
  cd "$package_dir/rescue-maixcam2"
  python3 -m rescue_vision.package_check
  python3 -S main.py --help
)
```

`package_check` 的 `mismatches` 应为空。默认包提供颜色观察与离线功能。用自己编译的 AX 模型生成预览包时，可选 `--observe-model`。有场地测量、模型和板端清单后，用 `prepare-field` 和 `bundle.py --field` 生成带绑定配置的完整包。[场地配置与部署](../maixcam2/docs/field-day.md#4-把实测值装进同一套双板配置)

### 选择固件与相机包

| 用途 | 配置或下载入口 | 核对点 |
| --- | --- | --- |
| 断动力通信诊断 | 默认配置，或历史 Release 内的 `diagnostic.hex` | 排除端口和协议问题，读回 `PROFILE`、`STATUS` 与 `FEEDBACK` |
| 原线束架空轮检 | `tb6612_raised.h`，或两个历史发布内的同名镜像 | 使用原线束的引脚表，车轮架空并在板端操作 KEY |
| 紧凑线束架空轮检 | `tb6612_compact_raised.h`，或同一次 C 板工作流的 `cboard-tb6612-compact` | 核对三个迁移方向脚、轮向和停机 |
| 紧凑线束舵机点测 | `tb6612_compact_servo.h`，或上述制品内的第二份镜像 | 独立舵机供电，断开轮驱动力，拆连杆后核对脉宽和实际行程 |
| 现场无接触演练或正式转运 | 按实际测量生成板端 `rehearsal` 或 `match` 配置 | 用生成清单核对板端 `profile_sha256`、用途与相机配置 |

长期参考使用[历史 Releases](https://github.com/AUST-A310/EPIAC_rescue/releases)。原线束基线对应 `8272a4d`，旧候选包对应 `6069381`。紧凑线束可以回看同一提交 `1727eaa` 的 [C 板工作流](https://github.com/AUST-A310/EPIAC_rescue/actions/runs/46441022823)和 [MaixCAM2 工作流](https://github.com/AUST-A310/EPIAC_rescue/actions/runs/46441022915)。Actions 制品有保留期，过期后可在指定提交本地构建。 [GitHub 制品下载说明](https://docs.github.com/en/actions/how-tos/manage-workflow-runs/download-workflow-artifacts)

如果电脑已经安装含 newlib 的 Arm GNU Toolchain，并且 `arm-none-eabi-gcc`、`arm-none-eabi-objcopy` 与 CMake 都在 `PATH`，可从同一次 checkout 生成一套验证包。以下命令生成本地文件，首次上电和烧录前按[现场顺序](../firmware/cboard/docs/commissioning.md)核对硬件。

```sh
kit="$(mktemp -d)/rescue-field-kit"
python3 tools/stage_release.py "$PWD" "$kit"
(cd "$kit" && shasum -a 256 -c SHA256SUMS)
```

Linux 上也可以用 `sha256sum -c SHA256SUMS`。保留 `manifest.json`、实际烧录的 HEX 与同一镜像的 ELF。工具链下载按主机架构选择 bare-metal `arm-none-eabi` 版本。 [Arm GNU Toolchain 官方入口](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)

## 6. 连接实物时按顺序使用

1. 核对[紧凑接线和供电](../firmware/cboard/docs/compact-wiring.md)与选用的镜像，先断开动力验证 `probe` 或 `doctor`。两者适合赛前诊断，建立会话的操作应留在开跑前。
2. 固定车架并使驱动轮离地，对照[整车联调](../maixcam2/docs/field-day.md)记录四种轮向、编码器符号、另一侧串动及 KEY 停车。舵机中位用专用镜像点测。
3. 实测轮径、轮距、刹停距离、曝光滞后、视野与地面投影残差，再生成板端与相机的绑定配置。
4. 用固定道具做无接触演练，留存双端影像证据。反馈推杆的原点、行程、到位、断链处置和放行条件单独验收，之后才进入正式转运。
5. 运行中的应用独占板端串口。电脑上可导入日志，或通过定位台的 `--journal` 旁路观察。直接运行 `probe` 或编码器轮询会建立另一个会话。

## 常见卡点

| 现象 | 先确认 |
| --- | --- |
| GitHub 上点 HTML 看到代码 | 从 clone 的本地打开文件，或启动上面的本机 HTTP 服务 |
| `ModuleNotFoundError: rescue_cboard` | 主机测试在当前虚拟环境安装本检出的 SDK，板端把解压后的整个应用目录一并部署 |
| `replay --compare` 报配置或尺寸不符 | 恢复该轮输出的原配置、地面图及输入尺寸，同时确认传入的是有 `decision` 的 JSONL |
| 定位台提示旧日志缺少计数 | 使用含 `session`、`encoder_ms` 和两侧累计计数的日志，速度字段适合看趋势 |
| 主机测试通过但板端无法驱动 | 检查实际端口、接线 profile、实体 KEY、IMU 校零和动力路径，按实车步骤保留证据 |
