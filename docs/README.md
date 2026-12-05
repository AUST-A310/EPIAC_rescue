# 文档导航

先按用途进入文档。代码、构建与实车操作保留各自的入口，部署包随附的相机手册也可独立阅读。

| 想做的事 | 从这里开始 |
| --- | --- |
| 下载后先看轨迹、跑主机测试、复现合成回放 | [使用与复现](getting-started.md) |
| 读代码、移植差速底盘、设计可追溯的联调 | [架构与学习路线](learning-guide.md) |
| 判断已有成果、实车证据及下一步优先级 | [项目进度与改进路线](status.md) |
| 找与当前线束匹配的镜像和制品 | [发布版本与制品](getting-started.md#选择固件与相机包) |

## 模块手册

| 模块 | 入口 | 进一步查阅 |
| --- | --- | --- |
| C 板固件与 Python SDK | [C 板说明](../firmware/cboard/README.md) | [串口协议](../firmware/cboard/docs/protocol.md) · [Maix API](../firmware/cboard/docs/maix-api.md) · [板端 HAL 与针脚](../firmware/cboard/docs/board.md) |
| 执行器、供电和运动参数 | [紧凑线束](../firmware/cboard/docs/compact-wiring.md) · [上板顺序](../firmware/cboard/docs/commissioning.md) | [设备接口](../firmware/cboard/docs/devices.md) · [实测配置表](../firmware/cboard/docs/match-profile.md) |
| MaixCAM2 工程 | [安装与模式](../maixcam2/README.md) · [整车联调](../maixcam2/docs/field-day.md) | [模型采集与部署](../maixcam2/docs/models.md) · [任务策略](../maixcam2/docs/strategy.md) · [日志与报告](../maixcam2/docs/logs.md) |
| 电脑端里程计 | [定位台手册](../tools/field_viewer/README.md) | [本地网页](../tools/field_viewer/index.html) · [合成编码器记录](../tools/field_viewer/examples/synthetic-odometry.jsonl) |

## 设计与历史依据

| 内容 | 阅读目的 |
| --- | --- |
| [赛题与评分](competition/rules.md) | 了解当时用于设计的场地、尺寸和规则版本 |
| [机械](design/mechanical.md) · [配电](design/power.md) | 查设计取舍、预算与待验证工况 |
| [自主运行设计](design/autonomy.md) | 查早期任务假设和选件思路。具体实现以相机策略手册及代码为准 |
| [整车验收计划](validation/acceptance.md) | 借用原 G0–G5 方法、指标定义和试验记录口径 |
| [基线发布说明](validation/release-baseline.md) · [候选发布说明](validation/release-candidate.md) | 查旧线束套件的内容、适用范围及合成回放结果 |

## 仓库目录

| 位置 | 内容 |
| --- | --- |
| [`firmware/cboard/src/`](../firmware/cboard/src) 和 [`board/`](../firmware/cboard/board) | 应用状态、设备逻辑与协议实现，以及 STM32F407 寄存器层 |
| [`firmware/cboard/host/`](../firmware/cboard/host) 和 [`tests/`](../firmware/cboard/tests) | 可独立安装的 C 板 SDK、主机夹具、配置与互操作测试 |
| [`maixcam2/rescue_vision/`](../maixcam2/rescue_vision)、[`config/`](../maixcam2/config) 和 [`training/`](../maixcam2/training) | 相机程序、可填写的配置模板、训练导出及留出集评估 |
| [`maixcam2/examples/replay/`](../maixcam2/examples/replay) 和 [`tests/`](../maixcam2/tests) | 合成场景、任务回放、几何、感知与联动回归 |
| [`tools/field_viewer/`](../tools/field_viewer) | 静态网页、差速里程计、只读桥接、示例和测试 |
| [`tools/stage_release.py`](../tools/stage_release.py) 与 [`.github/workflows/`](../.github/workflows) | 同一提交的离线包生成、主机测试、ARM 构建及历史发布流水线 |
