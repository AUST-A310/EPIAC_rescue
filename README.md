# 工创大赛 · 智能救援 / EPIAC Rescue

安徽理工大学计算机科学与工程学院 A310 智能创新实验室的第十届中国大学生工程实践与创新能力大赛智能救援项目。项目已结项。仓库提供大疆 C 板控制、MaixCAM2 视觉策略、双轮编码器里程计及可重复的离线验证。

## 从这里开始

| 想做什么 | 阅读入口 |
| --- | --- |
| 第一次下载，先看轨迹、跑测试或生成回放报告 | [使用与复现](docs/getting-started.md) |
| 看有哪些设计值得学，再找到对应源码和测试 | [架构与学习路线](docs/learning-guide.md) |
| 查项目做到哪一步、哪些需要实车验证 | [项目进度与改进路线](docs/status.md) |
| 找硬件接线、任务策略、训练和日志字段 | [完整文档导航](docs/README.md) |

```sh
git clone https://github.com/AUST-A310/EPIAC_rescue.git
cd EPIAC_rescue
```

下载后用桌面浏览器打开本地 `tools/field_viewer/index.html`，点「演示」，或导入仓库里的[合成编码器记录](tools/field_viewer/examples/synthetic-odometry.jsonl)。可以直接看到一段直线、转向、延迟位姿修正，以及采样中断后的轨迹分段。

## 值得参考的实现

- **由 C 板守住动作边界。** 两板之间传递带会话、序号和截止时间的请求。实体 KEY、状态和反馈决定能否运行，板端独立执行到期停机。[固件与协议](firmware/cboard/README.md)
- **由原始计数重建位姿。** 网页和 SDK 处理计数回绕、重复数据、缺测与会话切换。校正结果和轮式原始轨迹可并排观察。[定位台与实测方法](tools/field_viewer/README.md)
- **让策略与失败都能重放。** 相机把曝光时刻、检测轮廓、位姿和动作依据写入日志。短用例适合分析一次判断，红蓝 180 秒合成演练适合核对完整流程。[策略与回放](maixcam2/docs/strategy.md) · [日志与报告](maixcam2/docs/logs.md)

## 仓库结构

| 目录 | 包含什么 |
| --- | --- |
| [`firmware/cboard/`](firmware/cboard) | STM32F407 固件、板级接口、Python SDK、用途 profile 与主机回归 |
| [`maixcam2/`](maixcam2) | 应用入口、采图、分割、实测配置、训练、策略及回放 |
| [`tools/field_viewer/`](tools/field_viewer) | 浏览器定位台、只读桥接、可导入样例及测试 |
| [`docs/`](docs) | 系统说明、硬件和规则依据、项目进度及验收路线 |
| [`.github/workflows/`](.github/workflows) | 构建、测试、SDK 和相机包分发 |

## 硬件与发布版本

已有证据包括 C 板主机与交叉构建、MaixCAM2 主机回归、编码器定位台、合成演练与历史原线束台架。紧凑线束、舵机位置、真实模型表现和整车成绩需要按实际装车条件验证。 [证据与待验证项](docs/status.md#可复验的结果)

[历史 Releases](https://github.com/AUST-A310/EPIAC_rescue/releases) 对应原线束。使用紧凑线束时，选同一次提交的相机包及对应板端镜像，按引脚、供电和实体 KEY 顺序复核。 [制品选择](docs/getting-started.md#选择固件与相机包) · [紧凑线束手册](firmware/cboard/docs/compact-wiring.md)

## 许可

原创代码和文档使用 [MIT 许可证](LICENSE)。第三方工具、依赖和原始参考资料按各自许可使用。
