# 工创大赛 · 智能救援

安徽理工大学计算机科学与工程学院 A310 智能创新实验室

2027 年第十届中国大学生工程实践与创新能力大赛 · 智能+工程创新赛道

现车使用 MG513X（12 V、1∶28、500 线 GMR）、65 mm 橡胶轮、190 mm 轮距、TB6612、大疆 C 板与 MaixCAM2 4GB。当前底盘和相机可用于逐轮验证、训练实例分割和标准场地 180 秒无接触演练。正式转运使用居中开放导片与带原点、位置反馈的单轴推杆，目标始终由地面支承。

## 从这里上车

| 任务 | 入口 |
| --- | --- |
| 现车 TB6612、两轮编码器、MaixCAM2 与 SPT5425LV 接线 | [整车接线、针脚和上电顺序](firmware/cboard/docs/compact-wiring.md) |
| 电脑上查看编码器实时位姿和轨迹 | [场地定位 Viewer](tools/field_viewer/README.md) |
| 明天从接线、采图一路做到全场复盘 | [整车联调手册](maixcam2/docs/field-day.md) |
| 下载当前相机包和紧凑线束固件 | [当前构建制品](firmware/cboard/docs/compact-wiring.md#上电顺序) |
| 下载原线束现场包 | [候选发布](https://github.com/AUST-A310/EPIAC_rescue/releases/tag/rescue-2026.11.24-rc.1) · [上一个可回退版本](https://github.com/AUST-A310/EPIAC_rescue/releases/tag/rescue-2026.11.23-baseline) |
| 从零标注、在 Mac 训练并编译 AX620E | [数据、训练、板上评估](maixcam2/docs/models.md) |
| 查相机应用、赛场策略和统计口径 | [相机命令与接线](maixcam2/README.md) · [策略与回放](maixcam2/docs/strategy.md) · [日志字段](maixcam2/docs/logs.md) |

## C 板固件与联调

[固件、构建与接口索引](firmware/cboard/README.md) · [实车引脚表](firmware/cboard/docs/board.md) · [Maix 双向协议](firmware/cboard/docs/protocol.md) · [上板与赛前检查](firmware/cboard/docs/commissioning.md)

视觉组可直接导入 Python 包 `rescue_cboard`。从[MaixCAM2 调用 C 板的完整 API](firmware/cboard/docs/maix-api.md)查运动与推杆方法、反馈类型和异常，从[只读上电示例](firmware/cboard/examples/maix_preflight.py)开始联调。

现车 TB6612 的左轮为 B/E2/TIM8，右轮为 A/E1/TIM1。紧凑线束把三根方向线移到八针 IO 和四针 UART2，PWM 排上只剩两轮编码器。SPT5425LV 用四针 UART2 的 PA9 输出 PWM，舵机与架空轮检各用对应镜像。扩展配置另有双 DRV8874、STS3215 反馈推杆和 ADS1015。

## 设计与验证

| 队员要解决的问题 | 入口 |
| --- | --- |
| 第一件怎样得分，哪些动作会结束本轮？ | [赛题、评分与待澄清动作](docs/competition/rules.md) |
| 车头如何过带、如何越沿，整车按多少质量设计？ | [底盘、开放推头与执行器](docs/design/mechanical.md) · [机构原理图](docs/assets/open-push.png) |
| 格氏 2600 mAh 电池如何给双驱动、C 板、相机和舵机供电？ | [配电设计、接线与上电试验](docs/design/power.md) · [配电原理图](docs/assets/power-tree.png) |
| 相机怎样确认单件，车如何脱离密排并判定交付？ | [自主运行与两板接口](docs/design/autonomy.md) |
| 先做哪些样件，怎样决定能否进入对抗训练？ | [采购顺序、G0–G5 验收与备赛节奏](docs/validation/acceptance.md) |

**第一个实车问题**是命题图 6 的中央首绿。按完整 20 件摆阵，在不同起点拍下车头到达接触面、绿块脱离邻件、完整进入己方物资区的连续过程。若外围物体封住通道，记录具体姿态与裁判口径。单件空场试验另外计数。

[救援团队](https://github.com/orgs/AUST-A310/teams/engineering-innovation-rescue) · [任务与问题](https://github.com/AUST-A310/EPIAC_rescue/issues) · [赛事通知](https://gxzx.cug.edu.cn/info/1151/1191.htm)
