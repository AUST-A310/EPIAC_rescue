# 工创大赛 · 智能救援

安徽理工大学计算机科学与工程学院 A310 智能创新实验室

2027 年第十届中国大学生工程实践与创新能力大赛 · 智能+工程创新赛道

**当前阶段为首台样车设计，基线日期为 2026-11-22。** 车身采用低重心双轮差速布局，两台 MG513X 配 60 mm 橡胶轮；大疆 C 板负责运动控制，MaixCAM2 4GB 负责车载视觉与决策。居中车头用固定净宽的开放导片和单轴竖推板，将一件目标沿地面送入本方对应半区。各页标明选型、计算假设和实测放行条件。

## MaixCAM2 上位机

现有底盘和相机即可完成采图、颜色标定、串口握手和架空双轮视觉对准。正式任务使用实例掩膜、实测场地坐标及单轴推杆反馈。相机应用、C 板 Python SDK 和配置模板可打为同一个离线包。

[明天的双板接线与运行顺序](maixcam2/README.md) · [从零标注、训练与 AX620E 转换](maixcam2/docs/models.md) · [比赛决策与回放](maixcam2/docs/strategy.md)

## C 板固件与联调

[固件、构建与接口索引](firmware/cboard/README.md) · [实车引脚表](firmware/cboard/docs/board.md) · [Maix 双向协议](firmware/cboard/docs/protocol.md) · [上板与赛前检查](firmware/cboard/docs/commissioning.md)

视觉组可直接导入 Python 包 `rescue_cboard`。从[MaixCAM2 调用 C 板的完整 API](firmware/cboard/docs/maix-api.md)查运动与推杆方法、反馈类型和异常，从[只读上电示例](firmware/cboard/examples/maix_preflight.py)开始联调。

现车沿用 TB6612 接线。按实测车头，左轮为 B/E2/TIM8，右轮为 A/E1/TIM1。新固件支持该映射及规划中的双 DRV8874，另提供 STS3215 推杆、原点开关和 ADS1015 采样接口。默认镜像用于禁能诊断。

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
