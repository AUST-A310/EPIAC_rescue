这版供 MG513X、TB6612、大疆 C 板与 MaixCAM2 4GB 联调使用。下载 `rescue-maixcam2.zip` 并解压整个目录，按[整车联调手册](https://github.com/AUST-A310/EPIAC_rescue/blob/rescue-2026.11.24-rc.1/maixcam2/docs/field-day.md)从断动力采图开始。

| 文件 | 用途 |
| --- | --- |
| `rescue-maixcam2.zip` | 上位机、匹配的 C 板 SDK、测量模板、训练工具、红蓝方回放及说明 |
| `diagnostic.hex/.bin/.elf` | 禁能诊断 |
| `tb6612_raised.hex/.bin/.elf` | 实体 KEY 启动的架空轮检 |
| `manifest.json`、`SHA256SUMS` | 对应 Git 提交、镜像用途和下载校验 |

无接触演练要求本车实测轮驱固件、地面图和板端实例分割模型。正式 `match` 还须装好并标定反馈推杆。两个地面固件按各队实车测量表生成。

红蓝双方的 180 秒合成回放各包含 4500 个决策，绿件、黑件与伤员各有一对观察端点。生产 C 控制和 Python SDK 另在模拟轮桥和视觉输入下走通了 KEY 起跑、移动、两端访问、C 板计时停车和日志回放。真实比赛权重、带载制动、实机推理时效和实际得分由现场验收。
