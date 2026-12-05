# 工创大赛 · 智能救援 / EPIAC Rescue

安徽理工大学计算机科学与工程学院 A310 智能创新实验室的第十届中国大学生工程实践与创新能力大赛智能救援项目。项目已结项，仓库保留源代码、设计记录，以及可在电脑上复现的测试和回放。

## 值得参考的实现

- **把实时控制留在 C 板。** C 板负责双轮编码器、轮速闭环和执行器联锁，MaixCAM2 负责视觉与任务决策。双向协议用会话、序号和反馈关联指令，KEY、超时停轮及执行器互锁可在主机测试中复现。[控制固件与协议](firmware/cboard/README.md)
- **从原始计数重建运动。** 定位台按板端时间积分双轮累计计数，处理回绕、采样中断和会话切换，并支持按同一坐标系叠加带时间戳的位姿观测。定轮径、轮距及检查闭环漂移的方法可以迁移到其他差速底盘。[里程计与标定](tools/field_viewer/README.md)
- **把策略复盘和实车验收连起来。** 合成事件可以重复触发观测过期、目标遮挡、停轮与到位核验。实车日志通过事件、帧号和回执关联原始图像，方便定位是哪一步失去证据。[视觉策略与回放](maixcam2/docs/strategy.md) · [日志字段](maixcam2/docs/logs.md)

## 在电脑上复现

### 编码器定位台

直接在桌面浏览器打开 [tools/field_viewer/index.html](tools/field_viewer/index.html)，选择「演示」查看合成轨迹，或导入 JSONL 记录复算。安装 Node.js 18+ 和 Python 3 后可运行算法与数据流测试。

```sh
cd tools/field_viewer
node --test test_odometry.js
python3 -m unittest test_bridge
```

### C 板控制逻辑

在仓库根目录运行以下命令。需要 C11 编译器、CMake 3.20+ 和 Python 3.10+。测试涵盖协议收发、控制状态、设备接口、主机 SDK 以及模拟寄存器上的引脚映射。

```sh
cmake -S firmware/cboard -B build/cboard-host
cmake --build build/cboard-host
ctest --test-dir build/cboard-host --output-on-failure
```

### 180 秒合成演练

使用 Python 3.10+，在仓库根目录运行以下命令。生成器会创建一轮红方差速底盘演练的场地图、配置和事件，再由回放程序比较决策结果。

```sh
cd maixcam2
replay_dir="$(mktemp -d)/red-field-rehearsal"
python3 examples/replay/rehearse.py "$replay_dir" --team red
python3 main.py replay "$replay_dir/rehearse.json" "$replay_dir/events.jsonl" --compare
```

## 硬件与验证范围

项目以大疆 C 板、MaixCAM2、TB6612 双 H 桥和带编码器的 MG513X 双轮底盘为参考。接线、引脚复用、驱动电源和上电顺序请查[紧凑线束手册](firmware/cboard/docs/compact-wiring.md)。部署前按[阶段验收记录](docs/validation/acceptance.md)复核实体 KEY、轮向、供电、制动和机构行程，再使用实测参数进行场地联调。

结项时复跑了 9 项 C 板主机测试、8 项定位台测试和红方 180 秒合成回放。回放比对了 4,500 次决策，结果一致。实车调试记录见阶段验收文档，规则以赛事通知为准。[赛题与规则来源](docs/competition/rules.md) · [历史发布](https://github.com/AUST-A310/EPIAC_rescue/releases)

## 许可

仓库原创代码和文档使用 [MIT 许可证](LICENSE)。第三方工具、依赖及链接指向的原始资料按各自许可使用。
