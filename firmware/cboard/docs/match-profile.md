# 生成实车配套的推杆运动配置

明天只架空验证双轮与视觉对准时使用现有 [tb6612_raised.h](../profiles/tb6612_raised.h)。完整交付要求单线 STS、独立原点开关和已经标定的行程，接口及寄存器见[设备手册](devices.md)。

安装机构后，在 `firmware/cboard` 目录执行以下命令。JSON 模板用 `null` 表示尚缺实测数据，生成器会指出缺失或超范围的字段。生成的配置同时启用底盘和推杆。对换轮向、更换舵机型号或修改减速机构后重新测量。

```sh
python3 tools/match_profile.py template > measured.json
# 填入下表的实测数值，保存 measured.json。
python3 tools/match_profile.py build measured.json match_profile.h
cmake -S . -B build-match -DCMAKE_TOOLCHAIN_FILE=cmake/arm-gcc.cmake \
  -DCMAKE_BUILD_TYPE=Release -DRESCUE_PROFILE="$PWD/match_profile.h"
cmake --build build-match
```

| 表单 | 填写内容 |
| --- | --- |
| driver | TB6612 线束填 `tb6612`。改用已验证的双 PH/EN 线束后填 `drv8874`。 |
| drive | `circumference_mm` 为左右带载轮周，`counts_per_turn` 为输出轴每圈四倍频计数。填入实测 PI、前馈、加速斜率、允许轮速和 PWM 千分比。 |
| servo | DEVICE 诊断回读 `servo_id` 所寻址舵机的 `expected_model`。实测缩回／推出绝对位置与容差（ticks），填写速度（ticks/s）、STS 寄存器加速度码、扭矩上限（‰）、经标定的电流上限原码、实测每码 µA、允许行程毫秒。无工程电流换算时 `current_uA_per_count` 填 0，原码保护仍需实测。 |
| battery | 已标定 PF10 时填写 `{"raw_low":…,"raw_high":…,"mv_low":…,"mv_high":…,"cutoff_mv":…}`。按电池和压降数据确定门限。未接该采样可保留 null。 |
| ads | 装有 ADS1015 时填 `{"address":72,"channels":[…]}`，地址按板上 ADDR 接线改为 72–75；四组 `{"raw_zero":…,"units_per_kcount":…}` 依次对应左桥 mA、右桥 mA、5 V mV、6 V mV。未标定通道可将斜率设为 0，只读取原码。无外置 ADC 保留 null。 |

按[分步验收](commissioning.md)从动力断开、空载舵机到装车运动依次核对。用 Maix 读取 `board.read_profile()` 确认限值和行程与本次表单一致，在对准机构方向后用实体 KEY 的 SETUP 长按完成赛前回零。读回闭锁、原点、位置与释放证据后再进入比赛。推杆力、电气停机与物体落区均需要实物测量。

## 轮驱演练和标定身份

部署正式比赛时使用 `--mode match`。只有底盘和相机、要在已测场地落地练习时，生成独立的 `rehearsal` 镜像。两种场地模式都需要实测轮周、每圈计数、限幅及带载低速表现。架空调方向继续使用 `raised` 镜像。

```sh
python3 tools/match_profile.py template --mode rehearsal > measured-wheels.json
# 紧凑线束可以把上一行换成
# python3 tools/match_profile.py template --mode rehearsal --wiring compact > measured-wheels.json
# 紧凑线束的 servo、ads 均为空。已有的测量表可加 "wiring": "compact"。
python3 tools/match_profile.py build measured-wheels.json wheels.h --mode rehearsal --manifest wheels-manifest.json
cmake -S . -B build-rehearsal -DCMAKE_TOOLCHAIN_FILE=cmake/arm-gcc.cmake \
  -DCMAKE_BUILD_TYPE=Release -DRESCUE_PROFILE="$PWD/wheels.h"
cmake --build build-rehearsal
```

将清单 `profile_sha256` 填入相机的 `runtime.expected_profile_sha256`。它覆盖用途和全部测量字段，键顺序不影响结果。修改 PI、限流、超时或传感器设置后重新生成、编译并核对。正式比赛以同样方式使用 `--mode match --manifest match-manifest.json`。探测时用 `read_identity()` 取得配置身份。干净提交构建时，固件还会报告生成它的 Git 提交号。工作目录含固件改动、或脱离 Git 源码构建时该值为空。镜像文件校验另对实际 ELF、BIN 和 HEX 计算 SHA-256。

`drive.low_progress_timeout_ms` 是低速轮程判定的实际观察窗口，范围 250–10000 ms。逐轮、双向、带载测量启动和最小纠偏速度，选择能覆盖正常起动与摩擦波动且能及时识别堵轮的窗口。方向稳定时，固件积分斜坡后的轮速，换算预期编码器位移，达到窗口且累计预期至少 4 个计数后，若实际同向净计数不到预期的 10%（最低 1 计数），则停止。反向超过该门限会记录反转故障。单轮零指令或换向会清空该轮窗口。长时间让车轮在地上空转仍可能有正常的编码器位移，需要视觉独立确认车体和目标进展。
