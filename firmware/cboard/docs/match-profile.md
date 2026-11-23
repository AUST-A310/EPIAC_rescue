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
