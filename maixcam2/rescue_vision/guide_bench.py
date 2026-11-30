"""给 SPT5425LV 发一个短时目标脉宽。现场看舵盘，串口应答只代表板端受理。"""

import json
import time


def bench_guide(args):
    if not 500 <= args.pulse_us <= 2500 or not 200 <= args.duration_ms <= 2000:
        raise ValueError("脉宽填 500–2500 µs 内的实测值，点测时长为 200–2000 ms")
    from rescue_cboard import CBoard, Capability, MatchState

    with CBoard.open_maix() as board:
        board.connect()
        required = Capability.COMPACT_TB6612 | Capability.GUIDE_PWM | Capability.IDENTITY
        if not board.supports(required) or board.supports(Capability.MOTION_ENABLED):
            raise ValueError("请用 tb6612_compact_servo 固件")
        if board.read_identity().mode != "raised":
            raise ValueError("请用架空和台架联调固件")
        print("保持 VM 断开，拆下舵机连杆。长按 C 板 KEY 至少 2 秒，再松开。", flush=True)
        try:
            limit = board.now_ms() + 120_000
            while board.now_ms() < limit:
                status = board.read_status()
                if status.faults or status.match_state not in (
                    MatchState.LOCKED,
                    MatchState.READY,
                    MatchState.SETUP,
                ):
                    raise RuntimeError(
                        f"请检查板端状态 {status.match_state}，故障位 {status.faults}"
                    )
                if status.match_state == MatchState.SETUP:
                    break
                time.sleep(0.05)
            else:
                raise TimeoutError("没有等到 C 板的 SETUP 信号")

            until = board.now_ms() + args.duration_ms
            count = 0
            while board.now_ms() < until:
                board.set_guide_pulse(args.pulse_us, observed_at_ms=board.now_ms())
                count += 1
                time.sleep(0.03)
        finally:
            board.emergency_stop()
        print(
            json.dumps(
                {"pulse_us": args.pulse_us, "accepted": count, "position": "请以实物为准"},
                ensure_ascii=False,
            )
        )
