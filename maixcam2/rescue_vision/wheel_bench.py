"""Signed raised-wheel tests; powered commands require a physical KEY start on a raised-only image."""

import json
import time
from contextlib import contextmanager

from rescue_cboard import Capability, CBoard, MatchState, StopReason
from rescue_cboard.odometry import signed_delta32

CASES = (
    ("left-forward", 1, 0),
    ("left-reverse", -1, 0),
    ("right-forward", 0, 1),
    ("right-reverse", 0, -1),
)


def _sample(board):
    f = board.read_feedback()
    if (
        f.encoder_age_ms is None
        or f.encoder_age_ms > 50
        or None in (f.left_counts, f.right_counts, f.left_mm_s, f.right_mm_s)
    ):
        raise RuntimeError("missing or stale wheel feedback")
    return f


def _stopped(board, pause, sample, max_ms=1500):
    """Keep lease alive while confirming both wheels are stationary on distinct samples."""
    end = board.now_ms() + max_ms
    since = None
    while board.now_ms() < end:
        board.hold(lease_ms=80)
        f = sample()
        if max(abs(f.left_mm_s), abs(f.right_mm_s)) <= 3:
            if since is None:
                since = f.encoder_ms
            if (f.encoder_ms - since) & 0xFFFFFFFF >= 100:
                return f
        else:
            since = None
        pause(0.012)
    raise TimeoutError("wheels did not settle")


@contextmanager
def _stop_after_bench(board, emit):
    """Capture actual STOP state even if a pulse/ACK or encoder read failed."""
    final = {}
    try:
        yield final
    finally:
        try:
            board.emergency_stop()
            status = board.read_status()
            final.update(
                state=int(status.match_state),
                reason=int(status.stop_reason),
                faults=int(status.faults),
            )
            emit({"event": "stop", **final})
        except Exception as exc:
            emit({"event": "stop_unconfirmed", "message": str(exc)})
            raise


def run_cases(
    board, emit, *, case, speed, duration, wiring="legacy", pause=time.sleep, announce=print
):
    if (
        type(speed) is not int
        or type(duration) is not int
        or not 10 <= speed <= 80
        or not 60 <= duration <= 200
    ):
        raise ValueError("commissioning range is 10–80 mm/s for 60–200 ms")
    cases = [r for r in CASES if case in ("all", r[0])]
    if not cases:
        raise ValueError("unknown wheel case")
    first_host_bad = board.host_rx_bad_frames
    board.connect()
    required = (
        Capability.IDENTITY
        | Capability.EXTENDED_CONTROL
        | Capability.ENCODERS
        | Capability.MOTION_ENABLED
        | Capability.TB6612
    )
    if not board.supports(required) or board.supports(Capability.PUSHER):
        raise ValueError("use the matching raised-only TB6612 firmware")
    actual_wiring = "compact" if board.supports(Capability.COMPACT_TB6612) else "legacy"
    if wiring != actual_wiring:
        raise ValueError(f"烧录的固件是 {actual_wiring} 接线，命令选择的是 {wiring}")
    identity = board.read_identity()
    if (
        identity.mode != "raised"
        or not board.profile.config_valid
        or board.profile.max_pwm_permille > 100
        or speed > board.profile.max_wheel_mm_s
    ):
        raise ValueError("incompatible firmware purpose or wheel limits")
    emit(
        {
            "event": "bench_identity",
            "mode": identity.mode,
            "wiring": actual_wiring,
            "profile_sha256": identity.profile_sha256,
            "source_revision": identity.source_revision,
        }
    )
    if board.read_status().match_state not in (MatchState.LOCKED, MatchState.READY):
        raise ValueError("start a new bench round with both wheels stationary")
    first_diag = board.read_diagnostics()

    def sample():
        f = _sample(board)
        if board.host_rx_bad_frames != first_host_bad:
            raise RuntimeError("bad Maix RX frame during raised-wheel test")
        return f

    announce("两轮固定架空。C 板 READY 后短按并松开 KEY。", flush=True)
    outcomes = []
    with _stop_after_bench(board, emit) as final_state:
        board.wait_for_start(120_000)
        board.hold(lease_ms=80)
        for name, l, r in cases:
            board.sync_clock()
            initial = _stopped(board, pause, sample)
            active = 0 if l else 1
            sign = l or r
            other_peak = reverse_peak = 0

            def observe(base=initial, index=active, direction=sign):
                nonlocal other_peak, reverse_peak
                f = sample()
                delta = (
                    signed_delta32(f.left_counts, base.left_counts),
                    signed_delta32(f.right_counts, base.right_counts),
                )
                other_peak = max(other_peak, abs(delta[1 - index]))
                reverse_peak = max(reverse_peak, -direction * delta[index])
                return f

            announce(name, flush=True)
            begin = board.now_ms()
            end = begin + duration
            f = initial
            # Leave time for a zero command before the source-timestamped pulse expires.
            while end - board.now_ms() > 2 * board.clock.round_trip_ms + 12:
                now = board.now_ms()
                stamp = board.clock.host_interval(f.encoder_ms, now_ms=now)[0]
                lease = min(85, end - stamp)
                ack = board.set_wheel_speeds(
                    l * speed, r * speed, observed_at_ms=stamp, lease_ms=lease
                )
                emit(
                    {
                        "event": "pulse",
                        "case": name,
                        "now_ms": board.now_ms(),
                        "seq": ack.seq,
                        "encoder_ms": f.encoder_ms,
                        "counts": [f.left_counts, f.right_counts],
                        "mm_s": [f.left_mm_s, f.right_mm_s],
                    }
                )
                # A slow ACK shortens the final sample interval. Deadline on C is independent.
                pause(
                    max(
                        0,
                        min(
                            8, end - board.now_ms() - 2 * board.clock.round_trip_ms - 12
                        ),
                    )
                    / 1000
                )
                f = observe()
            board.hold(lease_ms=80)
            final = _stopped(board, pause, observe)
            dl = signed_delta32(final.left_counts, initial.left_counts)
            dr = signed_delta32(final.right_counts, initial.right_counts)
            driven = (dl, dr)[active] * sign
            valid = driven >= 4 and max(other_peak, reverse_peak) <= max(
                3, driven * 0.03
            )
            outcome = {
                "event": "case_result",
                "case": name,
                "delta_counts": [dl, dr],
                "encoder_pass": valid,
                "other_peak_counts": other_peak,
                "reverse_peak_counts": reverse_peak,
                "physical_direction": "requires_observer",
            }
            emit(outcome)
            outcomes.append(outcome)
            announce(
                f"{name} 编码器{'通过' if valid else '未通过'}。左轮 {dl:+d}、右轮 {dr:+d} 计数，"
                f"另一轮最大偏移 {other_peak} 计数。实物轮向须现场观察。",
                flush=True,
            )
            if not valid:
                break
    last_diag = board.read_diagnostics()
    from .diagnostics import counter_delta

    errors = counter_delta(first_diag, last_diag)
    host_delta = board.host_rx_bad_frames - first_host_bad
    emit(
        {
            "event": "link_counters",
            "board_counter_delta": errors,
            "host_rx_bad_frames_delta": host_delta,
        }
    )
    announce(
        f"停车状态 {final_state['state']}，原因 {final_state['reason']}；"
        f"Maix 损坏帧增量 {host_delta}，C 板坏帧增量 {errors['bad_frames']}。",
        flush=True,
    )
    return (
        final_state.get("state") == MatchState.STOPPED
        and final_state.get("reason") == StopReason.REMOTE
        and not final_state["faults"]
        and all(v == 0 for v in errors.values())
        and host_delta == 0
        and len(outcomes) == len(cases)
        and all(o["encoder_pass"] for o in outcomes)
    )


def bench_wheels(args):
    args.log.parent.mkdir(parents=True, exist_ok=True)
    with args.log.open("x", encoding="utf8") as fp, CBoard.open_maix() as board:

        def write(row):
            fp.write(json.dumps(row) + "\n")
            fp.flush()

        try:
            ok = run_cases(
                board,
                write,
                case=args.case,
                speed=args.speed_mm_s,
                duration=args.pulse_ms,
                wiring=args.wiring,
            )
        except Exception as exc:
            write({"event": "error", "message": str(exc)})
            raise
    if not ok:
        raise SystemExit(1)
