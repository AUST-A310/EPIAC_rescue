"""Read-only encoder sampler for the desktop field viewer. The camera/NPU is never opened."""

import argparse
import json
import sys
import time


def samples(board, *, rate, count=0):
    """Yield normalized signed cumulative counts with true board acquisition times."""
    board.connect()
    emitted = 0
    while count == 0 or emitted < count:
        before = time.monotonic()
        feedback = board.read_feedback()
        yield {
            "event": "encoder",
            "session": feedback.session,
            "encoder_ms": feedback.encoder_ms,
            "left_counts": feedback.left_counts,
            "right_counts": feedback.right_counts,
        }
        emitted += 1
        time.sleep(max(0, 1 / rate - (time.monotonic() - before)))


def main():
    from rescue_cboard import CBoard

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--rate", type=int, choices=range(1, 41), default=20, metavar="1..40"
    )
    parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="stop after this many samples, or 0 to follow",
    )
    args = parser.parse_args()
    if args.count < 0:
        parser.error("count must be nonnegative")
    try:
        with CBoard.open_maix() as board:
            for row in samples(board, rate=args.rate, count=args.count):
                print(json.dumps(row, separators=(",", ":")), flush=True)
    except (KeyboardInterrupt, BrokenPipeError):
        return
    except (OSError, ValueError, RuntimeError, TimeoutError) as exc:
        sys.exit(f"encoder stream: {exc}")


if __name__ == "__main__":
    main()
