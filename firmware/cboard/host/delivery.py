"""One mission step per call; UART requests are synchronous. Import after installing rescue_cboard on the vision computer."""
from .telemetry import Capability


class SingleDelivery:
    """Advance one active delivery from standstill to release, one fresh vision decision per call.

    The planner owns collision clearance and calls tick at 30–50 Hz only while it authorizes this
    delivery. Construct a fresh instance for each delivery. Use in a RUNNING match with a homed,
    calibrated mechanism or one that can safely home at the current location. The caller handles
    exceptions, revokes stale plans and records a scored delivery only after visual confirmation.
    """

    def __init__(self, extent_permille, stage_timeout_ms):
        if type(extent_permille) is not int or not 1 <= extent_permille <= 1000:
            raise ValueError("choose a nonzero calibrated delivery extent, 1..1000")
        if type(stage_timeout_ms) is not int or stage_timeout_ms <= 0:
            raise ValueError("choose a measured positive per-stage timeout")
        self.extent = extent_permille
        self.timeout_ms = stage_timeout_ms
        self.phase = "brake"
        self.first_ack = self.phase_start = self.session = None

    def _advance(self, phase, now):
        self.phase, self.phase_start, self.first_ack = phase, now, None

    def _check_deadline(self, board):
        if board.now_ms() - self.phase_start >= self.timeout_ms:
            board.emergency_stop()
            raise TimeoutError(f"delivery stage {self.phase} exceeded its limit")

    def tick(self, board, *, observed_at_ms, feedback=None, lease_ms=None, authorized=None):
        """Return True on physical stow. Each tick uses up to three synchronous UART requests.

        The mechanism moves between ticks. After an exception discard this delivery and
        explicitly reconcile the last action instead of treating a renewal as its first ACK.
        """
        if self.phase == "done":
            return True
        if self.phase == "failed":
            raise RuntimeError("discard the failed delivery and reconcile board feedback")
        try:
            if self.session is None:
                if not board.supports(Capability.EXTENDED_CONTROL) or not board.profile.push_calibrated:
                    raise RuntimeError("delivery requires calibrated pusher and timestamped feedback")
                self.session = board.session
                self.phase_start = board.now_ms()
            if self.session != board.session:
                raise RuntimeError("session changed; discard this delivery")
            self._check_deadline(board)
            if feedback is None:
                board.hold(**({} if lease_ms is None else {"lease_ms": lease_ms}))
                f = board.read_feedback()
            else:
                # The caller owns both UART transactions in this tick. Only accept same-session,
                # recent evidence while the board acknowledges a zero-wheel lease.
                f = feedback
                if (f.session != board.session or not f.is_fresh(board.now_ms(), lease_ms or 100)
                        or not f.wheel_lease_active or f.requested_left_mm_s or f.requested_right_mm_s):
                    raise RuntimeError("delivery requires current zero-wheel feedback")
            if authorized is not None and not authorized():
                raise RuntimeError("delivery vision authorization expired")
            self._check_deadline(board)
            return self._apply(board, f, observed_at_ms, lease_ms)
        except Exception:
            self.phase = "failed"
            raise

    def _apply(self, board, feedback, stamp, lease_ms):
        now = board.now_ms()
        options = {} if lease_ms is None else {"lease_ms": lease_ms}
        if self.phase == "brake":
            if feedback.push_lease_active:
                raise RuntimeError("another push is active; reconcile it before a new delivery")
            if feedback.left_mm_s is None or max(abs(feedback.left_mm_s), abs(feedback.right_mm_s)) > 15:
                return False
            self._advance("home", now)
        elif self.first_ack is not None and feedback.completed_for(self.first_ack):
            next_phase = {"home": "extend", "extend": "retract", "retract": "release"}
            self._advance(next_phase[self.phase], now)

        # Issue the next target in the same tick that confirms the previous one.
        if self.phase == "release":
            board.release_pusher(**options)
            self._advance("verify_stow", board.now_ms())
        elif self.phase == "verify_stow":
            if feedback.pusher_stowed and feedback.wheels_permitted:
                self._advance("done", now)
        else:
            if self.phase == "home":
                ack = board.home_pusher(observed_at_ms=stamp, **options)
            elif self.phase == "extend":
                ack = board.position_pusher(self.extent, observed_at_ms=stamp, **options)
            else:
                ack = board.retract_pusher(observed_at_ms=stamp, **options)
            if self.first_ack is None:
                self.first_ack = ack
        return self.phase == "done"
