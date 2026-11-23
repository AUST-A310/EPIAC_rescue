"""Public MaixCAM2 API to the rescue C board. Importing this package opens no devices."""
from .cboard import CBoard, ClockSync, OutcomeUnknown, UnsupportedFeature
from .measurements import Inertial, Power, PusherReport, Wheels
from .odometry import Geometry, OdomSample, Pose
from .telemetry import (
    Ack, AckResult, Auxiliary, Capability, DeviceInfo, Diagnostics, Fault, Feedback, MatchState,
    Identity, Profile, PushAction, PushFault, PushState, RequestType, Status, StopReason, Welcome,
)
from .transport import CommandRejected, ReplyTimeout, TransportError

__all__ = [
    "CBoard", "ClockSync", "Geometry", "Pose", "OdomSample",
    "Identity", "Welcome", "Ack", "Status", "Profile", "Feedback", "Diagnostics", "Auxiliary", "DeviceInfo",
    "Wheels", "Inertial", "Power", "PusherReport",
    "RequestType", "AckResult", "Capability", "MatchState", "StopReason", "Fault",
    "PushAction", "PushState", "PushFault",
    "CommandRejected", "ReplyTimeout", "TransportError", "OutcomeUnknown", "UnsupportedFeature",
]
