from __future__ import annotations

from dataclasses import dataclass
from time import monotonic


@dataclass(frozen=True)
class CameraFrame:
    """Transport-neutral copy of a ROS image message for the Qt UI."""

    width: int
    height: int
    encoding: str
    step: int
    data: bytes
    topic: str
    stream: str
    received_at: float
    is_bigendian: bool = False

    @classmethod
    def from_ros_image(cls, msg, topic: str, stream: str) -> "CameraFrame":
        return cls(
            width=int(getattr(msg, "width", 0)),
            height=int(getattr(msg, "height", 0)),
            encoding=str(getattr(msg, "encoding", "")),
            step=int(getattr(msg, "step", 0)),
            data=bytes(getattr(msg, "data", b"")),
            topic=topic,
            stream=stream,
            received_at=monotonic(),
            is_bigendian=bool(getattr(msg, "is_bigendian", False)),
        )
