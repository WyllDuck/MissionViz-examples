"""rosbags TypeStore with the missionviz_msgs .msg files registered.

DEFINITIONS SIDE of the missionviz_msgs package (shared by readers and writers).

rosbags names types ROS2-style internally ("std_msgs/msg/Float64"); on disk in
a ROS1 bag they are stored ROS1-style ("std_msgs/Float64"). Use `cdr()` /
`ros1()` to convert between the two namings.

Call `get_typestore()` everywhere (bag writer, server reader, tests) so the
custom messages resolve exactly like the standard ROS1 ones.
"""

from datetime import datetime
from pathlib import Path

from rosbags.typesys import Stores, get_typestore as _rosbags_typestore, get_types_from_msg
from rosbags.typesys.msg import normalize_msgtype, denormalize_msgtype

MSG_DIR = Path(__file__).resolve().parent / "msg"

# registration order: dependencies first (Object references EphemerisSample /
# RelativeState / visualization_msgs.Marker; RecordingMeta references the rest)
MSG_NAMES = ("Segment", "TopicInfo", "EphemerisSample", "RelativeState",
             "Event", "Object", "TopicList", "RecordingMeta")


def cdr(name: str) -> str:
    """'sensor_msgs/NavSatFix' -> 'sensor_msgs/msg/NavSatFix' (in-code name)."""
    return normalize_msgtype(name)


def ros1(name: str) -> str:
    """'sensor_msgs/msg/NavSatFix' -> 'sensor_msgs/NavSatFix' (on-disk name)."""
    return denormalize_msgtype(name)


def register_msgs(typestore) -> None:
    """Register every msg/*.msg into an existing rosbags TypeStore."""
    for name in MSG_NAMES:
        text = (MSG_DIR / f"{name}.msg").read_text()
        typestore.register(get_types_from_msg(text, cdr(f"missionviz_msgs/{name}")))


def get_typestore():
    """ROS1-noetic TypeStore (std/sensor/geometry/nav/visualization msgs) + missionviz_msgs.

    Schema 3.0-bag only: bags written with the legacy part-based schema
    (1.0/2.0, with Part/Model in RecordingMeta) fail deserialization and are
    refused by the reader with a clear error.
    """
    ts = _rosbags_typestore(Stores.ROS1_NOETIC)
    register_msgs(ts)
    return ts


def epoch_to_ns(epoch_iso: str) -> int:
    """ISO-8601 UTC (e.g. 2026-01-01T00:00:00Z) -> nanoseconds since Unix epoch."""
    return int(datetime.fromisoformat(epoch_iso.replace("Z", "+00:00")).timestamp() * 1e9)
