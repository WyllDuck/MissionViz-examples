"""Translator subfolder — the missionviz module's rosbag-writing code.

- `base.py`    — Translator abstract base class
- `ros1.py`    — Ros1BagTranslator: recording dict -> ROS1 .bag file
- `rosbag.py`  — append-style Rosbag builder (moved from missionviz_msgs)
- `bagio.py`   — write_bag dict writer + field builders (moved from missionviz_msgs)

The message definitions these serialize live in missionviz_msgs.
"""

from .base import Translator
from .ros1 import Ros1BagTranslator
from .rosbag import Rosbag, build_msg
from .bagio import write_bag, meta_fields, event_fields, marker_fields, object_fields

__all__ = [
    "Translator", "Ros1BagTranslator",
    "Rosbag", "build_msg",
    "write_bag", "meta_fields", "event_fields", "marker_fields", "object_fields",
]
