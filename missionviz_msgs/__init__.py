"""missionviz_msgs — ROS1 message package for MissionViz recordings (schema 3.0-bag).

A MissionViz recording is a ROS1 .bag file:
  /mviz/meta                  missionviz_msgs/RecordingMeta   (latched catalog:
                              name/epoch/duration, segments, FLAT topic list)
  /mviz/events                one missionviz_msgs/Event per event
  /mviz/objects               time series of missionviz_msgs/Object snapshots
                              (id, label, parent = object tree, state, position,
                              visualization_msgs/Marker geometry)
  /mviz/objects/<id>/topics   missionviz_msgs/TopicList — topic paths connected
                              to the object (a topic may connect to many objects)
  <free-form path>            typed series (missionviz_msgs/EphemerisSample,
                              missionviz_msgs/RelativeState, sensor_msgs/NavSatFix,
                              geometry_msgs/QuaternionStamped, std_msgs/Float64,
                              std_msgs/String, ...) — topics live under their own
                              structure, NOT under /mviz/ (reserved namespace)

Pure-Python via `rosbags` — no ROS installation needed. This package is the
DEFINITIONS side: `msg/` + `types.py` (rosbags TypeStore with these .msg files
registered) + `matrix.py` + the shared constants/helpers in `bagio.py`. The
rosbag-WRITING code lives in the missionviz module's translator/ subfolder
(`from missionviz.translator import Rosbag, write_bag`).
"""

from .types import get_typestore, register_msgs, cdr, ros1
from .bagio import (ROS_TYPE_FOR_KIND, KIND_FOR_ROS_TYPE,
                    META_TOPIC, EVENTS_TOPIC, OBJECTS_TOPIC,
                    connections_topic, position_topic, normalize_path, epoch_to_ns)

__all__ = [
    "get_typestore", "register_msgs", "cdr", "ros1",
    "ROS_TYPE_FOR_KIND", "KIND_FOR_ROS_TYPE",
    "META_TOPIC", "EVENTS_TOPIC", "OBJECTS_TOPIC",
    "connections_topic", "position_topic", "normalize_path", "epoch_to_ns",
]
