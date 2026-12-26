"""Shared schema constants and topic-path helpers for MissionViz recordings.

DEFINITIONS SIDE of the missionviz_msgs package — used by READERS (the
MissionViz app imports these) and by the writer in the missionviz module
(missionviz/translator/bagio.py). The message definitions themselves live in
msg/ + types.py + matrix.py; the rosbag-writing code lives in the missionviz
module's translator/ subfolder.

Schema 3.0-bag (object-based; the legacy part-based 1.0/2.0 schema is no
longer written or read):
- Topics live under their OWN structure (e.g. /telecom/link_quality); the path
  does not assign ownership. Objects connect to topics through the reserved
  per-object subtopic /mviz/objects/<id>/topics (missionviz_msgs/TopicList).
- Objects are a time series of full snapshots on /mviz/objects
  (missionviz_msgs/Object): id, label, parent (object tree, not the TF tree),
  state (active/deactivated), position (only EphemerisSample/RelativeState;
  none = abstract object), and an RViz-style visualization_msgs/Marker
  geometry (MESH_RESOURCE file address or CUBE/SPHERE/CYLINDER/... primitives).
- The reader exposes each positioned object's snapshot position as a VIRTUAL
  topic at /mviz/objects/<id>/position (convention shared with app/bagstore.py).

`type` is the display kind (position_lla | quaternion | scalar | text | matrix |
ephemeris | relative_state) and maps to a ROS message type via ROS_TYPE_FOR_KIND.
"""

from .types import epoch_to_ns  # re-exported (readers import it from here)
from .matrix import MATRIX_ROS_TYPE

ROS_TYPE_FOR_KIND = {
    "position_lla": "sensor_msgs/NavSatFix",
    "quaternion": "geometry_msgs/QuaternionStamped",
    "scalar": "std_msgs/Float64",
    "text": "std_msgs/String",
    "matrix": MATRIX_ROS_TYPE,
    "ephemeris": "missionviz_msgs/EphemerisSample",
    "relative_state": "missionviz_msgs/RelativeState",
}
KIND_FOR_ROS_TYPE = {v: k for k, v in ROS_TYPE_FOR_KIND.items()}

META_TOPIC = "/mviz/meta"        # latched missionviz_msgs/RecordingMeta
EVENTS_TOPIC = "/mviz/events"    # one missionviz_msgs/Event per event
OBJECTS_TOPIC = "/mviz/objects"  # time series of missionviz_msgs/Object snapshots

# visualization_msgs/Marker type constants (ROS1)
MARKER_TYPES = {
    "arrow": 0, "cube": 1, "sphere": 2, "cylinder": 3, "line_strip": 4,
    "line_list": 5, "cube_list": 6, "sphere_list": 7, "points": 8,
    "text": 9, "mesh": 10, "triangle_list": 11,
}
MARKER_TYPE_NAMES = {v: k for k, v in MARKER_TYPES.items()}

# Object.msg constants
STATE_ACTIVE = 0
STATE_DEACTIVATED = 1
POSITION_NONE = 0
POSITION_EPHEMERIS = 1
POSITION_RELATIVE = 2


def connections_topic(object_id: str) -> str:
    """Reserved per-object subtopic carrying its TopicList connections."""
    return f"{OBJECTS_TOPIC}/{object_id}/topics"


def position_topic(object_id: str) -> str:
    """Virtual topic path under which the reader serves an object's position."""
    return f"{OBJECTS_TOPIC}/{object_id}/position"


def normalize_path(path: str) -> str:
    """Ensure a topic path starts with exactly one '/'."""
    return "/" + str(path).lstrip("/")


