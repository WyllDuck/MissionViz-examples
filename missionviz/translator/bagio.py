"""Recording-dict writer: turn a recording dict into a ROS1 .bag.

Part of the missionviz module's translator/ subfolder (the rosbag-writing
code). The shared schema constants and topic-path helpers it uses live in
missionviz_msgs.bagio; the message definitions live in missionviz_msgs
(msg/ + types.py + matrix.py).

Schema 3.0-bag (object-based; the legacy part-based 1.0/2.0 schema is no
longer written or read). The recording dict shape:

    {"name", "epoch", "duration_s", "events", "segments",
     "topics": [{"path", "name", "type", "units", "frame", "t_start",
                 "t_end", "const", "interp", "max_points",
                 "series": {"t": [...], ...}}],          # FLAT, free-form paths
     "objects": [{"id", "label", "parent",
                  "samples": [{"t", "state", "label"?, "parent"?,
                               "position": {"type": "ephemeris"|"relative", ...} | None,
                               "geometry": {...marker...} | None}],
                  "connections": {"t": [...], "topics": [[path, ...], ...]}}]}

`type` is the display kind (position_lla | quaternion | scalar | text | matrix |
ephemeris | relative_state) and maps to a ROS message type via ROS_TYPE_FOR_KIND.
"""

import json
from pathlib import Path

from missionviz_msgs.bagio import (ROS_TYPE_FOR_KIND, META_TOPIC, EVENTS_TOPIC,
                                   OBJECTS_TOPIC, MARKER_TYPES, STATE_ACTIVE,
                                   POSITION_NONE, POSITION_EPHEMERIS, POSITION_RELATIVE,
                                   connections_topic, normalize_path)

from .rosbag import Rosbag

__all__ = ["write_bag", "meta_fields", "event_fields", "marker_fields", "object_fields"]


def meta_fields(rec) -> dict:
    """RecordingMeta `fields` dict (plain Python values) for a recording dict."""
    topics = []
    for t in rec.get("topics", []):
        units = t.get("units", "")
        if isinstance(units, (list, tuple)):
            units = ",".join(units)
        topics.append({
            "topic": normalize_path(t["path"]), "name": t.get("name", ""),
            "ros_type": ROS_TYPE_FOR_KIND[t["type"]], "units": units,
            "frame": t.get("frame", ""),
            "t_start": float(t["t_start"]), "t_end": float(t["t_end"]),
            "const": bool(t.get("const", False)), "interp": t.get("interp", ""),
            "max_points": int(t.get("max_points", 0)),
        })
    return {
        "name": rec["name"], "epoch": rec["epoch"], "duration_s": float(rec["duration_s"]),
        "segments": [{"name": s["name"], "t_start": float(s["t_start"]), "t_end": float(s["t_end"])}
                     for s in rec.get("segments", [])],
        "topics": topics,
    }


def _point3(v) -> dict:
    return {"x": float(v[0]), "y": float(v[1]), "z": float(v[2])}


def _quat(v) -> dict:
    return {"w": float(v[0]), "x": float(v[1]), "y": float(v[2]), "z": float(v[3])}


def _position_fields(pos: dict) -> tuple[int, dict, dict]:
    """Shared position encoder for Event and Object snapshots.

    Returns (position_kind, ephemeris_fields, relative_fields)."""
    if pos.get("type") == "ephemeris":
        return POSITION_EPHEMERIS, {
            "header": {"frame_id": pos.get("frame_id", "")},
            "position": _point3(pos["position"]),
            "velocity": _point3(pos.get("velocity", (0.0, 0.0, 0.0))),
            "acceleration": _point3(pos.get("acceleration", (0.0, 0.0, 0.0))),
            "frame": int(pos.get("frame", 1)),
            "time_system": int(pos.get("time_system", 0)),
            "center_body": pos.get("center_body", "EARTH"),
            "propagator": pos.get("propagator", ""),
            "object_id": pos.get("object_id", ""),
        }, {}
    if pos.get("type") == "relative":
        return POSITION_RELATIVE, {}, {
            "header": {"frame_id": pos.get("frame_id", "")},
            "reference_id": pos.get("reference_id", ""),
            "target_id": pos.get("target_id", ""),
            "frame_type": int(pos.get("frame_type", 1)),
            "position": [float(v) for v in pos["position"]],
            "velocity": [float(v) for v in pos.get("velocity", (0.0, 0.0, 0.0))],
            "orientation": _quat(pos.get("orientation", (1.0, 0.0, 0.0, 0.0))),
            "angular_velocity": [float(v) for v in pos.get("angular_velocity", (0.0, 0.0, 0.0))],
            "covariance": [float(v) for v in pos.get("covariance", [0.0] * 36)],
        }
    raise ValueError(f"position type must be 'ephemeris' or 'relative', got {pos.get('type')!r}")


def event_fields(ev: dict) -> dict:
    """missionviz_msgs/Event `fields` dict for one recording-dict event."""
    fields = {"t": float(ev["t"]), "name": ev["name"], "kind": ev.get("kind", ""),
              "payload_json": json.dumps(ev.get("payload", {})),
              "position_kind": POSITION_NONE, "ephemeris": {}, "relative": {}}
    pos = ev.get("position")
    if not pos:
        return fields
    kind, ephemeris, relative = _position_fields(pos)
    fields["position_kind"] = kind
    fields["ephemeris"] = ephemeris
    fields["relative"] = relative
    return fields


def marker_fields(geometry: dict) -> dict:
    """visualization_msgs/Marker `fields` dict for a recording-dict geometry.

    geometry = {"type": "cube"|"sphere"|"cylinder"|"mesh"|... (or int),
                "scale": [x, y, z], "color": [r, g, b, a],
                "mesh_resource": str, "pose": {"position": [x,y,z],
                "orientation": [w,x,y,z]}, "ns": str, "id": int, "text": str}
    """
    mtype = geometry.get("type", "cube")
    if isinstance(mtype, str):
        if mtype not in MARKER_TYPES:
            raise ValueError(f"unknown marker type {mtype!r} (one of {sorted(MARKER_TYPES)})")
        mtype = MARKER_TYPES[mtype]
    scale = geometry.get("scale", (1.0, 1.0, 1.0))
    color = geometry.get("color", (1.0, 1.0, 1.0, 1.0))
    pose = geometry.get("pose") or {}
    fields = {
        "ns": geometry.get("ns", ""),
        "id": int(geometry.get("id", 0)),
        "type": int(mtype),
        "action": 0,  # ADD/MODIFY
        "pose": {
            "position": _point3(pose.get("position", (0.0, 0.0, 0.0))),
            "orientation": _quat(pose.get("orientation", (1.0, 0.0, 0.0, 0.0))),
        },
        "scale": _point3(scale),
        "color": {"r": float(color[0]), "g": float(color[1]),
                  "b": float(color[2]), "a": float(color[3] if len(color) > 3 else 1.0)},
        "mesh_resource": geometry.get("mesh_resource", ""),
        "mesh_use_embedded_materials": bool(geometry.get("mesh_use_embedded_materials", False)),
        "text": geometry.get("text", ""),
    }
    if geometry.get("frame_id"):
        fields["header"] = {"frame_id": geometry["frame_id"]}
    return fields


def object_fields(obj: dict, sample: dict) -> dict:
    """missionviz_msgs/Object `fields` dict for one snapshot of an object.

    Static fields (id/label/parent) default to the object-level values and can
    be overridden per sample; `state` defaults to active; `position` and
    `geometry` are optional per sample.
    """
    fields = {
        "id": obj["id"],
        "label": sample.get("label", obj.get("label", obj["id"])),
        "parent": sample.get("parent", obj.get("parent") or ""),
        "state": int(sample.get("state", STATE_ACTIVE)),
        "position_kind": POSITION_NONE,
        "ephemeris": {},
        "relative": {},
        "has_geometry": False,
        "geometry": {},
    }
    pos = sample.get("position")
    if pos:
        kind, ephemeris, relative = _position_fields(pos)
        fields["position_kind"] = kind
        fields["ephemeris"] = ephemeris
        fields["relative"] = relative
    geometry = sample.get("geometry")
    if geometry:
        fields["has_geometry"] = True
        fields["geometry"] = marker_fields(geometry)
    return fields


def write_bag(path, rec: dict, typestore=None, compression: str = "lz4") -> Path:
    """Write the recording dict `rec` to `path` as a ROS1 .bag. Returns the path.

    Thin convenience wrapper around the append-style `Rosbag` builder —
    prefer `Rosbag` directly when producing messages on the go.
    """
    ts = typestore
    with Rosbag(path, epoch=rec["epoch"], typestore=ts, compression=compression) as bag:
        bag.append(META_TOPIC, 0.0, latching=True, msg_type="missionviz_msgs/RecordingMeta",
                   fields=meta_fields(rec))
        for ev in rec.get("events", []):
            bag.append(EVENTS_TOPIC, float(ev["t"]), msg_type="missionviz_msgs/Event",
                       fields=event_fields(ev))
        for obj in rec.get("objects", []):
            for sample in obj.get("samples", []):
                bag.append(OBJECTS_TOPIC, float(sample["t"]), msg_type="missionviz_msgs/Object",
                           fields=object_fields(obj, sample))
            conn = obj.get("connections")
            if conn:
                for t, paths in zip(conn["t"], conn["topics"]):
                    bag.append(connections_topic(obj["id"]), float(t),
                               msg_type="missionviz_msgs/TopicList",
                               fields={"topics": [normalize_path(p) for p in paths]})
        for topic in rec.get("topics", []):
            tpath = normalize_path(topic["path"])
            series = {k: v for k, v in topic["series"].items() if k != "t"}
            if topic["type"] in ("ephemeris", "relative_state"):
                # New types carry Header.frame_id as a series column.  In
                # particular, do not pass Ephemeris' numeric `frame` column
                # twice through the legacy header-frame keyword.
                series.setdefault("frame_id", topic.get("frame", ""))
                bag.append_series(tpath, ROS_TYPE_FOR_KIND[topic["type"]],
                                  t=topic["series"]["t"], **series)
            else:
                bag.append_series(tpath, ROS_TYPE_FOR_KIND[topic["type"]],
                                  frame=topic.get("frame", ""),
                                  t=topic["series"]["t"], **series)
    return Path(path)
