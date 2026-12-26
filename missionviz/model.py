"""Data model for building MissionViz recordings (schema 3.0-bag).

Users define a recording with these classes, then call `Recording.generate()`:
the orchestrator polices the MissionViz rules and the translator writes the
.bag file. The class hierarchies mirror the format rules:

- `Position`   — object/event positions; only the two missionviz position
                 messages are possible (`EphemerisPosition`, `RelativePosition`),
                 plus `NoPosition` for abstract objects. No NavSatFix here.
- `Geometry`   — RViz-style visualization_msgs/Marker geometry:
                 `PrimitiveGeometry` (cube/sphere/cylinder/...) or
                 `MeshGeometry` (MESH_RESOURCE file address).
- `Recordable` — base for timestamped entries (`Event`, `Snapshot`).

`to_dict()` on every class produces exactly the recording-dict shape the
translator's `write_bag()` consumes.
"""

from abc import ABC, abstractmethod
from enum import IntEnum

from missionviz_msgs.bagio import (STATE_ACTIVE, STATE_DEACTIVATED,
                                   POSITION_NONE, POSITION_EPHEMERIS, POSITION_RELATIVE,
                                   normalize_path)


class State(IntEnum):
    """Object snapshot state (missionviz_msgs/Object.state)."""
    ACTIVE = STATE_ACTIVE            # 0
    DEACTIVATED = STATE_DEACTIVATED  # 1 — kills the object at that instant


class PositionKind(IntEnum):
    """Object/event position kind (missionviz_msgs/Object.position_kind)."""
    NONE = POSITION_NONE          # 0 — abstract object, no position
    EPHEMERIS = POSITION_EPHEMERIS  # 1 — absolute EphemerisSample
    RELATIVE = POSITION_RELATIVE    # 2 — RelativeState in a reference frame


# ---------------------------------------------------------------------------
# Position hierarchy — only the two missionviz position messages are possible
# ---------------------------------------------------------------------------

class Position(ABC):
    """Base class for object/event positions."""

    kind: PositionKind = PositionKind.NONE

    @abstractmethod
    def to_dict(self):
        """Wire shape consumed by the translator's field builders."""
        raise NotImplementedError


class NoPosition(Position):
    """Abstract object/event: no position at all (never drawn on the map)."""

    kind = PositionKind.NONE

    def to_dict(self):
        return None


class EphemerisPosition(Position):
    """Absolute Cartesian state (missionviz_msgs/EphemerisSample)."""

    kind = PositionKind.EPHEMERIS

    def __init__(self, position, velocity=(0.0, 0.0, 0.0), acceleration=(0.0, 0.0, 0.0),
                 *, frame=1, time_system=0, center_body="EARTH", frame_id="ecef",
                 object_id="", propagator=""):
        self.position = tuple(float(v) for v in position)
        self.velocity = tuple(float(v) for v in velocity)
        self.acceleration = tuple(float(v) for v in acceleration)
        self.frame = int(frame)
        self.time_system = int(time_system)
        self.center_body = center_body
        self.frame_id = frame_id
        self.object_id = object_id
        self.propagator = propagator

    def to_dict(self):
        d = {"type": "ephemeris",
             "position": list(self.position),
             "velocity": list(self.velocity),
             "acceleration": list(self.acceleration),
             "frame": self.frame, "time_system": self.time_system,
             "center_body": self.center_body, "frame_id": self.frame_id,
             "object_id": self.object_id}
        if self.propagator:
            d["propagator"] = self.propagator
        return d


class RelativePosition(Position):
    """Position in another object's body frame (missionviz_msgs/RelativeState).

    `reference_id`/`target_id` form the position/TF tree — distinct from the
    object tree built by `MissionObject.parent`.
    """

    kind = PositionKind.RELATIVE

    def __init__(self, reference_id, target_id, position, velocity=(0.0, 0.0, 0.0),
                 orientation=(1.0, 0.0, 0.0, 0.0), *, frame_type=1, frame_id=None):
        self.reference_id = reference_id
        self.target_id = target_id
        self.position = tuple(float(v) for v in position)
        self.velocity = tuple(float(v) for v in velocity)
        self.orientation = tuple(float(v) for v in orientation)  # [w, x, y, z]
        self.frame_type = int(frame_type)
        self.frame_id = frame_id if frame_id is not None else f"{reference_id}_body"

    def to_dict(self):
        return {"type": "relative",
                "reference_id": self.reference_id, "target_id": self.target_id,
                "frame_type": self.frame_type, "frame_id": self.frame_id,
                "position": list(self.position),
                "velocity": list(self.velocity),
                "orientation": list(self.orientation)}


# ---------------------------------------------------------------------------
# Geometry hierarchy — RViz-style visualization_msgs/Marker
# ---------------------------------------------------------------------------

class Geometry(ABC):
    """Base class for object geometry (visualization_msgs/Marker)."""

    @abstractmethod
    def to_dict(self) -> dict:
        raise NotImplementedError

    @staticmethod
    def _pose_dict(pose):
        pose = pose or {}
        return {"position": [float(v) for v in pose.get("position", (0.0, 0.0, 0.0))],
                "orientation": [float(v) for v in pose.get("orientation", (1.0, 0.0, 0.0, 0.0))]}


class PrimitiveGeometry(Geometry):
    """Basic geometry defined with ROS messages: cube, sphere, cylinder, ..."""

    def __init__(self, marker_type="cube", scale=(1.0, 1.0, 1.0), color=(1.0, 1.0, 1.0, 1.0),
                 pose=None, ns="", id=0, text=""):
        self.marker_type = marker_type
        self.scale = tuple(float(v) for v in scale)
        self.color = tuple(float(v) for v in color)
        self.pose = pose
        self.ns = ns
        self.id = int(id)
        self.text = text

    def to_dict(self):
        d = {"type": self.marker_type,
             "scale": list(self.scale), "color": list(self.color),
             "pose": self._pose_dict(self.pose),
             "ns": self.ns, "id": self.id}
        if self.text:
            d["text"] = self.text
        return d


class MeshGeometry(Geometry):
    """MESH_RESOURCE marker — an address to a mesh file (glTF/GLB render directly
    in the app; STL/DAE addresses are stored but need external conversion)."""

    def __init__(self, mesh_resource, scale=(1.0, 1.0, 1.0), color=(1.0, 1.0, 1.0, 1.0),
                 pose=None, ns="", id=0):
        self.mesh_resource = mesh_resource
        self.scale = tuple(float(v) for v in scale)
        self.color = tuple(float(v) for v in color)
        self.pose = pose
        self.ns = ns
        self.id = int(id)

    def to_dict(self):
        return {"type": "mesh", "mesh_resource": self.mesh_resource,
                "scale": list(self.scale), "color": list(self.color),
                "pose": self._pose_dict(self.pose),
                "ns": self.ns, "id": self.id}


# ---------------------------------------------------------------------------
# Recording entries
# ---------------------------------------------------------------------------

class Recordable(ABC):
    """Base for timestamped recording entries."""

    def __init__(self, t):
        self.t = float(t)

    @abstractmethod
    def to_dict(self) -> dict:
        raise NotImplementedError


class Event(Recordable):
    """One missionviz_msgs/Event on the reserved /mviz/events topic."""

    def __init__(self, t, name, kind="", payload=None, position=None):
        super().__init__(t)
        self.name = name
        self.kind = kind
        self.payload = dict(payload) if payload else {}
        self.position = position  # Position instance or None

    def to_dict(self):
        d = {"t": self.t, "name": self.name, "kind": self.kind, "payload": self.payload}
        if self.position is not None:
            d["position"] = self.position.to_dict()
        return d


class Segment:
    """A named mission phase, carried in the latched RecordingMeta."""

    def __init__(self, name, t_start, t_end):
        self.name = name
        self.t_start = float(t_start)
        self.t_end = float(t_end)

    def to_dict(self):
        return {"name": self.name, "t_start": self.t_start, "t_end": self.t_end}


class DataTopic:
    """A free-form data topic under its OWN structure (never under /mviz/).

    `kind` selects the display kind and ROS message type (scalar, text,
    position_lla, quaternion, matrix, ephemeris, relative_state); `series` is
    a dict with a "t" column plus the value columns (numpy arrays welcome).
    """

    KINDS = ("position_lla", "quaternion", "scalar", "text", "matrix",
             "ephemeris", "relative_state")

    def __init__(self, path, kind, series, *, name="", units="", frame="",
                 t_start=None, t_end=None, const=False, interp="", max_points=0):
        if kind not in self.KINDS:
            raise ValueError(f"unknown topic kind {kind!r} (one of {self.KINDS})")
        if "t" not in series:
            raise ValueError(f"topic {path!r}: series needs a 't' column")
        self.path = normalize_path(path)
        self.kind = kind
        self.name = name
        self.units = units
        self.frame = frame
        self.series = series
        t = series["t"]
        self.t_start = float(t_start if t_start is not None else min(t))
        self.t_end = float(t_end if t_end is not None else max(t))
        self.const = bool(const)
        self.interp = interp
        self.max_points = int(max_points)

    def to_dict(self):
        return {"path": self.path, "name": self.name, "type": self.kind,
                "units": self.units, "frame": self.frame,
                "t_start": self.t_start, "t_end": self.t_end,
                "const": self.const, "interp": self.interp,
                "max_points": self.max_points, "series": self.series}


class Snapshot(Recordable):
    """One missionviz_msgs/Object snapshot of an object at time `t`."""

    def __init__(self, t, position=None, geometry=None, state=State.ACTIVE,
                 label=None, parent=None):
        super().__init__(t)
        self.position = position    # Position instance or None (abstract)
        self.geometry = geometry    # Geometry instance or None
        self.state = State(state)
        self.label = label
        self.parent = parent

    def to_dict(self):
        d = {"t": self.t, "state": int(self.state),
             "position": self.position.to_dict() if self.position is not None else None,
             "geometry": self.geometry.to_dict() if self.geometry is not None else None}
        if self.label is not None:
            d["label"] = self.label
        if self.parent is not None:
            d["parent"] = self.parent
        return d


class MissionObject:
    """An object: a time series of snapshots on /mviz/objects, plus its
    topic connections on the reserved /mviz/objects/<id>/topics subtopic.

    `parent` builds the OBJECT tree (labels/ownership) — not the position/TF
    tree, which comes from RelativePosition reference_id/target_id.
    """

    def __init__(self, id, label=None, parent=None):
        self.id = id
        self.label = label if label is not None else id
        self.parent = parent if parent is not None else ""
        self.snapshots: list[Snapshot] = []
        self.connections: list[tuple[float, list[str]]] = []

    def add_snapshot(self, t, position=None, geometry=None, state=State.ACTIVE,
                     label=None, parent=None) -> Snapshot:
        snap = Snapshot(t, position=position, geometry=geometry, state=state,
                        label=label, parent=parent)
        self.snapshots.append(snap)
        return snap

    def connect(self, t, *paths) -> None:
        """Connect data topics to this object at time `t` (TopicList)."""
        self.connections.append((float(t), [normalize_path(p) for p in paths]))

    def to_dict(self):
        d = {"id": self.id, "label": self.label, "parent": self.parent or None,
             "samples": [s.to_dict() for s in self.snapshots]}
        if self.connections:
            d["connections"] = {"t": [t for t, _ in self.connections],
                                "topics": [list(paths) for _, paths in self.connections]}
        return d


# ---------------------------------------------------------------------------
# The recording
# ---------------------------------------------------------------------------

class Recording:
    """A MissionViz recording (schema 3.0-bag): the user-facing data container.

    Define the data with the add_* methods, then call `generate()` — the
    orchestrator polices the MissionViz rules and the translator writes the
    .bag file.
    """

    SCHEMA_VERSION = "3.0-bag"

    def __init__(self, name, epoch, duration_s):
        self.name = name
        self.epoch = epoch              # ISO-8601 UTC; t = 0 is the epoch
        self.duration_s = float(duration_s)
        self.events: list[Event] = []
        self.segments: list[Segment] = []
        self.topics: list[DataTopic] = []
        self.objects: list[MissionObject] = []

    # -- construction --------------------------------------------------------
    def add_event(self, event: Event) -> Event:
        self.events.append(event)
        return event

    def add_segment(self, segment: Segment) -> Segment:
        self.segments.append(segment)
        return segment

    def add_topic(self, topic: DataTopic) -> DataTopic:
        self.topics.append(topic)
        return topic

    def add_object(self, obj: MissionObject) -> MissionObject:
        self.objects.append(obj)
        return obj

    def object(self, object_id: str) -> MissionObject:
        """Look up an object by id (raises KeyError if absent)."""
        for o in self.objects:
            if o.id == object_id:
                return o
        raise KeyError(object_id)

    # -- output --------------------------------------------------------------
    def to_dict(self) -> dict:
        """The recording-dict shape consumed by the translator's write_bag()."""
        return {"schema_version": self.SCHEMA_VERSION,
                "name": self.name, "epoch": self.epoch,
                "duration_s": float(self.duration_s),
                "events": [e.to_dict() for e in self.events],
                "segments": [s.to_dict() for s in self.segments],
                "topics": [t.to_dict() for t in self.topics],
                "objects": [o.to_dict() for o in self.objects]}

    def generate(self, out_path, *, orchestrator=None):
        """Police the rules, then translate this recording to a .bag file.

        Raises RuleViolationError (nothing is written) if any rule fails.
        Pass a custom `orchestrator` (Orchestrator subclass) to change the
        rule set or the translator.
        """
        from .orchestrator import MissionVizOrchestrator
        orch = orchestrator if orchestrator is not None else MissionVizOrchestrator()
        return orch.generate(self, out_path)
