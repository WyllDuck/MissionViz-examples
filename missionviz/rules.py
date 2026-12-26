"""MissionViz generation rules — policed by the orchestrator before writing.

Each Rule is a class (inherit from `Rule` to add your own); `check()` returns
the violations it finds. The orchestrator runs every rule and fails fast with
one report listing all violations — user errors are never corrected silently,
and nothing is written when a rule fails.

The rules encode the recording format agreed for schema 3.0-bag:
- data topics live under their OWN structure, never under the reserved /mviz/
  namespace (ReservedNamespaceRule)
- object positions are only the two missionviz messages (EphemerisSample /
  RelativeState) — never NavSatFix; abstract objects have no position and no
  geometry, real objects need one (PositionRule, GeometryRule)
- the object tree (MissionObject.parent) is distinct from the position/TF
  tree (RelativePosition reference_id/target_id); parents must exist and be
  acyclic (ObjectTreeRule, PositionRule)
- topic membership goes through the per-object connections and must reference
  declared topics; a topic may connect to several objects (ConnectionRule)
- state is active/deactivated (StateRule); everything stays inside the
  recording's time bounds and series are time-ordered (LifecycleRule)
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass

from missionviz_msgs.bagio import MARKER_TYPES, normalize_path
from missionviz_msgs.types import epoch_to_ns

from .model import (Recording, Position, EphemerisPosition, RelativePosition,
                    Geometry, PrimitiveGeometry, MeshGeometry, State)


@dataclass
class Violation:
    """One rule violation found in the user's data."""
    rule: str
    message: str

    def __str__(self):
        return f"[{self.rule}] {self.message}"


class Rule(ABC):
    """Base class for generation rules — inherit and implement check()."""

    name = "rule"

    @abstractmethod
    def check(self, rec: Recording) -> list[Violation]:
        """Return every violation of this rule found in `rec`."""
        raise NotImplementedError


def _violation(rule: Rule, message: str) -> Violation:
    return Violation(rule.name, message)


class ReservedNamespaceRule(Rule):
    """Data topics never use the reserved /mviz/ namespace; object ids are
    safe path segments (they appear in reserved topic paths)."""

    name = "reserved-namespace"
    RESERVED = "/mviz"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        for t in rec.topics:
            p = normalize_path(t.path)
            if p == self.RESERVED or p.startswith(self.RESERVED + "/"):
                out.append(_violation(self, f"data topic {p!r} uses the reserved /mviz/ "
                                            f"namespace — data topics must live under their own structure"))
        for o in rec.objects:
            if not o.id or "/" in o.id:
                out.append(_violation(self, f"object id {o.id!r} must be non-empty and contain no '/' "
                                            f"(it is used in reserved topic paths)"))
        return out


class PositionRule(Rule):
    """Positions are only the two missionviz messages; abstract objects have
    none; relative edges reference existing objects (the TF tree)."""

    name = "position"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        ids = {o.id for o in rec.objects}
        for o in rec.objects:
            if not o.snapshots:
                out.append(_violation(self, f"object {o.id!r} has no snapshots — objects are a "
                                             f"time series on /mviz/objects"))
            for s in o.snapshots:
                pos = s.position
                if pos is None:
                    continue  # abstract snapshot — allowed
                if not isinstance(pos, Position):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: position must be a "
                                                f"Position (EphemerisPosition/RelativePosition) — "
                                                f"NavSatFix is not a valid object position"))
                    continue
                if isinstance(pos, RelativePosition):
                    if not pos.reference_id or not pos.target_id:
                        out.append(_violation(self, f"object {o.id!r} @ t={s.t}: relative position "
                                                    f"needs reference_id and target_id"))
                    else:
                        if pos.reference_id not in ids:
                            out.append(_violation(self, f"object {o.id!r} @ t={s.t}: reference_id "
                                                        f"{pos.reference_id!r} is not an object in this "
                                                        f"recording (unknown TF parent)"))
                        if pos.target_id != o.id:
                            out.append(_violation(self, f"object {o.id!r} @ t={s.t}: target_id "
                                                        f"{pos.target_id!r} must be the object itself"))
        for ev in rec.events:
            if ev.position is not None and not isinstance(ev.position, Position):
                out.append(_violation(self, f"event {ev.name!r} @ t={ev.t}: position must be a "
                                            f"Position instance"))
        return out


class ObjectTreeRule(Rule):
    """The object tree (parent) must reference existing objects, never itself,
    and never cycle — it is distinct from the position/TF tree."""

    name = "object-tree"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        ids = {o.id for o in rec.objects}
        parent_of = {o.id: (o.parent or "") for o in rec.objects}
        for o in rec.objects:
            parent = parent_of[o.id]
            if parent and parent not in ids:
                out.append(_violation(self, f"object {o.id!r} has unknown parent {parent!r}"))
            if parent == o.id:
                out.append(_violation(self, f"object {o.id!r} is its own parent"))
        for oid in ids:
            seen = set()
            cur = oid
            while parent_of.get(cur):
                cur = parent_of[cur]
                if cur in seen or cur == oid:
                    out.append(_violation(self, f"object tree cycle involving {oid!r}"))
                    break
                seen.add(cur)
        return out


class ConnectionRule(Rule):
    """Topic connections must reference declared data topics (a topic may
    connect to several objects)."""

    name = "connections"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        declared = {normalize_path(t.path) for t in rec.topics}
        for o in rec.objects:
            for t, paths in o.connections:
                for p in paths:
                    if normalize_path(p) not in declared:
                        out.append(_violation(self, f"object {o.id!r} @ t={t} connects to undeclared "
                                                    f"topic {p!r}"))
        return out


class GeometryRule(Rule):
    """Geometry is an RViz-style marker: a supported primitive or a mesh file
    address; abstract objects (no position) carry no geometry."""

    name = "geometry"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        for o in rec.objects:
            abstract = all(s.position is None for s in o.snapshots)
            for s in o.snapshots:
                g = s.geometry
                if g is None:
                    continue
                if abstract:
                    out.append(_violation(self, f"abstract object {o.id!r} @ t={s.t} must not carry "
                                                f"geometry (no position on the map)"))
                if not isinstance(g, Geometry):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: geometry must be a "
                                                f"Geometry (PrimitiveGeometry/MeshGeometry)"))
                    continue
                if isinstance(g, MeshGeometry):
                    if not g.mesh_resource:
                        out.append(_violation(self, f"object {o.id!r} @ t={s.t}: mesh geometry needs "
                                                    f"a mesh_resource file address"))
                elif isinstance(g, PrimitiveGeometry):
                    if g.marker_type not in MARKER_TYPES:
                        out.append(_violation(self, f"object {o.id!r} @ t={s.t}: unknown marker type "
                                                    f"{g.marker_type!r} (one of {sorted(MARKER_TYPES)})"))
                if len(g.scale) != 3 or any(v <= 0 for v in g.scale):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: scale must be 3 positive "
                                                f"numbers (metres)"))
                if len(g.color) not in (3, 4) or any(not 0.0 <= v <= 1.0 for v in g.color):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: color must be 3-4 "
                                                f"components in [0, 1] (RGBA)"))
        return out


class StateRule(Rule):
    """Snapshot state is active (0) or deactivated (1) — nothing else."""

    name = "state"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        for o in rec.objects:
            for s in o.snapshots:
                if int(s.state) not in (int(State.ACTIVE), int(State.DEACTIVATED)):
                    out.append(_violation(self, f"object {o.id!r} @ t={s.t}: invalid state "
                                                f"{s.state!r} (ACTIVE=0 / DEACTIVATED=1)"))
        return out


class LifecycleRule(Rule):
    """Everything stays inside the recording's time bounds; series are
    time-ordered; the epoch is valid ISO-8601 UTC."""

    name = "lifecycle"

    def check(self, rec: Recording) -> list[Violation]:
        out = []
        dur = rec.duration_s
        try:
            epoch_to_ns(rec.epoch)
        except Exception:
            out.append(_violation(self, f"epoch {rec.epoch!r} is not valid ISO-8601 UTC"))
        if dur <= 0:
            out.append(_violation(self, f"duration_s must be positive, got {dur}"))

        def in_bounds(t, what):
            if not 0.0 <= float(t) <= dur:
                out.append(_violation(self, f"{what} @ t={t} is outside [0, {dur}] s"))

        for ev in rec.events:
            in_bounds(ev.t, f"event {ev.name!r}")
        for seg in rec.segments:
            if not 0.0 <= seg.t_start <= seg.t_end <= dur:
                out.append(_violation(self, f"segment {seg.name!r} bounds [{seg.t_start}, {seg.t_end}] "
                                            f"must satisfy 0 <= t_start <= t_end <= {dur}"))
        for t in rec.topics:
            if not 0.0 <= t.t_start <= t.t_end <= dur:
                out.append(_violation(self, f"topic {t.path!r} bounds [{t.t_start}, {t.t_end}] must "
                                            f"satisfy 0 <= t_start <= t_end <= {dur}"))
            ts = list(t.series["t"])
            if not ts:
                out.append(_violation(self, f"topic {t.path!r} has an empty series"))
                continue
            if any(b < a for a, b in zip(ts, ts[1:])):
                out.append(_violation(self, f"topic {t.path!r} series times must be non-decreasing"))
            in_bounds(ts[0], f"topic {t.path!r} first sample")
            in_bounds(ts[-1], f"topic {t.path!r} last sample")
        for o in rec.objects:
            for s in o.snapshots:
                in_bounds(s.t, f"object {o.id!r} snapshot")
            for t, _ in o.connections:
                in_bounds(t, f"object {o.id!r} connection")
        return out
