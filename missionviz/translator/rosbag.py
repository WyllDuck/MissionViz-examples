"""Append-style ROS1 .bag builder (rosbag1, lz4) — the "producer" API.

Part of the missionviz module's translator/ subfolder (the rosbag-writing
code); the message definitions it serializes live in missionviz_msgs
(msg/ + types.py + matrix.py).

    from missionviz.translator import Rosbag

    with Rosbag("out.bag", epoch="2026-01-01T00:00:00Z") as bag:
        bag.append("/mviz/meta", t=0.0, latching=True,
                   msg_type="missionviz_msgs/RecordingMeta",
                   fields={"name": "demo", ...})            # plain dicts; nested
                                                            # msg fields recurse
        for t, v in zip(ts, values):
            bag.append("/mviz/vehicle/speed", t=t, msg_type="std_msgs/Float64",
                       fields={"data": v})
        # or a whole series at once:
        bag.append_series("/mviz/vehicle/speed", "std_msgs/Float64", t=ts, v=values)
    # the .bag appears atomically when the context exits (tmp file + rename)

- `t` is seconds since the recording epoch (converted to bag nanoseconds).
- If the message type has a `header` field, `header.stamp` is filled from `t`
  automatically (unless you pass one yourself).
- `latching=True` marks the connection latched (rostopic pub -l style); it only
  matters on the first append of a topic.
- Messages can also be passed as ready-made rosbags message objects (`msg=`).
- The file is written incrementally to `<path>.tmp` and atomically renamed on
  close, so a crash never leaves a half-written bag, and readers never see a
  partially written file.
"""

import os
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Writer
from rosbags.typesys.base import Nodetype

from missionviz_msgs.types import get_typestore, cdr, ros1, epoch_to_ns
from missionviz_msgs.matrix import MATRIX_ROS_TYPE, matrix_fields

__all__ = ["Rosbag", "build_msg"]


_NP_DTYPE = {"float64": np.float64, "float32": np.float32, "int8": np.int8, "uint8": np.uint8,
             "int16": np.int16, "uint16": np.uint16, "int32": np.int32, "uint32": np.uint32,
             "int64": np.int64, "uint64": np.uint64, "bool": np.bool_, "byte": np.int8, "char": np.uint8}


def _base_default(base):
    if base == "string":
        return ""
    if base == "bool":
        return False
    if base in ("float32", "float64"):
        return 0.0
    return 0


def _default(ts, nt, arg):
    """Default value for a field given its (nodetype, arg) spec."""
    if nt == Nodetype.BASE:
        return _base_default(arg[0])
    if nt == Nodetype.NAME:
        return build_msg(ts, arg, {})
    if nt == Nodetype.ARRAY:
        (st, sn), num = arg
        if st == Nodetype.BASE and sn[0] in _NP_DTYPE:
            return np.zeros(num, dtype=_NP_DTYPE[sn[0]])  # fixed numeric arrays need ndarray
        return [_default(ts, st, sn) for _ in range(num)]
    if nt == Nodetype.SEQUENCE:
        return []
    raise ValueError(f"unknown nodetype {nt}")


def _coerce(ts, nt, arg, value):
    if nt == Nodetype.BASE:
        return value
    if nt == Nodetype.NAME:
        if hasattr(value, "__msgtype__"):  # already a message object
            return value
        return build_msg(ts, arg, value)
    if nt in (Nodetype.ARRAY, Nodetype.SEQUENCE):
        (st, sn), num = arg
        if st == Nodetype.BASE:
            if sn[0] in _NP_DTYPE and not isinstance(value, np.ndarray):
                return np.asarray(value, dtype=_NP_DTYPE[sn[0]])
            return list(value)
        return [build_msg(ts, sn, v) for v in value]
    raise ValueError(f"unknown nodetype {nt}")


def build_msg(ts, msg_type, fields: dict):
    """Instantiate a rosbags message class from plain Python values.

    `fields` may contain plain dicts/lists for nested message fields — they
    are converted recursively. Missing fields get type defaults (0, "", ...).
    """
    typename = cdr(msg_type)
    cls = ts.types[typename]
    kwargs = {}
    for entry in ts.fielddefs[typename][1]:
        name, spec = entry[0], entry[1]
        nt, arg = spec
        if name in fields:
            kwargs[name] = _coerce(ts, nt, arg, fields[name])
        else:
            kwargs[name] = _default(ts, nt, arg)
    return cls(**kwargs)


def _metadata_column(columns, name, n, default=0, *, string=False):
    """Return a scalar-or-per-sample metadata column as n values.

    The browser sends metadata either as one scalar for the whole series or as
    one value per sample.  A one-element sequence is treated as a scalar too,
    which is useful for numpy/JSON producers that retain a singleton axis.
    """
    value = columns.get(name, default)
    if value is None:
        value = default
    if n == 0:
        return [] if string else np.asarray([], dtype=float)
    if isinstance(value, np.ndarray) and value.ndim == 0:
        value = value.item()
    if isinstance(value, (str, bytes)) or np.isscalar(value):
        values = [value] * n
    else:
        try:
            values = list(value)
        except TypeError:
            values = [value] * n
        if len(values) == 1 and n > 1:
            values = values * n
        if len(values) != n:
            raise ValueError(f"append_series: column {name!r} has {len(values)} values, expected {n}")
    if string:
        return ["" if v is None else str(v) for v in values]
    return np.asarray([0 if v is None else v for v in values], dtype=float)


def _numeric_matrix(columns, name, n, width):
    """Return an Nx`width` float matrix, defaulting an omitted column to zeros."""
    value = columns.get(name)
    if value is None or n == 0:
        return np.zeros((n, width), dtype=float)
    try:
        arr = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"append_series: column {name!r} must be numeric") from exc
    if arr.ndim == 1:
        if arr.size == width:
            # A single vector is a convenient scalar-like broadcast.  Also
            # accept flattened Nx`width` data from array-oriented producers.
            arr = np.repeat(arr.reshape(1, width), n, axis=0)
        elif arr.size == n * width:
            arr = arr.reshape(n, width)
        else:
            raise ValueError(f"append_series: column {name!r} must have shape ({n}, {width})")
    elif arr.ndim == 2:
        if arr.shape == (1, width) and n > 1:
            arr = np.repeat(arr, n, axis=0)
        elif arr.shape != (n, width):
            raise ValueError(f"append_series: column {name!r} must have shape ({n}, {width})")
    else:
        raise ValueError(f"append_series: column {name!r} must have shape ({n}, {width})")
    return np.ascontiguousarray(arr, dtype=float)


def _matrix_samples(columns, n):
    """Normalize scalar-like matrix input to one rectangular matrix per sample.

    A flat vector or a single 2-D matrix broadcasts across the time column.
    A 3-D array (or a ragged list of matrices) supplies one matrix per sample.
    """
    if n == 0:
        return []
    value = columns.get("v", columns.get("matrices"))
    if value is None:
        raise ValueError("append_series: matrix topics need a v column")
    try:
        arr = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        arr = None
    if arr is not None:
        if arr.ndim == 1:
            samples = [arr.reshape(1, -1)]
        elif arr.ndim == 2:
            samples = [arr]
        elif arr.ndim == 3:
            samples = list(arr)
        else:
            raise ValueError("append_series: matrix v must have 1, 2, or 3 dimensions")
    else:
        samples = list(value)
    if len(samples) == 1 and n > 1:
        samples = samples * n
    if len(samples) != n:
        raise ValueError(f"append_series: matrix column has {len(samples)} samples, expected {n}")
    out = []
    for sample in samples:
        matrix = np.asarray(sample, dtype=float)
        if matrix.ndim == 1:
            matrix = matrix.reshape(1, -1)
        if matrix.ndim != 2:
            raise ValueError("append_series: every matrix sample must be two-dimensional")
        out.append(matrix)
    return out


def _matrix_label_samples(value, n, name):
    """Broadcast common labels or accept one string list per matrix sample."""
    if n == 0:
        return []
    if value is None:
        return [[] for _ in range(n)]
    if isinstance(value, np.ndarray):
        value = value.tolist()
    seq = list(value)
    if not seq:
        return [[] for _ in range(n)]
    if all(isinstance(v, str) for v in seq):
        return [list(seq) for _ in range(n)]
    if len(seq) == 1 and n > 1:
        seq = seq * n
    if len(seq) != n:
        raise ValueError(f"append_series: {name} has {len(seq)} samples, expected {n}")
    return [[] if labels is None else [str(v) for v in labels] for labels in seq]


def _frame_id_shorthand(value):
    """Whether an Ephemeris `frame` argument is legacy header-frame shorthand."""
    if not isinstance(value, str) or not value:
        return False
    try:
        int(value)
    except ValueError:
        return True
    return False


class Rosbag:
    """Append-style ROS1 bag writer. Use as a context manager."""

    def __init__(self, path, epoch=None, typestore=None, compression="lz4"):
        self.path = Path(path)
        self.tmp_path = self.path.with_name(self.path.name + ".tmp")
        self.ts = typestore or get_typestore()
        self.epoch_ns = epoch_to_ns(epoch) if epoch else 0
        self.compression = compression
        self._writer = None
        self._connections = {}  # topic -> Connection
        self._latching = {}    # topic -> bool (applied at connection creation)
        self.n_messages = 0

    # ---------------- context manager ----------------

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.tmp_path.exists():
            self.tmp_path.unlink()
        w = Writer(self.tmp_path)
        if self.compression == "lz4":
            w.set_compression(Writer.CompressionFormat.LZ4)
        elif self.compression == "bz2":
            w.set_compression(Writer.CompressionFormat.BZ2)
        w.open()
        self._writer = w
        return self

    def __exit__(self, exc_type, exc, tb):
        try:
            if self._writer is not None:
                self._writer.close()  # writes the index
        finally:
            self._writer = None
        if exc_type is None:
            os.replace(self.tmp_path, self.path)  # atomic publish
        elif self.tmp_path.exists():
            self.tmp_path.unlink()  # failed run: no half-written bag
        return False

    # ---------------- appending ----------------

    def _connection(self, topic, msg_type, latching):
        conn = self._connections.get(topic)
        if conn is None:
            conn = self._writer.add_connection(topic, cdr(msg_type), typestore=self.ts,
                                               latching=1 if latching else None)
            self._connections[topic] = conn
        elif cdr(conn.msgtype) != cdr(msg_type):
            raise ValueError(f"topic {topic} already registered as {ros1(conn.msgtype)}, "
                             f"cannot append {ros1(cdr(msg_type))}")
        return conn

    def append(self, topic, t, *, msg_type=None, fields=None, msg=None, latching=False, frame="") -> None:
        """Append one message at time `t` (s since epoch) on `topic`."""
        if self._writer is None:
            raise RuntimeError("Rosbag is not open (use `with Rosbag(...) as bag:`)")
        if msg is not None:
            msg_type = getattr(msg, "__msgtype__", msg_type)
            obj = msg
        else:
            if msg_type is None:
                raise ValueError("append() needs msg_type+fields or a msg object")
            obj = build_msg(self.ts, msg_type, fields or {})
        # auto-fill header.stamp from t when the type has a header and none was given
        if fields is not None and "header" not in fields and hasattr(obj, "header") and hasattr(obj.header, "stamp"):
            Time = self.ts.types["builtin_interfaces/msg/Time"]
            ns = self.epoch_ns + int(round(float(t) * 1e9))
            sec, nsec = divmod(ns, 10**9)
            obj.header.stamp = Time(sec=sec, nanosec=nsec)
            if frame and not obj.header.frame_id:
                obj.header.frame_id = frame
        conn = self._connection(topic, msg_type, latching)
        ns = self.epoch_ns + int(round(float(t) * 1e9))
        self._writer.write(conn, ns, self.ts.serialize_ros1(obj, conn.msgtype))
        self.n_messages += 1

    def append_series(self, topic, ros_type, *, t, frame="", latching=False, **columns) -> None:
        """Append a whole series. Columns per type:
        NavSatFix: lat, lon, alt · QuaternionStamped: q (rows [w,x,y,z]) ·
        Float64: v · String: v (strings) · Float64MultiArray: v as one matrix
        or one matrix per sample, with optional row_labels/column_labels.

        EphemerisSample accepts position/velocity/acceleration as Nx3 matrices,
        numeric frame/time_system metadata, and string center_body/propagator/
        object_id/frame_id metadata. RelativeState accepts position/velocity/
        angular_velocity as Nx3, orientation as Nx4 [w,x,y,z], covariance as
        Nx36, numeric frame_type, and string reference_id/target_id/frame_id.
        Missing new-type numeric columns default to zero and strings to "".
        Scalar metadata is broadcast across the series.

        For EphemerisSample, the historical ``frame`` keyword denotes the
        numeric message enum; ``frame_id`` denotes Header.frame_id.  A
        non-numeric string passed as ``frame`` is accepted as legacy header
        frame shorthand. Other types retain the original ``frame`` meaning.
        """
        rt = ros1(cdr(ros_type))
        t = np.asarray(t, float)
        n = len(t)

        if rt == MATRIX_ROS_TYPE:
            matrices = _matrix_samples(columns, n)
            row_labels = _matrix_label_samples(columns.get("row_labels"), n, "row_labels")
            column_labels = _matrix_label_samples(columns.get("column_labels"), n, "column_labels")
            for i in range(n):
                fields = matrix_fields(matrices[i], row_labels[i], column_labels[i])
                self.append(topic, float(t[i]), msg_type=rt, fields=fields,
                            latching=latching and i == 0)
            return

        if rt == "missionviz_msgs/EphemerisSample":
            columns = dict(columns)
            header_frame_default = ""
            if _frame_id_shorthand(frame):
                header_frame_default = frame
                columns["frame"] = 0
            else:
                columns["frame"] = 0 if frame is None or (isinstance(frame, str) and not frame) else frame
            position = _numeric_matrix(columns, "position", n, 3)
            velocity = _numeric_matrix(columns, "velocity", n, 3)
            acceleration = _numeric_matrix(columns, "acceleration", n, 3)
            frames = _metadata_column(columns, "frame", n, 0)
            time_systems = _metadata_column(columns, "time_system", n, 0)
            frame_ids = _metadata_column(columns, "frame_id", n, header_frame_default, string=True)
            center_bodies = _metadata_column(columns, "center_body", n, "", string=True)
            propagators = _metadata_column(columns, "propagator", n, "", string=True)
            object_ids = _metadata_column(columns, "object_id", n, "", string=True)
            for i in range(n):
                fields = {
                    "position": {"x": float(position[i, 0]), "y": float(position[i, 1]), "z": float(position[i, 2])},
                    "velocity": {"x": float(velocity[i, 0]), "y": float(velocity[i, 1]), "z": float(velocity[i, 2])},
                    "acceleration": {"x": float(acceleration[i, 0]), "y": float(acceleration[i, 1]), "z": float(acceleration[i, 2])},
                    "frame": int(frames[i]),
                    "time_system": int(time_systems[i]),
                    "center_body": center_bodies[i],
                    "propagator": propagators[i],
                    "object_id": object_ids[i],
                }
                self.append(topic, float(t[i]), msg_type=rt, fields=fields,
                            latching=latching and i == 0, frame=frame_ids[i])
            return

        if rt == "missionviz_msgs/RelativeState":
            position = _numeric_matrix(columns, "position", n, 3)
            velocity = _numeric_matrix(columns, "velocity", n, 3)
            orientation = _numeric_matrix(columns, "orientation", n, 4)
            angular_velocity = _numeric_matrix(columns, "angular_velocity", n, 3)
            covariance = _numeric_matrix(columns, "covariance", n, 36)
            frame_types = _metadata_column(columns, "frame_type", n, 0)
            frame_ids = _metadata_column(columns, "frame_id", n, frame, string=True)
            reference_ids = _metadata_column(columns, "reference_id", n, "", string=True)
            target_ids = _metadata_column(columns, "target_id", n, "", string=True)
            Quat = self.ts.types[cdr("geometry_msgs/Quaternion")]
            for i in range(n):
                w, x, y, z = (float(v) for v in orientation[i])
                fields = {
                    "reference_id": reference_ids[i],
                    "target_id": target_ids[i],
                    "frame_type": int(frame_types[i]),
                    "position": position[i].tolist(),
                    "velocity": velocity[i].tolist(),
                    "orientation": Quat(x=x, y=y, z=z, w=w),
                    "angular_velocity": angular_velocity[i].tolist(),
                    "covariance": covariance[i].tolist(),
                }
                self.append(topic, float(t[i]), msg_type=rt, fields=fields,
                            latching=latching and i == 0, frame=frame_ids[i])
            return

        for i in range(n):
            ti = float(t[i])
            if rt == "sensor_msgs/NavSatFix":
                fields = {"latitude": float(columns["lat"][i]),
                          "longitude": float(columns["lon"][i]),
                          "altitude": float(columns["alt"][i])}
            elif rt == "geometry_msgs/QuaternionStamped":
                w, x, y, z = (float(c) for c in columns["q"][i])
                Quat = self.ts.types[cdr("geometry_msgs/Quaternion")]
                fields = {"quaternion": Quat(x=x, y=y, z=z, w=w)}
            elif rt == "std_msgs/Float64":
                fields = {"data": float(columns["v"][i])}
            elif rt == "std_msgs/String":
                fields = {"data": str(columns["v"][i])}
            else:
                raise ValueError(f"append_series: unsupported type {rt} on {topic}")
            self.append(topic, ti, msg_type=rt, fields=fields, latching=latching and i == 0, frame=frame)
