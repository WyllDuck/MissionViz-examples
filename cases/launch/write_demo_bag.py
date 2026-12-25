"""Generate the invented multi-part launch recording as schema 3.0-bag.

    python cases/launch/make_bag.py
        -> data/recordings/invented-ascent-multipart.bag

The missionviz_msgs package lives at this repository's root, so generation is
standalone. Set MVIZ_APP_ROOT to the MissionViz checkout when running
standalone (output defaults to its data/recordings); set MVIZ_BAG_OUT to
override the output recording path.

The scenario, trajectory/orbit mathematics, events, segments, and telemetry
series are retained from the original demo. The emission layer is now
object-based: absolute and relative positions are carried by full Object
snapshots on /mviz/objects, while telemetry lives in a FLAT catalog of
free-form data topics outside the reserved /mviz/ namespace. Objects connect
to those topics through /mviz/objects/<id>/topics TopicList messages; a topic
may be connected to several objects.

The internal _build_legacy_demo_recording() function is deliberately retained
as the mathematical/data source. build_demo_recording() converts that source
to the recording dict accepted by missionviz_msgs.bagio.write_bag(), and main()
publishes the resulting ROS1/lz4 bag atomically. Position snapshots are
resampled to a deterministic 1 Hz grid. Original high-rate ephemeris series
are retained as /ephemeris/<object> data topics for lossless compatibility;
the reader additionally serves each intrinsic snapshot position as the virtual
/mviz/objects/<id>/position topic. Legacy NavSatFix position topics are
dropped, and bay/antenna relative position is represented by RELATIVE
snapshots rather than duplicate /tf data topics. The other original
relative-state edge series are retained as /tf/<object> data topics.

Scenario (all invented, plausible-looking):
  - stage 1 (booster) burns 0-150 s, MECO-1, staging at 152 s; the booster then
    does a retrograde flip and falls back toward a drone ship at sea (impact ~481 s)
  - stage 2 burns 154-450 s; fairing halves separate at 200 s and tumble down
  - kick stage burns 460-520 s; SECO at 520 s; the satellite separates and spins up
  - a drone ship waits at the booster splashdown point; a control center sits
    next to the launch pad

The object tree is intentionally not identical to the TF tree: antenna is a
child of electronics_bay and satellite is a child of kick_stage, while their
relative TF references remain vehicle where required. telecom_net and
electrical_grid are abstract objects (snapshots without position or geometry)
and demonstrate aggregate/shared topic connections. Launch site 0 N, 52.78 W.
"""

import math
import os
import sys
from pathlib import Path

import numpy as np

# missionviz_msgs/ lives at this repository's root (message definitions +
# rosbag generation code).  Keep direct execution and standalone imports
# working as well, without changing the caller's path.  The output defaults to
# the MissionViz app's data/recordings when this repo is mounted as
# <MissionViz>/generator; MVIZ_APP_ROOT overrides the app checkout.
_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
_APP_ROOT = Path(os.environ.get("MVIZ_APP_ROOT", str(_REPO_ROOT.parent))).resolve()

from missionviz_msgs.bagio import write_bag

DT = 0.5          # s
T = 6000.0        # s, recording duration (ascent ~520 s + ~1.1 orbits after SECO)
LAT0, LON0 = 0.0, -52.78
M_PER_DEG = 111_320.0
EPOCH = "2026-01-01T08:30:00Z"
EPOCH_HOUR = 8.5     # UTC hour in EPOCH; included in the solar hour angle
MU = 3.986004418e14   # m^3/s^2, Earth gravitational parameter (two-body orbit)
E2 = 6.69437999014e-3  # WGS84 first eccentricity squared

_DEFAULT_OUT = _APP_ROOT / "data" / "recordings" / "invented-ascent-multipart.bag"
OUT = Path(os.environ.get("MVIZ_BAG_OUT", str(_DEFAULT_OUT)))

# Vehicle keyframes: (t_s, alt_m, downrange_m, speed_mps)
KF = [
    (0,   0,        0,         0),
    (10,  1_200,    50,        150),
    (60,  25_000,   3_000,     900),
    (150, 90_000,   55_000,    2_200),   # MECO-1
    (152, 92_000,   57_000,    2_200),
    (154, 94_000,   59_000,    2_250),   # stage 2 ignition
    (200, 125_000,  160_000,   3_100),   # fairing separation
    (300, 165_000,  500_000,   4_300),
    (450, 195_000,  1_500_000, 5_600),   # MECO-2
    (460, 198_000,  1_580_000, 5_700),   # kick ignition
    (520, 300_000,  2_400_000, 7_730),   # SECO: ~circular 300 km orbit (v_circ = 7.73 km/s)
]


def rnd(arr):
    return [round(float(x), 3) for x in arr]


def rnd6(arr):
    """Array-aware rounding to ~6 decimals, preserving shape.

    Unlike the legacy scalar rnd() (3 decimals, 1-D only), this keeps full
    numeric precision on NxM series (ECEF metres, quaternions, ...).
    """
    return np.round(np.asarray(arr, dtype=float), 6).tolist()


def trim(t, *arrs, t_start, t_end):
    """Keep only samples inside the topic lifetime [t_start, t_end]."""
    t = np.asarray(t)
    m = (t >= t_start - 1e-9) & (t <= t_end + 1e-9)
    return t[m], *[np.asarray(a)[m] for a in arrs]


# ---------------- geodesy (WGS84); shared by legacy and schema-v2 topics ----
def lla_to_ecef(lat_deg, lon_deg, alt):
    la, lo = np.radians(lat_deg), np.radians(lon_deg)
    N = 6378137.0 / np.sqrt(1 - E2 * np.sin(la) ** 2)
    return np.array([(N + alt) * np.cos(la) * np.cos(lo), (N + alt) * np.cos(la) * np.sin(lo), (N * (1 - E2) + alt) * np.sin(la)])


def ecef_to_lla(p):
    x, y, z = p
    lo = np.arctan2(y, x)
    pxy = np.hypot(x, y)
    la = np.arctan2(z, pxy * (1 - E2))
    for _ in range(6):
        N = 6378137.0 / np.sqrt(1 - E2 * np.sin(la) ** 2)
        la = np.arctan2(z + E2 * N * np.sin(la), pxy)
    N = 6378137.0 / np.sqrt(1 - E2 * np.sin(la) ** 2)
    return np.degrees(la), np.degrees(lo), pxy / np.cos(la) - N


def ecef_to_lla_vec(P):
    """Vectorized ecef_to_lla: ECEF (...,3) m -> (lat_deg, lon_deg, alt_m)."""
    P = np.asarray(P, dtype=float)
    x, y, z = P[..., 0], P[..., 1], P[..., 2]
    lo = np.arctan2(y, x)
    pxy = np.hypot(x, y)
    la = np.arctan2(z, pxy * (1 - E2))
    for _ in range(6):
        N = 6378137.0 / np.sqrt(1 - E2 * np.sin(la) ** 2)
        la = np.arctan2(z + E2 * N * np.sin(la), pxy)
    N = 6378137.0 / np.sqrt(1 - E2 * np.sin(la) ** 2)
    return np.degrees(la), np.degrees(lo), pxy / np.cos(la) - N


def enu_to_ecef(lat_deg, lon_deg, ve, vn, vu):
    la, lo = np.radians(lat_deg), np.radians(lon_deg)
    return np.array([
        -np.sin(lo) * ve - np.sin(la) * np.cos(lo) * vn + np.cos(la) * np.cos(lo) * vu,
        np.cos(lo) * ve - np.sin(la) * np.sin(lo) * vn + np.cos(la) * np.sin(lo) * vu,
        np.cos(la) * vn + np.sin(la) * vu,
    ])


def pos_topic(t, lat, lon, alt, t_start, t_end):
    t, lat, lon, alt = trim(t, lat, lon, alt, t_start=t_start, t_end=t_end)
    return {
        "name": "position", "type": "position_lla", "units": ["deg", "deg", "m"],
        "frame": "LLA", "t_start": t_start, "t_end": t_end,
        "series": {"t": rnd(t), "lat": rnd(lat), "lon": rnd(lon), "alt": rnd(alt)},
    }


def scalar_topic(name, units, t, v, t_start, t_end):
    t, v = trim(t, v, t_start=t_start, t_end=t_end)
    return {
        "name": name, "type": "scalar", "units": units,
        "t_start": t_start, "t_end": t_end,
        "series": {"t": rnd(t), "v": rnd(v)},
    }


def const_topic(name, units, value, t_start, t_end, text=False):
    """Constant variable: a single sample, flagged const + step.
    The UI shows these with a gray 45-degree zebra row in the timeline."""
    return {
        "name": name, "type": "text" if text else "scalar", "units": units,
        "const": True, "interp": "step", "t_start": t_start, "t_end": t_end,
        "series": {"t": [float(t_start)], "v": [value]},
    }


def matrix_const_topic(name, units, matrix, t_start, t_end, row_labels=None,
                       column_labels=None, frame=""):
    """Constant 2-D Float64MultiArray, with optional row/column labels.

    The browser receives the same ``v`` value column as other topics, except
    each value is a nested row-major matrix rather than a scalar/string. Since
    Float64MultiArray has no ROS header, ``frame`` is retained as TopicInfo
    metadata so the catalog does not lose the coefficient frame declaration.
    """
    values = np.asarray(matrix, dtype=float)
    if values.ndim != 2:
        raise ValueError(f"matrix topic {name!r} must be two-dimensional")
    rows, cols = values.shape
    row_labels = list(row_labels or [f"row {i + 1}" for i in range(rows)])
    column_labels = list(column_labels or [f"col {i + 1}" for i in range(cols)])
    if len(row_labels) != rows or len(column_labels) != cols:
        raise ValueError(f"matrix topic {name!r} labels do not match its shape")
    return {
        "name": name, "type": "matrix", "units": units, "frame": frame,
        "const": True, "interp": "step", "t_start": t_start, "t_end": t_end,
        "series": {
            "t": [float(t_start)], "v": [values.tolist()],
            "row_labels": [row_labels], "column_labels": [column_labels],
        },
    }


def text_step_topic(name, t, v, t_start, t_end, max_points=0):
    """Sparse std_msgs/String samples; raw inspection still reads every sample."""
    t = np.asarray(t, dtype=float)
    values = [str(value) for value in v]
    if len(t) != len(values) or not len(t):
        raise ValueError(f"text topic {name!r} needs equally sized, nonempty t/v series")
    m = (t >= t_start - 1e-9) & (t <= t_end + 1e-9)
    if not np.any(m):
        raise ValueError(f"text topic {name!r} has no samples inside its lifetime")
    return {
        "name": name, "type": "text", "units": "", "interp": "step",
        "t_start": float(t_start), "t_end": float(t_end),
        "max_points": int(max_points),
        "series": {"t": rnd(t[m]), "v": [value for value, keep in zip(values, m) if keep]},
    }


def step_topic(name, units, t, v, t_start, t_end):
    """Sparse/step topic: engineers emit a sample only when the value changes."""
    t = np.asarray(t, float)
    v = np.asarray(v)
    m = (t >= t_start - 1e-9) & (t <= t_end + 1e-9)
    t, v = t[m], v[m]
    keep_t = [float(t[0])]
    keep_v = [v[0]]
    for i in range(1, len(t)):
        if v[i] != v[i - 1]:
            keep_t.append(float(t[i]))
            keep_v.append(v[i])
    return {
        "name": name, "type": "scalar", "units": units, "interp": "step",
        "t_start": t_start, "t_end": t_end,
        "series": {"t": rnd(keep_t), "v": [float(x) for x in keep_v]},
    }


# ---------------- quaternions (w,x,y,z), ENU frame at the part ----------------
def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]


def qaxis(axis, angle):
    n = math.sqrt(sum(c * c for c in axis))
    h = angle / 2.0
    s = math.sin(h)
    return [math.cos(h), axis[0] / n * s, axis[1] / n * s, axis[2] / n * s]


IDENT = [1.0, 0.0, 0.0, 0.0]


# ---------------- vectorized quaternion math (w,x,y,z) for schema-v2 series --
def qmul_vec(a, b):
    """Hamilton product of quaternion arrays (...,4); same formula as qmul()."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    w1, x1, y1, z1 = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    w2, x2, y2, z2 = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack((
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ), axis=-1)


def qconj_vec(q):
    """Conjugate of quaternion array (...,4)."""
    out = np.array(np.asarray(q, dtype=float), copy=True)
    out[..., 1:] *= -1.0
    return out


def qnormalize_vec(q):
    """Unit-normalize quaternion array (...,4) along the last axis."""
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    return q / np.maximum(n, 1e-12)


def qrotate_vec(q, v):
    """Rotate vectors v (...,3) by quaternions q (...,4): q * [0,v] * conj(q)."""
    q = np.asarray(q, dtype=float)
    v = np.broadcast_to(np.asarray(v, dtype=float), q.shape[:-1] + (3,))
    qv = np.concatenate((np.zeros(q.shape[:-1] + (1,)), v), axis=-1)
    return qmul_vec(qmul_vec(q, qv), qconj_vec(q))[..., 1:]


def enu_rotation_matrix(lat_deg, lon_deg):
    """ENU->ECEF rotation matrix (...,3,3); columns are east/north/up in ECEF.

    Matches enu_to_ecef(): R @ [ve,vn,vu] gives the ECEF vector.
    """
    la = np.radians(np.asarray(lat_deg, dtype=float))
    lo = np.radians(np.asarray(lon_deg, dtype=float))
    east = np.stack((-np.sin(lo), np.cos(lo), np.zeros_like(lo)), axis=-1)
    north = np.stack((-np.sin(la) * np.cos(lo), -np.sin(la) * np.sin(lo), np.cos(la)), axis=-1)
    up = np.stack((np.cos(la) * np.cos(lo), np.cos(la) * np.sin(lo), np.sin(la)), axis=-1)
    return np.stack((east, north, up), axis=-1)


def rotmat_to_quat(R):
    """Convert one 3x3 rotation matrix to a unit quaternion [w,x,y,z]."""
    R = np.asarray(R, dtype=float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s,
                      (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s,
                      (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s,
                      0.25 * s, (R[1, 2] + R[2, 1]) / s])
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s,
                      (R[1, 2] + R[2, 1]) / s, 0.25 * s])
    return q / np.linalg.norm(q)


def rotmat_to_quat_vec(R):
    """Vectorized rotmat_to_quat: (...,3,3) -> (...,4) [w,x,y,z]."""
    R = np.asarray(R, dtype=float)
    flat = R.reshape(-1, 3, 3)
    q = np.empty((flat.shape[0], 4))
    for i in range(flat.shape[0]):
        q[i] = rotmat_to_quat(flat[i])
    return q.reshape(R.shape[:-2] + (4,))


def enu_to_ecef_quat(lat_deg, lon_deg):
    """Quaternion (...,4) [w,x,y,z] of the ENU->ECEF rotation at (lat, lon).

    Built from the east/north/up columns of the ENU->ECEF rotation matrix.
    """
    return rotmat_to_quat_vec(enu_rotation_matrix(lat_deg, lon_deg))


def attitude_arrays(t):
    """Per-sample body quaternions (w,x,y,z) in the ENU frame, per part role.

    Vehicle: gravity turn — pitch from vertical toward the (eastward) velocity
    heading. Booster: same until staging, then flips to retrograde and tumbles.
    Returns dict of quaternion lists on the t grid.
    """
    t = np.asarray(t, float)
    heading = math.radians(90.0)  # downrange is eastward
    d = (math.sin(heading), math.cos(heading), 0.0)   # horizontal dir in ENU (E,N,U)
    axis = (-d[1], d[0], 0.0)                          # z x d  (rotation axis)
    # pitch from vertical: 0 until 12 s, ramp to 80 deg by 200 s, hold (prograde)
    pitch = np.where(t <= 12, 0.0, np.where(t < 200, np.radians(80.0) * (t - 12) / 188.0, np.radians(80.0)))
    veh_q = [qmul(qaxis(axis, p), qaxis([0, 0, 1], 0.0)) for p in pitch]

    t_stag = 152.0
    # booster: vehicle attitude until staging, flip to 180 deg (engine-first) by
    # t=220, then tumble (slow roll) after t=300
    boost_q = []
    for i, tt in enumerate(t):
        if tt <= t_stag:
            boost_q.append(veh_q[i])
        else:
            p = pitch[min(i, len(pitch) - 1)]
            frac = min(1.0, (tt - t_stag) / 68.0)
            flip = p + (math.pi - p) * frac
            q = qaxis(axis, flip)
            if tt > 300:
                q = qmul(q, qaxis([0, 0, 1], 0.8 * (tt - 300)))
            boost_q.append(q)
    # fairings: vehicle attitude until 200 s, then tumble about a fixed axis
    t_fair = 200.0
    tumble_axis = [0.3, 0.5, 0.81]
    fair_q = []
    for i, tt in enumerate(t):
        if tt <= t_fair:
            fair_q.append(veh_q[i])
        else:
            fair_q.append(qmul(veh_q[min(i, len(veh_q) - 1)], qaxis(tumble_axis, 2.2 * (tt - t_fair))))
    # satellite: vehicle attitude + slow spin about body Z after separation
    t_sep = 520.0
    sat_q = []
    for i, tt in enumerate(t):
        q = veh_q[min(i, len(veh_q) - 1)]
        if tt >= t_sep:
            q = qmul(q, qaxis([0, 0, 1], 1.6 * (tt - t_sep)))
        sat_q.append(q)
    return {"vehicle": veh_q, "booster": boost_q, "fairing": fair_q, "satellite": sat_q}


def tf_topic(t_start, t_end, qarr=None, t=None):
    """ROS-style TF: body-frame orientation quaternions (w,x,y,z) in ENU."""
    if qarr is None:
        ts = np.arange(t_start, t_end + DT, DT)
        qarr = [IDENT] * len(ts)
    else:
        tt, qq = trim(np.asarray(t, float), np.asarray(qarr, dtype=object), t_start=t_start, t_end=t_end)
        ts = tt
        qarr = list(qq)
    return {
        "name": "TF", "type": "quaternion", "units": "1", "frame": "body",
        "t_start": t_start, "t_end": t_end,
        "series": {"t": rnd(ts), "q": [[round(float(c), 6) for c in q] for q in qarr]},
    }


# ------ schema-v2 topic builders (legacy trajectory compatibility preserved) --
EPHEMERIS_PROPAGATOR = "MissionViz demo / numerical gradient"


def fade_weight(tg, t_kill, fade_s=5.0):
    """Offset weight: 1 through the kill time, linear fade to 0 over fade_s."""
    tg = np.asarray(tg, dtype=float)
    w = np.ones_like(tg)
    m = tg > t_kill
    w[m] = np.clip((t_kill + fade_s - tg[m]) / fade_s, 0.0, 1.0)
    return w


def gradient_or_zeros(arr, tg):
    """numpy gradient along the sample time grid; zeros for single samples."""
    arr = np.asarray(arr, dtype=float)
    if len(tg) < 2:
        return np.zeros_like(arr)
    return np.gradient(arr, np.asarray(tg, dtype=float), axis=0)


def ephemeris_topic(part_id, tg, pos_ecef, t_start, t_end, max_points=4000):
    """Absolute ephemeris topic (missionviz_msgs/EphemerisSample).

    position is Nx3 ECEF m; velocity/acceleration (Nx3) come from numpy
    gradient on the sample time grid (zeros for single-sample topics). Scalar
    metadata — frame=1 (FRAME_ECEF), time_system=0 (TIME_UTC), center_body,
    propagator, object_id, frame_id — is broadcast by append_series.
    max_points bounds browser LOD only; the bag keeps every sample.
    """
    tg = np.asarray(tg, dtype=float)
    pos = np.asarray(pos_ecef, dtype=float).reshape(len(tg), 3)
    vel = gradient_or_zeros(pos, tg)
    acc = gradient_or_zeros(vel, tg)
    return {
        "name": "ephemeris", "type": "ephemeris",
        "units": ["m", "m/s", "m/s^2"], "frame": "ECEF",
        "t_start": float(t_start), "t_end": float(t_end),
        "max_points": int(max_points),
        "series": {
            "t": rnd6(tg),
            "position": rnd6(pos),
            "velocity": rnd6(vel),
            "acceleration": rnd6(acc),
            "frame": 1,                # FRAME_ECEF
            "time_system": 0,          # TIME_UTC
            "center_body": "EARTH",
            "propagator": EPHEMERIS_PROPAGATOR,
            "object_id": part_id,
            "frame_id": "ecef",
        },
    }


def relative_state_topic(target_id, reference_id, tg, pos_rel, vel_rel, q_rel,
                         t_start, t_end, max_points=4000):
    """Body-frame relative state topic (missionviz_msgs/RelativeState).

    position/velocity are Nx3 in the reference (parent) body frame, orientation
    is Nx4 [w,x,y,z] of the target relative to the parent body:
    q_child = q_parent * q_rel, p_child = p_parent + R(q_parent) * p_rel.
    angular_velocity and covariance are optional and emitted as zeros.
    Scalar metadata (frame_type=1 FRAME_BODY, reference_id, target_id,
    frame_id=<parent>_body) is broadcast by append_series.
    """
    tg = np.asarray(tg, dtype=float)
    n = len(tg)
    pos_rel = np.asarray(pos_rel, dtype=float).reshape(n, 3)
    vel_rel = np.asarray(vel_rel, dtype=float).reshape(n, 3)
    q_rel = qnormalize_vec(np.asarray(q_rel, dtype=float).reshape(n, 4))
    frame_id = f"{reference_id}_body"
    return {
        "name": "relative_state", "type": "relative_state",
        "units": ["m", "m/s", "1"], "frame": frame_id,
        "t_start": float(t_start), "t_end": float(t_end),
        "max_points": int(max_points),
        "series": {
            "t": rnd6(tg),
            "position": rnd6(pos_rel),
            "velocity": rnd6(vel_rel),
            "orientation": rnd6(q_rel),
            "angular_velocity": rnd6(np.zeros((n, 3))),
            "covariance": rnd6(np.zeros((n, 36))),
            "frame_type": 1,           # FRAME_BODY
            "reference_id": reference_id,
            "target_id": target_id,
            "frame_id": frame_id,
        },
    }


def _build_legacy_demo_recording() -> dict:
    t = np.arange(0.0, T + DT, DT)
    alt = np.interp(t, [k[0] for k in KF], [k[1] for k in KF])
    down = np.interp(t, [k[0] for k in KF], [k[2] for k in KF])
    spd = np.interp(t, [k[0] for k in KF], [k[3] for k in KF])
    lat = LAT0 + 0.6 * np.sin(np.pi * t / T)
    lon = LON0 + down / M_PER_DEG / np.cos(np.radians(lat))

    # ---- after SECO: real two-body orbit (velocity Verlet on ECEF) ----
    # The recording runs to T+6000 s (~1.1 orbits) so the satellite orbit and the
    # kick stage drift are actually visible.
    T_SEP = 520.0

    def propagate(r0, v0, ts):
        rs = np.zeros((len(ts), 3))
        vs = np.zeros((len(ts), 3))
        r, v = r0.copy(), v0.copy()
        rs[0], vs[0] = r, v
        acc = lambda rr: -MU * rr / (np.linalg.norm(rr) ** 3)
        a = acc(r)
        for i in range(1, len(ts)):
            dt = ts[i] - ts[i - 1]
            r_new = r + v * dt + 0.5 * a * dt * dt
            a_new = acc(r_new)
            v = v + 0.5 * (a + a_new) * dt
            r, a = r_new, a_new
            rs[i], vs[i] = r, v
        return rs, vs

    idx_sep = int(np.argmin(np.abs(t - T_SEP)))
    lat_sep, lon_sep, alt_sep = float(lat[idx_sep]), float(lon[idx_sep]), float(alt[idx_sep])
    r0 = lla_to_ecef(lat_sep, lon_sep, alt_sep)
    v0 = enu_to_ecef(lat_sep, lon_sep, 7730.0, 0.0, 50.0)  # ~circular at 300 km
    idx_orb = np.nonzero(t >= T_SEP)[0]
    rs, vs = propagate(r0, v0, t[idx_orb])
    for k, j in enumerate(idx_orb):
        la_, lo_, al_ = ecef_to_lla(rs[k])
        lat[j], lon[j], alt[j] = la_, lo_, al_
    spd[idx_orb] = np.linalg.norm(vs, axis=1)

    # ---- derived event: max-Q (simple exponential atmosphere) ----
    q = 0.5 * 1.225 * np.exp(-alt / 8500.0) * spd**2
    t_maxq = float(t[int(np.argmax(q))])

    # ---- booster: rides along until staging (152 s), then ballistic ----
    t_stag = 152.0
    g = 9.0
    tau = t - t_stag
    after = t > t_stag
    b_alt = alt.copy()
    b_down = down.copy()
    b_spd = spd.copy()
    b_alt[after] = 92_000 + 1_200 * tau[after] - 0.5 * g * tau[after] ** 2
    b_down[after] = 57_000 + 2_000 * tau[after]
    vy = 1_200 - g * tau[after]
    b_spd[after] = np.sqrt(2_000**2 + vy**2)
    b_alt = np.maximum(b_alt, 0.0)
    hit = np.nonzero(after & (b_alt <= 0))[0]
    t_impact_b = float(t[hit[0]]) if hit.size else T
    b_lon = LON0 + b_down / M_PER_DEG / np.cos(np.radians(lat))
    i_hit = int(hit[0]) if hit.size else int(len(t) - 1)
    boat_lat = float(lat[i_hit])          # drone ship waits at the splashdown point
    boat_lon = float(b_lon[i_hit])

    # ---- fairing halves: detach at 200 s with small lateral kick ----
    t_fair = 200.0
    tau_f = t - t_fair
    after_f = t > t_fair
    f_base_alt = float(alt[t <= t_fair][-1])
    f_base_down = float(down[t <= t_fair][-1])
    f_base_lat = float(lat[t <= t_fair][-1])
    f_alt = alt.copy()
    f_down = down.copy()
    f_spd = spd.copy()
    f_alt[after_f] = f_base_alt + 500 * tau_f[after_f] - 0.5 * g * tau_f[after_f] ** 2
    f_down[after_f] = f_base_down + 3_000 * tau_f[after_f]
    vyf = 500 - g * tau_f[after_f]
    f_spd[after_f] = np.sqrt(3_000**2 + vyf**2)
    f_alt = np.maximum(f_alt, 0.0)
    hitf = np.nonzero(after_f & (f_alt <= 0))[0]
    t_impact_f = float(t[hitf[0]]) if hitf.size else T
    f_lat_a = lat.copy()
    f_lat_b = lat.copy()
    f_lat_a[after_f] = f_base_lat + 0.05 * tau_f[after_f] / max(t_impact_f - t_fair, 1)
    f_lat_b[after_f] = f_base_lat - 0.05 * tau_f[after_f] / max(t_impact_f - t_fair, 1)
    f_lon = LON0 + f_down / M_PER_DEG / np.cos(np.radians(lat))

    # ---- satellite & kick stage: separate at SECO (520 s) ----
    # satellite: +60 m/s prograde (slightly higher orbit), fine 0.25 s time step
    # kick stage: -30 m/s (drifts behind in a slightly lower orbit)
    t_sep = T_SEP
    DT_SAT = 0.25
    t_sat = np.arange(t_sep, T + DT_SAT, DT_SAT)
    v0_sat = enu_to_ecef(lat_sep, lon_sep, 7730.0 + 60.0, 0.0, 50.0)
    rs_sat, _ = propagate(r0, v0_sat, t_sat)
    sat_lla = [ecef_to_lla(rs_sat[k]) for k in range(len(t_sat))]
    sat_lat_f = np.array([x[0] for x in sat_lla])
    sat_lon_f = np.array([x[1] for x in sat_lla])
    sat_alt_f = np.array([x[2] for x in sat_lla])
    att_sat = attitude_arrays(t_sat)["satellite"]
    # kick stage: rides the vehicle until SECO, then its own (lower) orbit
    v0_kick = enu_to_ecef(lat_sep, lon_sep, 7730.0 - 30.0, 0.0, 50.0)
    rs_kick, vs_kick = propagate(r0, v0_kick, t[idx_orb])
    kick_lat = lat.copy()
    kick_lon = lon.copy()
    kick_alt = alt.copy()
    for k, j in enumerate(idx_orb):
        la_, lo_, al_ = ecef_to_lla(rs_kick[k])
        kick_lat[j], kick_lon[j], kick_alt[j] = la_, lo_, al_
    kick_spd = spd.copy()
    kick_spd[idx_orb] = np.linalg.norm(vs_kick, axis=1)
    att_kick = attitude_arrays(t)["satellite"]  # slow spin after separation (reuse tumble-spin)

    # ---- thrust topics ----
    def thrust(t0, t1, peak):
        m = (t >= t0) & (t <= t1)
        tt = t[m]
        ramp_up = 1 - np.exp(-(tt - t0) / 4.0)
        ramp_down = 1 - np.clip((tt - (t1 - 10)) / 10.0, 0, 1)
        return tt, peak * ramp_up * ramp_down

    th_b_t, th_b_v = thrust(0, 150, 3500.0)        # kN
    th_2_t, th_2_v = thrust(154, 450, 1200.0)
    th_k_t, th_k_v = thrust(460, 520, 300.0)

    # ---- attitudes (real TF quaternions) ----
    att = attitude_arrays(t)

    # ---- schema v2: absolute ECEF ephemeris + body-relative state topics ----
    # Derived from the SAME legacy trajectory samples converted to ECEF with
    # lla_to_ecef, plus small parent-body offsets that are held through each
    # link's frame_edges_killed time and fade linearly to zero over 5 s, so the
    # new absolute trajectories join the legacy independent ones smoothly and
    # the relative series remain valid after link kill for pose reconstruction.
    # Legacy position/attitude compatibility series are preserved; other demo
    # channels are intentionally refined rather than claimed byte-identical.
    PARENT_ID = "vehicle"

    def vehicle_on_grid(tg):
        """Parent (vehicle) absolute ECEF position (N,3) and body-in-ECEF
        attitude quaternion (N,4) [w,x,y,z] on an arbitrary time grid.

        q_ecef = q_enu(lat,lon) * q_legacy_tf, normalized; lat/lon/alt are
        interpolated from the vehicle's own trajectory grid.
        """
        tg = np.asarray(tg, dtype=float)
        la = np.interp(tg, t, lat)
        # Unwrap longitude before interpolating: the post-SECO orbit crosses the
        # ±180° antimeridian once (between t=3733.5 s and t=3734.0 s), and naive
        # interp of the wrapped values would collapse to ~0° at interior samples
        # of the straddling interval (e.g. t=3733.75 s on the satellite's 0.25 s
        # grid), putting the parent on the wrong side of the Earth. All downstream
        # uses go through cos/sin, so any ±360° representative is equivalent.
        lo = np.degrees(np.interp(tg, t, np.unwrap(np.radians(lon))))
        al = np.interp(tg, t, alt)
        P = np.asarray(lla_to_ecef(la, lo, al), dtype=float).T
        Q = qnormalize_vec(qmul_vec(enu_to_ecef_quat(la, lo),
                                    np.asarray(attitude_arrays(tg)["vehicle"], dtype=float)))
        return P, Q

    def child_v2_topics(part_id, tg, P_leg, q_legacy_enu, offset_body, t_kill,
                        t_start, t_end, rel_max_points=4000):
        """Ephemeris + relative_state topics for one child of the vehicle.

        P_leg: (N,3) legacy absolute ECEF position on grid tg.
        q_legacy_enu: legacy body-in-ENU quaternions on grid tg.
        offset_body: local offset in the parent body frame, applied to the NEW
        absolute trajectory, held through t_kill, faded to zero over 5 s.
        """
        tg = np.asarray(tg, dtype=float)
        P_par, Q_par = vehicle_on_grid(tg)
        w = fade_weight(tg, t_kill)
        P_adj = (np.asarray(P_leg, dtype=float).reshape(len(tg), 3)
                 + w[:, None] * qrotate_vec(Q_par, np.asarray(offset_body, dtype=float)))
        la, lo, _ = ecef_to_lla_vec(P_adj)
        Q_child = qnormalize_vec(qmul_vec(enu_to_ecef_quat(la, lo),
                                          np.asarray(q_legacy_enu, dtype=float)))
        eph = ephemeris_topic(part_id, tg, P_adj, t_start, t_end)
        # Relative state in the parent body frame, from the ADJUSTED absolute
        # trajectories (valid before and after the link kill):
        #   q_rel = conj(q_parent_ecef) * q_child_ecef
        #   p_rel = rotate(conj(q_parent_ecef), p_child_ecef - p_parent_ecef)
        Q_par_inv = qconj_vec(Q_par)
        p_rel = qrotate_vec(Q_par_inv, P_adj - P_par)
        v_rel = gradient_or_zeros(p_rel, tg)
        q_rel = qnormalize_vec(qmul_vec(Q_par_inv, Q_child))
        rel = relative_state_topic(part_id, PARENT_ID, tg, p_rel, v_rel, q_rel,
                                   t_start, t_end, max_points=rel_max_points)
        return eph, rel

    v2_topics = {}

    # Earth: the legacy position anchor is a single sample at t=0, so the
    # ephemeris is single-sample too and gets zero velocity/acceleration.
    v2_topics["earth"] = [ephemeris_topic(
        "earth", np.array([0.0]), np.asarray(lla_to_ecef(0.0, 0.0, 0.0)).reshape(1, 3),
        0.0, T)]

    # Vehicle: full 0..T trajectory (also the reference parent of every
    # relative_state topic below).
    v2_topics["vehicle"] = [ephemeris_topic(
        "vehicle", t, np.asarray(lla_to_ecef(lat, lon, alt)).T, 0.0, T)]

    # Stationary surface parts: constant ECEF position -> zero velocity.
    v2_topics["boat"] = [ephemeris_topic(
        "boat", t, np.asarray(lla_to_ecef(np.full_like(t, boat_lat),
                                          np.full_like(t, boat_lon),
                                          np.zeros_like(t))).T, 0.0, T)]
    v2_topics["control_center"] = [ephemeris_topic(
        "control_center", t, np.asarray(lla_to_ecef(np.full_like(t, LAT0 + 0.01),
                                                    np.full_like(t, LON0),
                                                    np.full_like(t, 12.0))).T, 0.0, T)]

    # Booster: offset [0,0,-18] m in the vehicle body, held through staging
    # (152 s), fading out by 157 s; lifetime follows the part (0..impact).
    m_b = t <= t_impact_b + 1e-9
    tg_b = t[m_b]
    eph_b, rel_b = child_v2_topics(
        "booster", tg_b,
        np.asarray(lla_to_ecef(lat[m_b], b_lon[m_b], b_alt[m_b])).T,
        np.asarray(att["booster"], dtype=float)[m_b],
        (0.0, 0.0, -18.0), t_stag, 0.0, t_impact_b)
    v2_topics["booster"] = [eph_b, rel_b]

    # Fairing halves: offsets [±3,0,4] m, held through fairing separation
    # (200 s), fading out by 205 s; lifetime 0..impact.
    m_f = t <= t_impact_f + 1e-9
    tg_f = t[m_f]
    att_fair = np.asarray(att["fairing"], dtype=float)[m_f]
    for part_id, lat_arr, offset in (("fairing_a", f_lat_a, (3.0, 0.0, 4.0)),
                                     ("fairing_b", f_lat_b, (-3.0, 0.0, 4.0))):
        eph_f, rel_f = child_v2_topics(
            part_id, tg_f,
            np.asarray(lla_to_ecef(lat_arr[m_f], f_lon[m_f], f_alt[m_f])).T,
            att_fair, offset, t_fair, 0.0, t_impact_f)
        v2_topics[part_id] = [eph_f, rel_f]

    # Kick stage: born 460 s, offset [0,0,-8] m held through SECO (520 s),
    # fading out by 525 s; new topics cover 460..T.
    m_k = t >= 460.0 - 1e-9
    tg_k = t[m_k]
    eph_k, rel_k = child_v2_topics(
        "kick_stage", tg_k,
        np.asarray(lla_to_ecef(kick_lat[m_k], kick_lon[m_k], kick_alt[m_k])).T,
        np.asarray(att_kick, dtype=float)[m_k],
        (0.0, 0.0, -8.0), t_sep, 460.0, T)
    v2_topics["kick_stage"] = [eph_k, rel_k]

    # Satellite: born at 0 (payload onboard before SECO). New topics cover
    # 0..T — before 520 s the vehicle trajectory plus the [0,0,8] m offset;
    # from 520 s the existing fine-grid (0.25 s) satellite trajectory with the
    # offset held through 520 s and faded out by 525 s. The legacy position/TF
    # topics keep their 520..T lifetimes untouched.
    tg_s_pre = t[t < t_sep]
    tg_s = np.concatenate((tg_s_pre, t_sat))
    P_leg_s = np.vstack((
        np.asarray(lla_to_ecef(np.interp(tg_s_pre, t, lat),
                               np.interp(tg_s_pre, t, lon),
                               np.interp(tg_s_pre, t, alt))).T,
        np.asarray(lla_to_ecef(sat_lat_f, sat_lon_f, sat_alt_f)).T,
    ))
    eph_s, rel_s = child_v2_topics(
        "satellite", tg_s, P_leg_s,
        np.asarray(attitude_arrays(tg_s)["satellite"], dtype=float),
        (0.0, 0.0, 8.0), t_sep, 0.0, T, rel_max_points=12000)
    v2_topics["satellite"] = [eph_s, rel_s]

    # Electronics bay: TF-only part — no absolute ephemeris. Fixed [0,0,6] m
    # local offset in the vehicle body and identity relative orientation over
    # 0..T; its origin is reconstructed through this relative edge.
    p_rel_e = np.tile(np.array([0.0, 0.0, 6.0]), (len(t), 1))
    v2_topics["electronics_bay"] = [relative_state_topic(
        "electronics_bay", PARENT_ID, t, p_rel_e, gradient_or_zeros(p_rel_e, t),
        np.tile(np.array(IDENT), (len(t), 1)), 0.0, T)]

    # Antenna: a second TF-only child of the absolute vehicle reference. Its
    # fixed offset places it 1.5 m above the electronics bay without giving
    # either part an absolute track or violating the absolute-parent contract.
    p_rel_a = np.tile(np.array([0.0, 0.0, 7.5]), (len(t), 1))
    v2_topics["antenna"] = [relative_state_topic(
        "antenna", PARENT_ID, t, p_rel_a, gradient_or_zeros(p_rel_a, t),
        np.tile(np.array(IDENT), (len(t), 1)), 0.0, T)]

    # ---- event locations: one of the two position messages per event ----
    # Absolute events carry a missionviz_msgs/EphemerisSample (ECEF, frame=1);
    # the fairing impact is local to the vehicle body frame and carries a
    # missionviz_msgs/RelativeState instead (resolved through the TF tree).
    def eph_at(lat_v, lon_v, alt_v):
        p = np.asarray(lla_to_ecef(lat_v, lon_v, alt_v)).reshape(3)
        return {"type": "ephemeris", "position": [float(x) for x in p], "frame": 1,
                "time_system": 0, "center_body": "EARTH", "frame_id": "ecef"}

    i_maxq = int(np.argmin(np.abs(t - t_maxq)))
    i_hitf = int(hitf[0]) if hitf.size else int(len(t) - 1)
    # fairing_a impact point expressed in the vehicle body frame at impact time
    P_par, Q_par = vehicle_on_grid(np.array([t_impact_f]))
    P_fair = np.asarray(lla_to_ecef(f_lat_a[i_hitf], f_lon[i_hitf], 0.0)).reshape(1, 3)
    p_rel_fair = qrotate_vec(qconj_vec(Q_par), P_fair - P_par).reshape(3)

    events = [
        {"t": 0.0, "name": "liftoff", "kind": "imported",
         "position": eph_at(LAT0, LON0, 0.0)},
        {"t": round(t_maxq, 1), "name": "max-Q", "kind": "derived",
         "position": eph_at(float(lat[i_maxq]), float(lon[i_maxq]), float(alt[i_maxq]))},
        {"t": 150.0, "name": "MECO-1", "kind": "imported"},
        {"t": t_stag, "name": "staging", "kind": "imported",
         "payload": {"frame_edges_killed": ["body:booster->vehicle"]}},
        {"t": 154.0, "name": "stage2-ignition", "kind": "imported"},
        {"t": t_fair, "name": "fairing-separation", "kind": "imported",
         "payload": {"frame_edges_killed": ["body:fairing_a->vehicle", "body:fairing_b->vehicle"]}},
        {"t": 450.0, "name": "MECO-2", "kind": "imported"},
        {"t": 460.0, "name": "kick-ignition", "kind": "imported"},
        {"t": 520.0, "name": "SECO", "kind": "imported"},
        {"t": t_sep, "name": "satellite-separation", "kind": "imported",
         "payload": {"frame_edges_killed": ["body:satellite->vehicle"]},
         "position": eph_at(lat_sep, lon_sep, alt_sep)},
        {"t": t_sep, "name": "kick-separation", "kind": "imported",
         "payload": {"frame_edges_killed": ["body:kick_stage->vehicle"]}},
        {"t": round(t_impact_f, 1), "name": "fairing-impact", "kind": "derived",
         "payload": {"parts_died": ["fairing_a", "fairing_b"]},
         "position": {"type": "relative", "reference_id": PARENT_ID, "target_id": "fairing_a",
                      "frame_type": 1, "position": [float(x) for x in p_rel_fair],
                      "orientation": [1.0, 0.0, 0.0, 0.0], "frame_id": "vehicle_body"}},
        {"t": round(t_impact_b, 1), "name": "booster-impact", "kind": "derived",
         "payload": {"parts_died": ["booster"]},
         "position": eph_at(float(lat[i_hit]), float(b_lon[i_hit]), 0.0)},
    ]
    events.sort(key=lambda e: e["t"])

    segments = [
        {"name": "boost (stage 1)", "t_start": 0.0, "t_end": 150.0},
        {"name": "staging coast", "t_start": 150.0, "t_end": 154.0},
        {"name": "stage 2 burn", "t_start": 154.0, "t_end": 450.0},
        {"name": "kick stage burn", "t_start": 460.0, "t_end": 520.0},
        {"name": "orbit", "t_start": 520.0, "t_end": T},
        # overlapping on purpose: segments may overlap (return burn runs while
        # stage 2 / kick activities continue) — the timeline packs them in lanes
        {"name": "booster return", "t_start": t_stag, "t_end": round(t_impact_b, 1)},
        {"name": "fairing fall", "t_start": t_fair, "t_end": round(t_impact_f, 1)},
    ]

    # ---- Earth environment topics (invented but plausible) ----
    # Sun position for launch site (lat 0, lon -52.78) at epoch 2026-01-01T08:30Z.
    # The recording crosses local sunrise, so sun/illumination is a real sparse
    # step channel with both night and day samples rather than a constant zero.
    decl = np.radians(-23.0)  # solar declination ~Jan 1
    H = np.radians(15.0 * (EPOCH_HOUR + t / 3600.0 + LON0 / 15.0 - 12.0))  # hour angle
    lat0 = np.radians(LAT0)
    sin_elev = np.sin(lat0) * np.sin(decl) + np.cos(lat0) * np.cos(decl) * np.cos(H)
    elev = np.degrees(np.arcsin(np.clip(sin_elev, -1, 1)))
    azim = np.degrees(np.arctan2(np.sin(H), np.cos(H) * np.sin(lat0) - np.tan(decl) * np.cos(lat0))) + 180.0
    illum = (elev > 0).astype(int)  # 1 = day, 0 = night (integer dtype, sparse step topic)
    wind_speed = 6.0 + 3.0 * np.sin(2 * np.pi * t / 240.0) + 2.0 * np.sin(2 * np.pi * t / 37.0)
    wind_dir = 90.0 + 30.0 * np.sin(2 * np.pi * t / T)
    humidity = np.clip(0.75 + 0.12 * np.sin(2 * np.pi * t / 180.0), 0, 1)
    pressure = 101325.0 - 40.0 * np.sin(2 * np.pi * t / 300.0)
    temperature = 288.0 - 3.0 * np.sin(2 * np.pi * t / 360.0)

    parts = [
        {
            # Earth as a part: owns global environment topics + a position anchor
            "id": "earth", "label": "Earth", "parent": None,
            "born": 0.0, "died": None, "model": None,
            "topics": [
                tf_topic(0.0, T),
                pos_topic(np.array([0.0]), np.array([0.0]), np.array([0.0]), np.array([0.0]), 0.0, T),
                scalar_topic("rotation/angle_deg", "deg", t, 2.5 * t / T, 0.0, T),
                scalar_topic("sun/elevation_deg", "deg", t, elev, 0.0, T),
                scalar_topic("sun/azimuth_deg", "deg", t, azim, 0.0, T),
                step_topic("sun/illumination", "1", t, illum, 0.0, T),  # sparse: sample only on change
                scalar_topic("wind/speed", "m/s", t, wind_speed, 0.0, T),
                scalar_topic("wind/dir", "deg", t, wind_dir, 0.0, T),
                scalar_topic("atmosphere/humidity", "1", t, humidity, 0.0, T),
                scalar_topic("atmosphere/pressure", "Pa", t, pressure, 0.0, T),
                scalar_topic("atmosphere/temperature", "K", t, temperature, 0.0, T),
            ],
        },
        {
            "id": "vehicle", "label": "Vehicle (stage 2)", "parent": None,
            "born": 0.0, "died": None,
            "model": {"kind": "rocket", "body_length": 20.0, "body_radius": 2.5, "nose_length": 6.0, "engines": 1},
            "topics": [
                tf_topic(0.0, T, att["vehicle"], t),
                pos_topic(t, lat, lon, alt, 0.0, T),
                scalar_topic("alt", "m", t, alt, 0.0, T),
                scalar_topic("speed", "m/s", t, spd, 0.0, T),
                scalar_topic("stage2/thrust", "kN", th_2_t, th_2_v, 154.0, 450.0),
                # Constant coefficient matrices (body axes), stored as standard
                # ROS Float64MultiArray messages and shown as labeled tables.
                matrix_const_topic(
                    "aero/Cd", "1",
                    [[0.32, 0.01, 0.00], [0.01, 0.28, 0.02], [0.00, 0.02, 0.24]],
                    0.0, T, row_labels=["x", "y", "z"], column_labels=["x", "y", "z"],
                    frame="body",
                ),
                matrix_const_topic(
                    "aero/Cm", "1",
                    [[-0.05, 0.002, 0.0], [0.001, -0.04, 0.002], [0.0, 0.001, -0.03]],
                    0.0, T, row_labels=["x", "y", "z"], column_labels=["x", "y", "z"],
                    frame="body",
                ),
            ],
        },
        {
            # No model or absolute track: the TF overlay reconstructs this
            # avionics frame through its relative parent edge.
            "id": "electronics_bay", "label": "Electronics bay", "parent": "vehicle",
            "born": 0.0, "died": None, "model": None,
            "topics": [
                tf_topic(0.0, T),
                scalar_topic("power/consumption", "W", t, 120 + 80 * np.sin(2 * np.pi * t / 90.0) + 40 * np.sin(2 * np.pi * t / 13.0), 0.0, T),
                scalar_topic("datalink/throughput", "kbps", t, 800 + 600 * np.sin(2 * np.pi * t / 45.0), 0.0, T),
                const_topic("fw/version", "", "1.4.2", 0.0, T, text=True),
                # Six raw messages but only four browser samples: useful for
                # comparing decimated timeline dots with the undecimated raw tab.
                text_step_topic(
                    "status",
                    [0.0, round(t_maxq, 1), t_stag, t_fair, t_sep, 600.0],
                    [
                        "avionics boot complete; self-test passed",
                        "max-Q telemetry nominal",
                        "staging confirmed; booster link lost",
                        "fairing separation confirmed",
                        "SECO; satellite deployed; downlink nominal",
                        "orbit checkout complete; all systems nominal",
                    ],
                    0.0, T, max_points=4,
                ),
            ],
        },
        {
            # TF-only child of vehicle: no model, position, or absolute ephemeris.
            # Its relative_state edge is appended from v2_topics below.
            "id": "antenna", "label": "Antenna (TF-only)", "parent": "vehicle",
            "born": 0.0, "died": None, "model": None,
            "topics": [tf_topic(0.0, T)],
        },
        {
            "id": "booster", "label": "Booster (stage 1, returns)", "parent": "vehicle",
            "born": 0.0, "died": round(t_impact_b, 1),
            "model": {"kind": "rocket", "body_length": 30.0, "body_radius": 2.5, "nose_length": 8.0, "engines": 9, "fins": True, "legs": True},
            "topics": [
                tf_topic(0.0, t_impact_b, att["booster"], t),
                pos_topic(t, lat, b_lon, b_alt, 0.0, t_impact_b),
                scalar_topic("speed", "m/s", t, b_spd, 0.0, t_impact_b),
                scalar_topic("thrust", "kN", th_b_t, th_b_v, 0.0, 150.0),
            ],
        },
        {
            "id": "fairing_a", "label": "Fairing half A", "parent": "vehicle",
            "born": 0.0, "died": round(t_impact_f, 1),
            "model": {"kind": "fairing", "body_length": 6.0, "body_radius": 2.5, "nose_length": 0.0},
            "topics": [
                tf_topic(0.0, t_impact_f, att["fairing"], t),
                pos_topic(t, f_lat_a, f_lon, f_alt, 0.0, t_impact_f),
                scalar_topic("speed", "m/s", t, f_spd, 0.0, t_impact_f),
            ],
        },
        {
            "id": "fairing_b", "label": "Fairing half B", "parent": "vehicle",
            "born": 0.0, "died": round(t_impact_f, 1),
            "model": {"kind": "fairing", "body_length": 6.0, "body_radius": 2.5, "nose_length": 0.0},
            "topics": [
                tf_topic(0.0, t_impact_f, att["fairing"], t),
                pos_topic(t, f_lat_b, f_lon, f_alt, 0.0, t_impact_f),
                scalar_topic("speed", "m/s", t, f_spd, 0.0, t_impact_f),
            ],
        },
        {
            # kick stage: burns 460-520 attached to the vehicle, separates at
            # SECO into its own (slightly lower) orbit and drifts behind
            "id": "kick_stage", "label": "Kick stage (separates at SECO)", "parent": "vehicle",
            "born": 460.0, "died": None,
            "model": {"kind": "rocket", "body_length": 4.0, "body_radius": 1.2, "nose_length": 2.0, "engines": 1},
            "topics": [
                tf_topic(460.0, T, att_kick, t),
                pos_topic(t, kick_lat, kick_lon, kick_alt, 460.0, T),
                scalar_topic("thrust", "kN", th_k_t, th_k_v, 460.0, 520.0),
                scalar_topic("speed", "m/s", t, kick_spd, 460.0, T),
            ],
        },
        {
            # payload: separates from the vehicle at SECO and coasts in orbit.
            # born=0: the payload is physically onboard before SECO, so its NEW
            # ephemeris/relative_state topics cover 0..T (vehicle trajectory +
            # local offset before 520 s); the legacy topics below keep their
            # original 520..T lifetimes and the separation event/kill at 520 s
            # is unchanged.
            "id": "satellite", "label": "Satellite (deployed at SECO)", "parent": "vehicle",
            "born": 0.0, "died": None,
            "model": {"kind": "satellite", "body_length": 2.0, "body_radius": 1.0, "panel_span": 6.0},
            "topics": [
                tf_topic(t_sep, T, att_sat, t_sat),  # fine 0.25 s step
                {**pos_topic(t_sat, sat_lat_f, sat_lon_f, sat_alt_f, t_sep, T), "max_points": 24000},
                scalar_topic("battery/voltage", "V", t, 28.0 + 0.5 * np.sin(2 * np.pi * t / 60.0), t_sep, T),
                const_topic("name", "", "SAT-7", t_sep, T, text=True),   # constant: satellite name
                const_topic("mass", "kg", 550.0, t_sep, T),            # constant: mass
            ],
        },
        {
            # drone ship waiting at the booster splashdown point (stationary)
            "id": "boat", "label": "Drone ship (landing)", "parent": None,
            "born": 0.0, "died": None,
            "model": {"kind": "boat", "body_length": 45.0, "body_radius": 4.0, "deck_height": 7.0},
            "topics": [
                tf_topic(0.0, T),
                pos_topic(t, np.full_like(t, boat_lat), np.full_like(t, boat_lon), np.zeros_like(t), 0.0, T),
                # Nonzero varying station-keeping RPM remains a numeric channel
                # (an all-zero series is heuristically classified as binary).
                scalar_topic("shaft/rpm", "rpm", t, 80.0 + 15.0 * np.sin(2 * np.pi * t / 180.0), 0.0, T),
            ],
        },
        {
            # control center next to the launch pad (stationary on the ground)
            "id": "control_center", "label": "Control center", "parent": None,
            "born": 0.0, "died": None,
            "model": {"kind": "building", "width": 40.0, "depth": 30.0, "height": 25.0, "antenna": 20.0},
            "topics": [
                tf_topic(0.0, T),
                pos_topic(t, np.full_like(t, LAT0 + 0.01), np.full_like(t, LON0), np.full_like(t, 12.0), 0.0, T),
                scalar_topic("power/consumption", "kW", t, 45.0 + 5.0 * np.sin(2 * np.pi * t / 120.0), 0.0, T),
                const_topic("staff/count", "1", 42, 0.0, T),            # constant: staff on shift
            ],
        },
    ]

    # Append schema-v2 topics after each part's legacy topics so the absolute
    # and relative trajectory entries remain easy to distinguish in the catalog.
    for p in parts:
        p["topics"].extend(v2_topics.get(p["id"], ()))

    return {
        "schema_version": "2.0-bag",
        "name": "invented-ascent-multipart",
        "epoch": EPOCH,
        "duration_s": T,
        "events": events,
        "segments": segments,
        "parts": parts,
    }


# ---------------------------------------------------------------------------
# Schema 3.0 emission
# ---------------------------------------------------------------------------

SNAPSHOT_DT = 1.0
TF_EDGE_IDS = ("booster", "fairing_a", "fairing_b", "kick_stage", "satellite")
RETAIN_ABSOLUTE_EPHEMERIS_TOPICS = True

# The legacy scenario leaves the kick stage alive through the end of the
# recording (died=None).  The schema-3 demo brief asks for a post-SECO
# deactivation but refers to a non-existent legacy death time.  Retire it at
# the recording boundary rather than inventing a new mid-mission event; this
# is the one deliberate lifetime adaptation in the conversion.
KICK_STAGE_DEACTIVATION = T


def _flat_topic(topic: dict, path: str, name: str | None = None) -> dict:
    """Add the schema-3 path and normalize all TopicInfo fields.

    The series object is intentionally not copied or rounded here: mapped
    legacy topics therefore retain their original samples byte-for-value.
    Display names follow the new path unless a caller supplies one explicitly.
    """
    return {
        "path": path,
        "name": path.rsplit("/", 1)[-1] if name is None else name,
        "type": topic["type"],
        "units": topic.get("units", ""),
        "frame": topic.get("frame", ""),
        "t_start": float(topic["t_start"]),
        "t_end": float(topic["t_end"]),
        "const": bool(topic.get("const", False)),
        "interp": topic.get("interp", ""),
        "max_points": int(topic.get("max_points", 0)),
        "series": topic["series"],
    }


def _legacy_topic_path(part_id: str, topic: dict) -> str | None:
    """Map one legacy /mviz/<part>/<name> topic to its new own-namespace path.

    None means that the topic is intentionally represented by object snapshots
    instead of a standalone data stream.  NavSatFix is always dropped.  The
    absolute ephemeris streams are retained under /ephemeris so that the
    instruction to preserve every other legacy series remains literal.
    """
    name = topic["name"]
    kind = topic["type"]
    if kind == "position_lla" or name == "position":
        return None
    if kind == "ephemeris" or name == "ephemeris":
        return f"/ephemeris/{part_id}" if RETAIN_ABSOLUTE_EPHEMERIS_TOPICS else None
    if kind == "relative_state" or name == "relative_state":
        # Bay and antenna get intrinsic RELATIVE snapshots and hence a virtual
        # relative_state topic from the reader.  The other edges remain real
        # data topics so the TF graph retains its original high-rate series.
        return f"/tf/{part_id}" if part_id in TF_EDGE_IDS else None
    if kind == "quaternion" or name == "TF":
        return f"/attitude/{part_id}"
    if part_id == "earth":
        # Legacy earth names already have the desired environment suffix.
        return f"/environment/{name}"
    if name == "stage2/thrust":
        return f"/propulsion/{part_id}/thrust"
    if name == "thrust":
        return f"/propulsion/{part_id}/thrust"
    if name == "datalink/throughput":
        return f"/telecom/{part_id}/datalink_throughput"
    if name == "power/consumption":
        return f"/electrical/{part_id}/power_consumption"
    if name == "battery/voltage":
        # Keep the satellite's original payload channel separate from the new
        # shared electrical bus voltage channel added below.
        return f"/payload/{part_id}/battery_voltage"
    if name == "shaft/rpm":
        return f"/status/{part_id}/shaft_rpm"
    if name == "staff/count":
        return f"/status/{part_id}/staff_count"
    if name == "fw/version":
        return f"/status/{part_id}/fw_version"
    if name in ("alt", "speed"):
        return f"/status/{part_id}/{name}"
    if name in ("name", "mass", "status"):
        return f"/status/{part_id}/{name}"
    if name.startswith("aero/"):
        return f"/aero/{part_id}/{name.split('/', 1)[1]}"
    raise ValueError(f"no schema-3 path mapping for legacy topic {part_id}/{name}")


def _marker(kind: str, scale, color) -> dict:
    """Create an RViz primitive marker using metres and RGBA floats."""
    return {
        "type": kind,
        "scale": [float(v) for v in scale],
        "color": [float(v) for v in color],
    }


def _object_geometry(object_id: str, legacy_part: dict) -> dict | None:
    """Translate the old model dimensions to schema-3 marker geometry.

    RViz cylinder scale.x/y are diameters and scale.z is the length.  Cube
    scales are full side lengths.  Colors are deterministic demo choices; the
    vehicle explicitly retains a light-gray body.
    """
    model = legacy_part.get("model") or {}
    if object_id == "earth":
        return None
    if object_id == "vehicle":
        r = float(model.get("body_radius", 2.5))
        length = float(model.get("body_length", 20.0))
        return _marker("cylinder", (2 * r, 2 * r, length), (0.75, 0.75, 0.75, 1.0))
    if object_id == "electronics_bay":
        return _marker("cube", (1.2, 1.2, 0.8), (0.20, 0.55, 0.90, 1.0))
    if object_id == "antenna":
        return _marker("cylinder", (0.20, 0.20, 3.0), (0.95, 0.65, 0.15, 1.0))
    if object_id == "booster":
        r = float(model.get("body_radius", 2.5))
        length = float(model.get("body_length", 30.0))
        return _marker("cylinder", (2 * r, 2 * r, length), (0.80, 0.35, 0.20, 1.0))
    if object_id in ("fairing_a", "fairing_b"):
        r = float(model.get("body_radius", 2.5))
        length = float(model.get("body_length", 6.0))
        color = (0.85, 0.85, 0.90, 1.0) if object_id == "fairing_a" else (0.65, 0.70, 0.80, 1.0)
        return _marker("cylinder", (2 * r, 2 * r, length), color)
    if object_id == "kick_stage":
        r = float(model.get("body_radius", 1.2))
        length = float(model.get("body_length", 4.0))
        return _marker("cylinder", (2 * r, 2 * r, length), (0.55, 0.80, 0.45, 1.0))
    if object_id == "satellite":
        return _marker("cube", (2.0, 2.0, 2.0), (0.95, 0.80, 0.20, 1.0))
    if object_id == "boat":
        return _marker("cube", (8.0, 45.0, 7.0), (0.20, 0.45, 0.75, 1.0))
    if object_id == "control_center":
        return _marker("cube", (40.0, 30.0, 25.0), (0.55, 0.55, 0.60, 1.0))
    return None


def _snapshot_times(born: float, died: float | None, object_id: str) -> list[tuple[float, int]]:
    """Return chronological (time, state) pairs for one object's snapshots.

    A deactivated object gets a final full snapshot at its exact death time;
    regular samples strictly precede it, avoiding duplicate virtual-position
    timestamps.  Earth retains the old single-sample ephemeris semantics.
    """
    if object_id == "earth":
        return [(0.0, 0)]
    if died is None:
        ts = np.arange(float(born), T + SNAPSHOT_DT * 0.5, SNAPSHOT_DT, dtype=float)
        ts = ts[ts <= T + 1e-9]
        if not len(ts) or ts[-1] < T - 1e-9:
            ts = np.append(ts, T)
        return [(round(float(t), 6), 0) for t in ts]
    ts = np.arange(float(born), float(died), SNAPSHOT_DT, dtype=float)
    ts = ts[ts < float(died) - 1e-9]
    samples = [(round(float(t), 6), 0) for t in ts]
    samples.append((round(float(died), 6), 1))
    return samples


def _source_series(topic: dict, key: str, width: int) -> tuple[np.ndarray, np.ndarray]:
    series = topic["series"]
    t = np.asarray(series["t"], dtype=float)
    values = np.asarray(series[key], dtype=float).reshape(len(t), width)
    return t, values


def _interpolate_source(source_t: np.ndarray, values: np.ndarray, query_t: np.ndarray) -> np.ndarray:
    """Interpolate each column, broadcasting a single-source-sample series."""
    query_t = np.asarray(query_t, dtype=float)
    if len(source_t) == 1:
        return np.repeat(values[:1], len(query_t), axis=0)
    return np.column_stack([np.interp(query_t, source_t, values[:, j]) for j in range(values.shape[1])])


def _rounded_vector(values) -> list[float]:
    return [round(float(v), 6) for v in values]


def _ephemeris_snapshot_position(object_id: str, source: dict, query_t: np.ndarray) -> list[dict]:
    source_t, position = _source_series(source, "position", 3)
    _, velocity = _source_series(source, "velocity", 3)
    _, acceleration = _source_series(source, "acceleration", 3)
    p = _interpolate_source(source_t, position, query_t)
    v = _interpolate_source(source_t, velocity, query_t)
    a = _interpolate_source(source_t, acceleration, query_t)
    return [
        {
            "type": "ephemeris",
            "position": _rounded_vector(p[i]),
            "velocity": _rounded_vector(v[i]),
            "acceleration": _rounded_vector(a[i]),
            "frame": 1,  # FRAME_ECEF
            "time_system": 0,  # TIME_UTC
            "center_body": "EARTH",
            "frame_id": "ecef",
            "object_id": object_id,
            "propagator": EPHEMERIS_PROPAGATOR,
        }
        for i in range(len(query_t))
    ]


def _relative_snapshot_position(object_id: str, source: dict, query_t: np.ndarray) -> list[dict]:
    source_t, position = _source_series(source, "position", 3)
    _, velocity = _source_series(source, "velocity", 3)
    _, orientation = _source_series(source, "orientation", 4)
    p = _interpolate_source(source_t, position, query_t)
    v = _interpolate_source(source_t, velocity, query_t)
    q = _interpolate_source(source_t, orientation, query_t)
    q = qnormalize_vec(q)
    return [
        {
            "type": "relative",
            "reference_id": "vehicle",
            "target_id": object_id,
            "frame_type": 1,  # FRAME_BODY
            "frame_id": "vehicle_body",
            "position": _rounded_vector(p[i]),
            "velocity": _rounded_vector(v[i]),
            "orientation": _rounded_vector(q[i]),
        }
        for i in range(len(query_t))
    ]


def _new_scalar_topic(path: str, name: str, units: str, t: np.ndarray, values: np.ndarray) -> dict:
    topic = scalar_topic(name, units, t, values, 0.0, T)
    return _flat_topic(topic, path, name)


def build_demo_recording() -> dict:
    """Build the deterministic schema-3 recording dict from the legacy source."""
    legacy = _build_legacy_demo_recording()
    legacy_parts = {part["id"]: part for part in legacy["parts"]}
    topics: list[dict] = []
    connections: dict[str, list[str]] = {part_id: [] for part_id in legacy_parts}
    connections.update({"telecom_net": [], "electrical_grid": []})

    def connect(object_id: str, path: str) -> None:
        if path not in connections[object_id]:
            connections[object_id].append(path)

    # Map every legacy series except the explicitly replaced position streams.
    for part in legacy["parts"]:
        part_id = part["id"]
        for topic in part["topics"]:
            path = _legacy_topic_path(part_id, topic)
            if path is None:
                continue
            topics.append(_flat_topic(topic, path))
            connect(part_id, path)

    # The checked-in legacy demo has no shared/network channels with these
    # names.  Add deterministic, plausible series for the required schema-3
    # demonstrations instead of silently omitting the requested connections.
    grid = np.arange(0.0, T + SNAPSHOT_DT * 0.5, SNAPSHOT_DT, dtype=float)
    grid = grid[grid <= T + 1e-9]
    new_topics = [
        (
            _new_scalar_topic(
                "/telecom/link_quality", "link_quality", "1", grid,
                np.clip(0.97 + 0.02 * np.sin(2 * np.pi * grid / 120.0)
                        + 0.01 * np.cos(2 * np.pi * grid / 37.0), 0.0, 1.0),
            ),
            ("vehicle", "boat", "control_center", "satellite", "telecom_net"),
        ),
        (
            _new_scalar_topic(
                "/electrical/battery_voltage", "battery_voltage", "V", grid,
                28.0 + 0.5 * np.sin(2 * np.pi * grid / 60.0),
            ),
            ("vehicle", "electronics_bay", "electrical_grid"),
        ),
        (
            _new_scalar_topic(
                "/telecom/vehicle/datalink_throughput", "datalink_throughput", "kbps", grid,
                900.0 + 300.0 * np.sin(2 * np.pi * grid / 45.0)
                + 100.0 * np.sin(2 * np.pi * grid / 17.0),
            ),
            ("vehicle", "telecom_net"),
        ),
        (
            _new_scalar_topic(
                "/telecom/boat/datalink_throughput", "datalink_throughput", "kbps", grid,
                250.0 + 100.0 * np.sin(2 * np.pi * grid / 80.0),
            ),
            ("boat", "telecom_net"),
        ),
        (
            _new_scalar_topic(
                "/telecom/control_center/datalink_throughput", "datalink_throughput", "kbps", grid,
                400.0 + 150.0 * np.sin(2 * np.pi * grid / 120.0),
            ),
            ("control_center",),
        ),
        (
            _new_scalar_topic(
                "/electrical/vehicle/power_consumption", "power_consumption", "W", grid,
                300.0 + 100.0 * np.sin(2 * np.pi * grid / 90.0)
                + 50.0 * np.sin(2 * np.pi * grid / 13.0),
            ),
            ("vehicle", "electrical_grid"),
        ),
    ]
    for topic, object_ids in new_topics:
        topics.append(topic)
        for object_id in object_ids:
            connect(object_id, topic["path"])

    # The bay's original power channel is also part of the abstract grid view.
    connect("electrical_grid", "/electrical/electronics_bay/power_consumption")

    # The old antenna had only TF/relative_state.  Add the status channel that
    # the object-based demo brief explicitly requires.
    antenna_status = _flat_topic(
        const_topic("status", "", "nominal", 0.0, T, text=True),
        "/status/antenna/status", "status",
    )
    topics.append(antenna_status)
    connect("antenna", antenna_status["path"])

    # Object order is part of the deterministic demo contract.
    object_specs = [
        ("earth", "Earth", None, "ephemeris"),
        ("vehicle", "Vehicle (stage 2)", None, "ephemeris"),
        ("electronics_bay", "Electronics bay", "vehicle", "relative"),
        ("antenna", "Antenna", "electronics_bay", "relative"),
        ("booster", "Booster (stage 1)", "vehicle", "ephemeris"),
        ("fairing_a", "Fairing half A", "vehicle", "ephemeris"),
        ("fairing_b", "Fairing half B", "vehicle", "ephemeris"),
        ("kick_stage", "Kick stage", "vehicle", "ephemeris"),
        ("satellite", "Satellite", "kick_stage", "ephemeris"),
        ("boat", "Drone ship", None, "ephemeris"),
        ("control_center", "Control center", None, "ephemeris"),
        ("telecom_net", "Telecom network", None, None),
        ("electrical_grid", "Electrical grid", None, None),
    ]
    objects = []
    for object_id, label, parent, position_kind in object_specs:
        if position_kind is None:
            # Abstract objects still need snapshots for the reader to discover
            # them; POSITION_NONE makes the reader mark them abstract.
            samples = [
                {"t": 0.0, "state": 0, "position": None, "geometry": None},
                {"t": T, "state": 0, "position": None, "geometry": None},
            ]
            objects.append({
                "id": object_id, "label": label, "parent": parent,
                "samples": samples,
                "connections": {"t": [0.0], "topics": [list(connections[object_id])]},
            })
            continue

        part = legacy_parts[object_id]
        born = float(part.get("born", 0.0))
        died = part.get("died")
        if object_id == "kick_stage" and died is None:
            died = KICK_STAGE_DEACTIVATION
        died = float(died) if died is not None else None
        timed_samples = _snapshot_times(born, died, object_id)
        query_t = np.asarray([t for t, _state in timed_samples], dtype=float)
        source_kind = "relative_state" if position_kind == "relative" else position_kind
        source = next(topic for topic in part["topics"] if topic["type"] == source_kind)
        if position_kind == "ephemeris":
            positions = _ephemeris_snapshot_position(object_id, source, query_t)
        else:
            positions = _relative_snapshot_position(object_id, source, query_t)
        geometry = _object_geometry(object_id, part)
        samples = []
        for i, ((t, state), position) in enumerate(zip(timed_samples, positions)):
            sample = {"t": t, "state": state, "position": position}
            # The reader retains the latest marker, so later snapshots omit it.
            if i == 0 and geometry is not None:
                sample["geometry"] = geometry
            samples.append(sample)
        objects.append({
            "id": object_id, "label": label, "parent": parent,
            "samples": samples,
            "connections": {"t": [0.0], "topics": [list(connections[object_id])]},
        })

    return {
        "schema_version": "3.0-bag",
        "name": legacy["name"],
        "epoch": legacy["epoch"],
        "duration_s": legacy["duration_s"],
        "events": legacy["events"],
        "segments": legacy["segments"],
        "topics": topics,
        "objects": objects,
    }


def validate_demo_recording(rec: dict) -> None:
    """Fail before publication if the schema-3 demo violates its contracts."""
    def require(condition, message):
        if not condition:
            raise ValueError(f"invalid demo recording: {message}")

    duration = float(rec["duration_s"])
    require(rec.get("schema_version") == "3.0-bag", "wrong schema version")
    objects = {obj["id"]: obj for obj in rec["objects"]}
    require(len(objects) == len(rec["objects"]), "duplicate object id")
    expected_ids = {
        "earth", "vehicle", "electronics_bay", "antenna", "booster",
        "fairing_a", "fairing_b", "kick_stage", "satellite", "boat",
        "control_center", "telecom_net", "electrical_grid",
    }
    require(set(objects) == expected_ids, "object inventory mismatch")
    topics = {topic["path"]: topic for topic in rec["topics"]}
    require(len(topics) == len(rec["topics"]), "duplicate topic path")

    for path, topic in topics.items():
        require(path.startswith("/") and not path.startswith("/mviz/"),
                f"{path} uses the reserved namespace")
        for key in ("name", "type", "units", "frame", "t_start", "t_end",
                    "const", "interp", "max_points", "series"):
            require(key in topic, f"{path} missing TopicInfo field {key}")
        start, end = float(topic["t_start"]), float(topic["t_end"])
        require(0.0 <= start <= end <= duration, f"{path} invalid lifetime")
        series = topic["series"]
        tg = np.asarray(series["t"], dtype=float)
        require(tg.ndim == 1 and len(tg) > 0 and np.isfinite(tg).all(),
                f"{path} invalid sample times")
        require(np.all(np.diff(tg) > 0), f"{path} sample times not increasing")
        require(tg[0] >= start - 1e-6 and tg[-1] <= end + 1e-6,
                f"{path} samples outside declared lifetime")
        kind = topic["type"]
        if kind == "quaternion":
            q = np.asarray(series["q"], dtype=float)
            require(q.shape == (len(tg), 4) and np.isfinite(q).all(),
                    f"{path} invalid quaternion series")
        elif kind in ("ephemeris", "relative_state"):
            for key in ("position", "velocity"):
                values = np.asarray(series[key], dtype=float)
                require(values.shape == (len(tg), 3) and np.isfinite(values).all(),
                        f"{path} invalid {key}")
            if kind == "ephemeris":
                values = np.asarray(series["acceleration"], dtype=float)
                require(values.shape == (len(tg), 3) and np.isfinite(values).all(),
                        f"{path} invalid acceleration")
            else:
                q = np.asarray(series["orientation"], dtype=float)
                require(q.shape == (len(tg), 4) and np.isfinite(q).all(),
                        f"{path} invalid orientation")
        elif kind == "matrix":
            require(len(series["v"]) == len(tg), f"{path} matrix/sample mismatch")
            for i, matrix in enumerate(series["v"]):
                values = np.asarray(matrix, dtype=float)
                require(values.ndim == 2 and np.isfinite(values).all(),
                        f"{path} invalid matrix at sample {i}")
                require(len(series["row_labels"][i]) == values.shape[0] and
                        len(series["column_labels"][i]) == values.shape[1],
                        f"{path} matrix labels do not match shape")
        elif kind == "text":
            require(len(series["v"]) == len(tg) and
                    all(isinstance(v, str) for v in series["v"]),
                    f"{path} invalid text samples")
        elif kind == "scalar":
            values = np.asarray(series["v"], dtype=float)
            require(values.shape == (len(tg),) and np.isfinite(values).all(),
                    f"{path} invalid scalar samples")
        else:
            raise ValueError(f"invalid demo recording: {path} unknown type {kind!r}")

    # Object tree, snapshot, geometry, and connection contracts.
    for object_id, obj in objects.items():
        parent = obj.get("parent")
        require(parent is None or parent in objects, f"{object_id} unknown parent")
        require(parent != object_id, f"{object_id} is its own parent")
        samples = obj["samples"]
        require(samples, f"{object_id} has no snapshots")
        times = [float(sample["t"]) for sample in samples]
        require(all(np.isfinite(times)), f"{object_id} non-finite snapshot time")
        require(all(b > a for a, b in zip(times, times[1:])),
                f"{object_id} snapshot times not increasing")
        require(times[0] >= 0.0 and times[-1] <= duration,
                f"{object_id} snapshot outside recording")
        positioned = [sample for sample in samples if sample.get("position") is not None]
        abstract = not positioned
        for sample in samples:
            require(sample.get("state", 0) in (0, 1), f"{object_id} invalid state")
            geometry = sample.get("geometry")
            if geometry is not None:
                require(not abstract, f"{object_id} abstract object has geometry")
                require(geometry.get("type") in ("cube", "sphere", "cylinder", "mesh"),
                        f"{object_id} unsupported geometry")
                require(len(geometry.get("scale", ())) == 3 and
                        len(geometry.get("color", ())) == 4,
                        f"{object_id} invalid marker scale/color")
        if abstract:
            require(object_id in ("telecom_net", "electrical_grid"),
                    f"{object_id} unexpectedly abstract")
        else:
            require(object_id not in ("telecom_net", "electrical_grid"),
                    f"{object_id} must be abstract")
            kinds = {sample["position"]["type"] for sample in positioned}
            require(len(kinds) == 1, f"{object_id} position kind changed")
            expected_kind = "relative" if object_id in ("electronics_bay", "antenna") else "ephemeris"
            require(kinds == {expected_kind}, f"{object_id} wrong position kind")
            for sample in positioned:
                pos = sample["position"]
                if expected_kind == "ephemeris":
                    require(pos.get("frame") == 1 and pos.get("time_system") == 0 and
                            pos.get("center_body") == "EARTH" and
                            pos.get("frame_id") == "ecef" and
                            pos.get("object_id") == object_id,
                            f"{object_id} invalid ephemeris metadata")
                    require(len(pos["position"]) == 3 and len(pos["velocity"]) == 3,
                            f"{object_id} invalid ephemeris vectors")
                else:
                    require(pos.get("reference_id") == "vehicle" and
                            pos.get("target_id") == object_id and
                            pos.get("frame_type") == 1,
                            f"{object_id} invalid relative metadata")
                    require(len(pos["position"]) == 3 and len(pos["orientation"]) == 4,
                            f"{object_id} invalid relative vectors")
        conn = obj["connections"]
        require(len(conn["t"]) == len(conn["topics"]) and conn["t"],
                f"{object_id} invalid connections")
        for paths in conn["topics"]:
            require(len(paths) == len(set(paths)), f"{object_id} duplicate connection")
            for path in paths:
                require(path in topics, f"{object_id} connects unknown topic {path}")
                require(not path.startswith("/mviz/"), f"{object_id} reserved connection")

    # Parent cycles are rejected before writing, rather than reported later by
    # the reader as parse errors.
    for object_id in objects:
        seen = set()
        cur = object_id
        while objects[cur].get("parent") is not None:
            cur = objects[cur]["parent"]
            require(cur not in seen, f"{object_id} parent cycle")
            seen.add(cur)

    # Required shared-topic membership (one physical topic, many objects).
    def connected(object_id, path):
        return any(path in paths for paths in objects[object_id]["connections"]["topics"])

    for object_id in ("vehicle", "boat", "control_center", "satellite", "telecom_net"):
        require(connected(object_id, "/telecom/link_quality"),
                f"{object_id} missing shared link_quality")
    for object_id in ("vehicle", "electronics_bay", "electrical_grid"):
        require(connected(object_id, "/electrical/battery_voltage"),
                f"{object_id} missing shared battery_voltage")
    for object_id in ("booster", "fairing_a", "fairing_b", "kick_stage", "satellite"):
        require(connected(object_id, f"/tf/{object_id}"), f"{object_id} missing TF edge")
    for object_id in ("electronics_bay", "antenna"):
        require(not connected(object_id, f"/tf/{object_id}"),
                f"{object_id} must use intrinsic relative position")

    # Exact legacy special cases, now at their new paths.
    illumination = topics["/environment/sun/illumination"]
    require(illumination["interp"] == "step" and
            illumination["series"]["t"] == [0.0, 3667.5] and
            illumination["series"]["v"] == [0.0, 1.0],
            "sun/illumination changed")
    require(min(topics["/environment/wind/speed"]["series"]["v"]) > 0,
            "wind speed must remain positive")
    rpm = topics["/status/boat/shaft_rpm"]["series"]["v"]
    require(min(rpm) > 0 and len(set(rpm)) > 2, "boat RPM must remain varying")
    status = topics["/status/electronics_bay/status"]
    require(len(status["series"]["v"]) == 6 and status["max_points"] == 4,
            "bay status decimation demonstration changed")
    for path in ("/aero/vehicle/Cd", "/aero/vehicle/Cm"):
        require(topics[path]["type"] == "matrix" and topics[path]["const"] and
                topics[path]["frame"] == "body", f"{path} matrix metadata changed")
    for object_id, offset in (("electronics_bay", [0.0, 0.0, 6.0]),
                              ("antenna", [0.0, 0.0, 7.5])):
        for sample in objects[object_id]["samples"]:
            require(np.allclose(sample["position"]["position"], offset, atol=2e-6, rtol=0),
                    f"{object_id} fixed offset changed")

    # Deactivation snapshots are exact and final.  The kick-stage boundary is
    # the documented adaptation for its missing legacy died value.
    for object_id in ("booster", "fairing_a", "fairing_b", "kick_stage"):
        require(objects[object_id]["samples"][-1]["state"] == 1,
                f"{object_id} missing deactivation")
    require(objects["booster"]["samples"][-1]["t"] == 481.0,
            "booster death time changed")
    require(objects["fairing_a"]["samples"][-1]["t"] == 431.5 and
            objects["fairing_b"]["samples"][-1]["t"] == 431.5,
            "fairing death time changed")
    require(objects["kick_stage"]["samples"][-1]["t"] == KICK_STAGE_DEACTIVATION,
            "kick-stage deactivation changed")

    for event in rec["events"]:
        require(0.0 <= float(event["t"]) <= duration, f"event {event['name']} outside recording")
    for segment in rec["segments"]:
        require(0.0 <= float(segment["t_start"]) < float(segment["t_end"]) <= duration,
                f"segment {segment['name']} invalid bounds")


def main() -> None:
    rec = build_demo_recording()
    validate_demo_recording(rec)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    write_bag(OUT, rec)
    n_messages = (1 + len(rec["events"])
                  + sum(len(obj["samples"]) for obj in rec["objects"])
                  + sum(len(obj["connections"]["t"]) for obj in rec["objects"])
                  + sum(len(topic["series"]["t"]) for topic in rec["topics"]))
    print(f"wrote {OUT} ({OUT.stat().st_size / 1024 / 1024:.1f} MB, "
          f"{len(rec['objects'])} objects, {len(rec['topics'])} topics, "
          f"{len(rec['events'])} events, {len(rec['segments'])} segments, "
          f"{n_messages} ROS messages including meta/events/objects/connections)")


if __name__ == "__main__":
    main()
