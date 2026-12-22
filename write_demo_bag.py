"""Generate the invented multi-part launch recording as a ROS1 .bag.

    python make_bag.py
        -> data/recordings/invented-ascent-multipart.bag

Set MVIZ_APP_ROOT to the MissionViz checkout when running standalone.
Set MVIZ_BAG_OUT to override the output recording path.

Written with the append-style `Rosbag` builder: messages are appended to the
bag instance as they are computed, and the .bag file is materialized (atomically)
when the `with` block exits — the same pattern a Jupyter notebook can use to
publish a recording incrementally.

Scenario (all invented, plausible-looking):
  - stage 1 (booster) burns 0-150 s, MECO-1, staging at 152 s; the booster then
    does a retrograde flip and falls back toward a drone ship at sea (impact ~481 s)
  - stage 2 burns 154-450 s; fairing halves separate at 200 s and tumble down
  - kick stage burns 460-520 s; SECO at 520 s; the satellite separates and spins up
  - a drone ship waits at the booster splashdown point; a control center sits
    next to the launch pad

Topics are real ROS types: /mviz/<part>/position is sensor_msgs/NavSatFix,
/mviz/<part>/TF is geometry_msgs/QuaternionStamped (REAL attitude: the vehicle
pitches over during ascent, the booster flips retrograde and tumbles, the
fairings tumble, the satellite spins after SECO), scalars are std_msgs/Float64,
text/consts std_msgs/String. Catalog latched on /mviz/meta, one
missionviz_msgs/Event per event on /mviz/events. Launch site 0 N, 52.78 W.
"""

import json
import math
import os
from pathlib import Path

import numpy as np

from missionviz_msgs.bagio import ROS_TYPE_FOR_KIND, EVENTS_TOPIC, META_TOPIC, meta_fields, topic_path
from missionviz_msgs.rosbag import Rosbag

DT = 0.5          # s
T = 6000.0        # s, recording duration (ascent ~520 s + ~1.1 orbits after SECO)
LAT0, LON0 = 0.0, -52.78
M_PER_DEG = 111_320.0
EPOCH = "2026-01-01T00:00:00Z"

_DEFAULT_OUT = Path(__file__).resolve().parent.parent / "data" / "recordings" / "invented-ascent-multipart.bag"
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


def trim(t, *arrs, t_start, t_end):
    """Keep only samples inside the topic lifetime [t_start, t_end]."""
    t = np.asarray(t)
    m = (t >= t_start - 1e-9) & (t <= t_end + 1e-9)
    return t[m], *[np.asarray(a)[m] for a in arrs]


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


def build_demo_recording() -> dict:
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
    MU = 3.986004418e14
    E2 = 6.69437999014e-3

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

    def enu_to_ecef(lat_deg, lon_deg, ve, vn, vu):
        la, lo = np.radians(lat_deg), np.radians(lon_deg)
        return np.array([
            -np.sin(lo) * ve - np.sin(la) * np.cos(lo) * vn + np.cos(la) * np.cos(lo) * vu,
            np.cos(lo) * ve - np.sin(la) * np.sin(lo) * vn + np.cos(la) * np.sin(lo) * vu,
            np.cos(la) * vn + np.sin(la) * vu,
        ])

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

    events = [
        {"t": 0.0, "name": "liftoff", "kind": "imported"},
        {"t": round(t_maxq, 1), "name": "max-Q", "kind": "derived"},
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
         "payload": {"frame_edges_killed": ["body:satellite->vehicle"]}},
        {"t": t_sep, "name": "kick-separation", "kind": "imported",
         "payload": {"frame_edges_killed": ["body:kick_stage->vehicle"]}},
        {"t": round(t_impact_f, 1), "name": "fairing-impact", "kind": "derived",
         "payload": {"parts_died": ["fairing_a", "fairing_b"]}},
        {"t": round(t_impact_b, 1), "name": "booster-impact", "kind": "derived",
         "payload": {"parts_died": ["booster"]}},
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
    # Sun position for launch site (lat 0, lon -52.78) at epoch 2026-01-01T00:00Z
    decl = np.radians(-23.0)  # solar declination ~Jan 1
    H = np.radians(15.0 * (t / 3600.0 + LON0 / 15.0 - 12.0))  # hour angle
    lat0 = np.radians(LAT0)
    sin_elev = np.sin(lat0) * np.sin(decl) + np.cos(lat0) * np.cos(decl) * np.cos(H)
    elev = np.degrees(np.arcsin(np.clip(sin_elev, -1, 1)))
    azim = np.degrees(np.arctan2(np.sin(H), np.cos(H) * np.sin(lat0) - np.tan(decl) * np.cos(lat0))) + 180.0
    illum = (elev > 0).astype(int)  # 1 = day, 0 = night (integer dtype, sparse step topic)
    wind_speed = 5.0 + 4.0 * np.sin(2 * np.pi * t / 240.0) + 2.0 * np.sin(2 * np.pi * t / 37.0)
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
                const_topic("aero/Cd", "1", 0.32, 0.0, T),          # constant: drag coefficient
                const_topic("aero/Cm", "1", -0.05, 0.0, T),         # constant: pitching moment coeff
            ],
        },
        {
            # a part with NO visual component (no position, no model):
            # avionics only — power consumption and data link
            "id": "electronics_bay", "label": "Electronics bay", "parent": "vehicle",
            "born": 0.0, "died": None, "model": None,
            "topics": [
                tf_topic(0.0, T),
                scalar_topic("power/consumption", "W", t, 120 + 80 * np.sin(2 * np.pi * t / 90.0) + 40 * np.sin(2 * np.pi * t / 13.0), 0.0, T),
                scalar_topic("datalink/throughput", "kbps", t, 800 + 600 * np.sin(2 * np.pi * t / 45.0), 0.0, T),
                const_topic("fw/version", "", "1.4.2", 0.0, T, text=True),
            ],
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
            # payload: separates from the vehicle at SECO and coasts in orbit
            "id": "satellite", "label": "Satellite (deployed at SECO)", "parent": "vehicle",
            "born": t_sep, "died": None,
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
                scalar_topic("shaft/rpm", "rpm", t, 0.0 * t, 0.0, T),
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

    return {
        "schema_version": "1.0-bag",
        "name": "invented-ascent-multipart",
        "epoch": EPOCH,
        "duration_s": T,
        "events": events,
        "segments": segments,
        "parts": parts,
    }


def main() -> None:
    rec = build_demo_recording()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    # Emit with the append-style builder — in a notebook you would append each
    # message right after computing it instead of assembling `rec` first.
    with Rosbag(OUT, epoch=rec["epoch"]) as bag:
        # latched catalog (rostopic pub -l style)
        bag.append(META_TOPIC, 0.0, latching=True,
                   msg_type="missionviz_msgs/RecordingMeta", fields=meta_fields(rec))
        # one Event message per event
        for ev in rec["events"]:
            bag.append(EVENTS_TOPIC, float(ev["t"]), msg_type="missionviz_msgs/Event",
                       fields={"t": float(ev["t"]), "name": ev["name"], "kind": ev.get("kind", ""),
                               "payload_json": json.dumps(ev.get("payload", {}))})
        # series topics: /mviz/<part>/<topic>, appended per part as computed
        for part in rec["parts"]:
            for topic in part["topics"]:
                s = topic["series"]
                bag.append_series(topic_path(part["id"], topic["name"]),
                                  ROS_TYPE_FOR_KIND[topic["type"]],
                                  frame=topic.get("frame", ""),
                                  t=s["t"], **{k: v for k, v in s.items() if k != "t"})
    n_msgs = sum(len(t["series"]["t"]) for p in rec["parts"] for t in p["topics"])
    print(f"wrote {OUT} ({OUT.stat().st_size/1024/1024:.1f} MB, {len(rec['parts'])} parts, "
          f"{sum(len(p['topics']) for p in rec['parts'])} topics, {len(rec['events'])} events, "
          f"{n_msgs} messages)")


if __name__ == "__main__":
    main()
