# MissionViz Examples

Demo recording generation for [MissionViz](https://github.com/WyllDuck/MissionViz).
This repository owns the invented multipart launch scenario and its `make_bag.py`
entry point. The generated recording is a ROS1 `.bag` compatible with MissionViz
schema `2.0-bag` (legacy `1.0-bag` topics are retained as compatibility views).

## Scope

This is the **demo-script split**: `make_bag.py` and `write_demo_bag.py` live here,
while the MissionViz app retains the core `missionviz_msgs` schema, reader, and
writer package. Consequently, the generator requires that core package from a
MissionViz checkout; it is not a standalone reimplementation of the message
library. Generation requires an app core whose `missionviz_msgs` package includes
`EphemerisSample`, `RelativeState`, the `Float64MultiArray` matrix adapter, and
their `append_series` support; an older core will reject the new topic kinds.

## Schema 2.0 trajectory and TF data

The demo has 10 parts, 63 topics, 13 events, and a 6,000 s duration. It adds 15
topics without removing the original NavSatFix/QuaternionStamped/scalar/text
series:

| New topic | Parts | Meaning |
|---|---|---|
| `/mviz/<part>/ephemeris` | 9 positioned parts (not `electronics_bay`) | `missionviz_msgs/EphemerisSample`: absolute ECEF position in metres, with numerical-gradient velocity/acceleration, `frame=1`, `time_system=0`, `center_body="EARTH"`, `frame_id="ecef"`, and `object_id=<part>` |
| `/mviz/<part>/relative_state` | `electronics_bay`, `booster`, `fairing_a`, `fairing_b`, `kick_stage`, `satellite` | `missionviz_msgs/RelativeState`: local position/velocity and `[w,x,y,z]` orientation in the reference body frame, with `reference_id="vehicle"`, `target_id=<part>`, and `frame_type=1` (`FRAME_BODY`) |

Relative transforms are computed from the new absolute trajectories:
`q_relative = conjugate(q_parent) * q_child` and
`p_relative = R(conjugate(q_parent)) * (p_child - p_parent)`. Small parent-body
offsets make the attached links visible; they remain through each separation
event and fade over the following 5 s. The existing `frame_edges_killed`
events hide links at T+152/200/520 while the relative measurements remain valid
for pose reconstruction. `electronics_bay` is intentionally TF-only, with a
fixed `[0,0,6]` m local offset and no absolute ephemeris. The satellite is
onboard from T+0; its new topics cover the full recording while its legacy
position/TF topics retain their original T+520..end lifetimes.

See the app's `docs/schema-v2-bag.md` and `docs/wiki/trajectory.md` for exact
message fields, units, quaternion order, wire encoding, and producer examples.

## Matrix constants

`/mviz/vehicle/aero/Cd` is a constant, labeled 3×3 drag-coefficient matrix stored
as standard ROS `std_msgs/Float64MultiArray`, not as a scalar or a JSON string.
Its values are row-major and its body-axis row/column names are retained using
MissionViz's namespaced dimension-label convention. The web app displays the
matrix as a table and includes its complete layout/data in the raw message
inspector.

Producers can use the same core adapter directly:

```python
bag.append_series(
    "/mviz/vehicle/aero/Cd", "std_msgs/Float64MultiArray",
    t=[0.0],
    v=[[[0.32, 0.01, 0.0], [0.01, 0.28, 0.02], [0.0, 0.02, 0.24]]],
    row_labels=[["x", "y", "z"]],
    column_labels=[["x", "y", "z"]],
)
```

A single vector/matrix broadcasts across multiple timestamps; a 3-D value or a
ragged list supplies one matrix per sample. Labels may be one common flat list
or one list per sample.

## Run as the app's `examples/` submodule

From the MissionViz app root:

```bash
git submodule update --init examples
python examples/make_bag.py
```

The default output is:

```text
data/recordings/invented-ascent-multipart.bag
```

Restart the app server after replacing the recording, or use its reload/watch
workflow for an atomically replaced active bag.

## Run from a standalone checkout

Clone MissionViz beside this repository, install the dependencies, and point
`MVIZ_APP_ROOT` at the app checkout:

```bash
python -m pip install -r requirements.txt
MVIZ_APP_ROOT=/path/to/MissionViz python make_bag.py
```

The default output then goes to that app's `data/recordings` directory. To write
somewhere else, set `MVIZ_BAG_OUT`:

```bash
MVIZ_APP_ROOT=/path/to/MissionViz \
MVIZ_BAG_OUT="$PWD/data/recordings/invented-ascent-multipart.bag" \
python make_bag.py
```

## Configuration

| Variable | Meaning |
|---|---|
| `MVIZ_APP_ROOT` | MissionViz checkout providing the core `missionviz_msgs` package. Defaults to the parent of this repository, which is correct when mounted as `<MissionViz>/examples`. |
| `MVIZ_BAG_OUT` | Exact output `.bag` path. Defaults to `<MVIZ_APP_ROOT>/data/recordings/invented-ascent-multipart.bag`. Parent directories are created automatically. |

The scenario is deterministic: unchanged inputs and core code produce a
byte-identical recording.
