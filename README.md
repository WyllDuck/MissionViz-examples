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

## Demo inventory

The deterministic scenario has **11 parts, 66 topics, 13 events, 7 segments**, a
**6,000 s** duration, and epoch **`2026-01-01T08:30:00Z`**. It retains the
original launch/ascent/orbit scenario and adds 18 topics relative to the original
48-topic schema-1 demo. The original `aero/Cm` scalar is now represented as a
matrix, like `aero/Cd`.

The seven segments include the stage burns, staging coast, orbit, booster return,
and fairing fall. Booster return and fairing fall intentionally overlap other
segments to exercise timeline lane packing. Events include liftoff, max-Q, MECO,
staging, fairing separation, SECO, satellite/kick-stage separation, and impacts.
Frame-kill event payloads hide TF links without invalidating the recorded relative
measurements; `parts_died` payloads are informational, while `Part.died` controls
part lifetime.

## Schema 2.0 trajectory and TF data

| Topic | Parts | Meaning |
|---|---|---|
| `/mviz/<part>/ephemeris` | 9 positioned parts (not `electronics_bay` or `antenna`) | `missionviz_msgs/EphemerisSample`: absolute ECEF position in metres, numerical-gradient velocity/acceleration, `frame=1`, `time_system=0`, `center_body="EARTH"`, `frame_id="ecef"`, and `object_id=<part>` |
| `/mviz/<part>/relative_state` | `electronics_bay`, `antenna`, `booster`, `fairing_a`, `fairing_b`, `kick_stage`, `satellite` | `missionviz_msgs/RelativeState`: local position/velocity and `[w,x,y,z]` orientation in the reference body frame, with `target_id=<part>` and `frame_type=1` (`FRAME_BODY`) |

All relative transforms use `reference_id="vehicle"` and are computed from the
absolute trajectories: `q_relative = conjugate(q_parent) * q_child` and
`p_relative = R(conjugate(q_parent)) * (p_child - p_parent)`. Small parent-body
offsets make the attached links visible; they remain through each separation
event and fade over the following 5 s. The `frame_edges_killed` events hide links
at T+152/200/520 while the relative measurements remain valid for pose
reconstruction.

Two parts intentionally have **no model, absolute position, or ephemeris**:

- `electronics_bay` has a fixed `[0,0,6]` m offset in the vehicle body frame.
- `antenna` has a fixed `[0,0,7.5]` m offset in the same frame, placing it 1.5 m
  above the bay while retaining the schema's absolute vehicle parent.

Enabling the TF tree therefore reconstructs both TF-only frames through direct
relative edges from `vehicle`. The satellite is onboard from T+0; its schema-2
topics cover the full recording while its legacy position/TF topics retain their
original T+520..end lifetimes.

See the app's `docs/schema-v2-bag.md` and `docs/wiki/trajectory.md` for exact
message fields, units, quaternion order, wire encoding, and producer examples.
The demo deliberately uses ECEF/UTC and BODY frames; it does not claim to exercise
unsupported RIC or non-UTC visual semantics.

## Matrix constants

`/mviz/vehicle/aero/Cd` and `/mviz/vehicle/aero/Cm` are constant, labeled 3×3
coefficient matrices stored as standard ROS `std_msgs/Float64MultiArray`, not as
scalars or JSON strings. Values are row-major, rows and columns are labeled
`x`/`y`/`z`, and the catalog retains `frame="body"` even though the ROS message
has no header. The web app displays each matrix as a table and includes its
complete layout/data in the raw message inspector.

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

## Sparse text and raw-message inspection

`/mviz/electronics_bay/status` is a step-held `std_msgs/String` series with six
messages at T+0, max-Q, staging, fairing separation, SECO, and T+600. Its catalog
`max_points` is deliberately **4**: the browser loads four decimated samples for
timeline dots, while **Inspect topic** reads all six raw messages and exact
single-message inspection returns the complete selected String message. This
makes the difference between loaded plot samples and undecimated bag content
visible without creating a large text topic.

Other demo channels are chosen to exercise UI classification correctly:

- `earth/sun/illumination` changes from night (`0`) to day (`1`) at T+3667.5, so
  it is a real sparse step channel rather than a constant zero.
- `earth/wind/speed` stays positive (approximately 1–11 m/s).
- `boat/shaft/rpm` varies around 80 RPM (65–95), so it remains numeric instead of
  being misclassified as an all-zero binary channel.

Tabs, themes, camera state, compact periods, and export preferences are browser
/view-config state, not missing bag fields. They are demonstrated by the app's
documentation captures rather than serialized into this recording.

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

## Validation and determinism

`build_demo_recording()` is checked by `validate_demo_recording()` before any file
is published. Validation covers unique paths, lifetimes, finite trajectory arrays,
normalized relative quaternions, matrix shapes/labels, TF endpoints and absolute
parents, event/segment bounds, body-frame matrix metadata, sparse-text decimation,
and the day/night, wind, and RPM cases above. Publication uses a temporary file
plus atomic rename.

Unchanged inputs and core code produce a byte-identical recording in the same
pinned dependency environment. From the app root, verify two fresh outputs and
compare them with the committed recording:

```bash
tmp="$(mktemp -d)"
MVIZ_BAG_OUT="$tmp/a.bag" python examples/make_bag.py
MVIZ_BAG_OUT="$tmp/b.bag" python examples/make_bag.py
cmp "$tmp/a.bag" "$tmp/b.bag"
cmp "$tmp/a.bag" data/recordings/invented-ascent-multipart.bag
```

Cross-environment differences should be investigated with semantic catalog/raw
message comparisons rather than assumed to be harmless byte drift.
