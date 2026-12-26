# MissionViz Generator

ROS1 `.bag` **generation system** for [MissionViz](https://github.com/WyllDuck/MissionViz)
recordings, plus the demo recording cases. This repository owns the
`missionviz_msgs` package — the message definitions **and** the rosbag
generation code — so recording production is fully standalone: no MissionViz
app checkout is required to generate a bag.

The generated recordings use MissionViz schema **3.0-bag** (object-based):
objects are time series of `missionviz_msgs/Object` snapshots on
`/mviz/objects`, telemetry lives in a flat catalog of free-form data topics
outside the reserved `/mviz/` namespace, and objects connect to topics through
`/mviz/objects/<id>/topics` `TopicList` messages (a topic may connect to
several objects).

## Layout

```text
├── missionviz/                 # ── the user-facing generation module ──
│   ├── model.py                #   data classes: Recording, MissionObject, DataTopic,
│   │                           #   Event, Segment + Position/Geometry hierarchies
│   ├── rules.py                #   the Rule hierarchy policing the schema 3.0 rules
│   ├── orchestrator.py         #   Orchestrator base + MissionVizOrchestrator
│   │                           #   (fail fast: validate -> translate)
│   └── translator/             # ── the rosbag-writing code ──
│       ├── base.py             #   Translator abstract base
│       ├── ros1.py             #   Ros1BagTranslator (recording dict -> .bag)
│       ├── rosbag.py           #   append-style Rosbag builder
│       └── bagio.py            #   write_bag() dict writer + field builders
├── missionviz_msgs/            # ── the message definitions package ──
│   ├── msg/*.msg               #   RecordingMeta, Segment, Event, TopicInfo,
│   ├── types.py                #   EphemerisSample, RelativeState, Object, TopicList
│   ├── matrix.py               #   rosbags TypeStore registration + matrix adapter
│   ├── package.xml             #   (shared by readers and writers)
│   └── bagio.py                #   shared schema constants + topic-path helpers
├── cases/
│   └── launch/                 # ── example recording cases ──
│       ├── make_bag.py                     #   entry point: regenerate the demo recording
│       ├── write_demo_bag.py               #   the invented multipart launch scenario
│       ├── small_launch_example.ipynb      #   notebook: build a small bag with missionviz
│       ├── invented-ascent-multipart.bag   #   the committed demo recording (app default)
│       └── small-launch-example.bag        #   the notebook's output recording
├── requirements.txt            # generator dependencies (rosbags, lz4, numpy)
└── README.md
```

Two packages, two roles:

- **`missionviz_msgs`** is the **definitions** side — what a *reader* needs to
  decode a recording (`msg/`, `types.py`, `matrix.py`, plus the shared schema
  constants and topic-path helpers in `bagio.py`). The MissionViz app consumes
  this side from this repository (as its `generator/` submodule) to read bags.
- **`missionviz`** is the **generation** side — the user-facing module for
  creating recordings. You define the data with its model classes, call
  `Recording.generate()`, the **orchestrator** polices the schema rules (fail
  fast — one error listing all violations, nothing written), and the
  **translator** (`missionviz/translator/`, holding the Rosbag builder and the
  `write_bag()` dict writer) provides the file. See `cases/launch/small_launch_example.ipynb`
  for a step-by-step example.

## The `launch` case

`cases/launch/` generates the deterministic invented multipart launch
recording: **13 objects, 62 topics, 13 events, 7 segments**, a **6,000 s**
duration, epoch **`2026-01-01T08:30:00Z`**.

Scenario (all invented, plausible-looking):

- stage 1 (booster) burns 0–150 s, MECO-1, staging at 152 s; the booster then
  does a retrograde flip and falls back toward a drone ship at sea (impact ~481 s)
- stage 2 burns 154–450 s; fairing halves separate at 200 s and tumble down
- kick stage burns 460–520 s; SECO at 520 s; the satellite separates and spins up
- a drone ship waits at the booster splashdown point; a control center sits
  next to the launch pad; launch site 0 N, 52.78 W

Object-model highlights:

- The **object tree is intentionally not identical to the TF/position tree**:
  `antenna` is a child of `electronics_bay` and `satellite` a child of
  `kick_stage` in the object tree, while their relative position references
  remain `vehicle` where required.
- `electronics_bay` and `antenna` are real objects whose `position_type` is
  **relative** (`RelativeState` snapshots with fixed body-frame offsets
  `[0,0,6]` m and `[0,0,7.5]` m from `vehicle`); the app composes their map
  positions through its functional TF graph.
- `telecom_net` and `electrical_grid` are **abstract objects** (snapshots
  without position or geometry) demonstrating aggregate/shared topic
  connections — they have no position on the map.
- `frame_edges_killed` event payloads deactivate TF edges at
  T+152/200/520 s without invalidating the recorded relative measurements.
- Absolute positions are carried by full `Object` snapshots on `/mviz/objects`
  (resampled to a deterministic 1 Hz grid); the original high-rate ephemeris
  series are retained as `/ephemeris/<object>` data topics, and relative-state
  edge series as `/tf/<object>` data topics. The reader additionally serves
  each intrinsic snapshot position as the virtual `/mviz/objects/<id>/position`
  topic.
- `/aero/vehicle/Cd` and `/aero/vehicle/Cm` are constant, labeled 3×3
  coefficient matrices stored as standard ROS `std_msgs/Float64MultiArray`
  (row-major, `x`/`y`/`z` row and column labels).
- `/status/electronics_bay/status` is a step-held `std_msgs/String` series
  whose catalog `max_points` is deliberately **4**, making the difference
  between loaded plot samples and undecimated raw messages visible.

See the app's `docs/schema-v3-bag.md` and `docs/wiki/trajectory.md` for exact
message fields, units, quaternion order, and wire encoding.

## Usage

### As the app's `generator/` submodule

From the MissionViz app root:

```bash
git submodule update --init generator
python generator/cases/launch/make_bag.py
```

The default output is `generator/cases/launch/invented-ascent-multipart.bag`
— the recording this repository ships and the file the app opens by default.
Restart the app server after replacing the recording, or use its reload/watch
workflow for an atomically replaced active bag.

### From a standalone checkout

```bash
python -m pip install -r requirements.txt
MVIZ_BAG_OUT="$PWD/out/demo.bag" python cases/launch/make_bag.py
```

Imports resolve entirely within this repository, and the default output is
this case's own recording at `cases/launch/invented-ascent-multipart.bag`
(committed in this repository).

## Configuration

| Variable | Meaning |
|---|---|
| `MVIZ_BAG_OUT` | Exact output `.bag` path. Defaults to `cases/launch/invented-ascent-multipart.bag` (this case's committed recording). Parent directories are created automatically. |

## Validation and determinism

`build_demo_recording()` is checked by `validate_demo_recording()` before any
file is published. Validation covers unique paths, lifetimes, finite trajectory
arrays, normalized relative quaternions, matrix shapes/labels, TF endpoints and
absolute parents, event/segment bounds, body-frame matrix metadata, sparse-text
decimation, and object-tree/position-tree consistency. Publication uses a
temporary file plus atomic rename.

Unchanged inputs and core code produce a byte-identical recording in the same
pinned dependency environment. Verify two fresh outputs and compare them with
the app's committed recording:

```bash
tmp="$(mktemp -d)"
MVIZ_BAG_OUT="$tmp/a.bag" python cases/launch/make_bag.py
MVIZ_BAG_OUT="$tmp/b.bag" python cases/launch/make_bag.py
cmp "$tmp/a.bag" "$tmp/b.bag"
cmp "$tmp/a.bag" cases/launch/invented-ascent-multipart.bag
```

Cross-environment differences should be investigated with semantic catalog/raw
message comparisons rather than assumed to be harmless byte drift.
