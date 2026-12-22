# MissionViz Examples

Demo recording generation for [MissionViz](https://github.com/WyllDuck/MissionViz).
This repository owns the invented multipart launch scenario and its `make_bag.py`
entry point. The generated recording is a ROS1 `.bag` compatible with MissionViz
schema `1.0-bag`.

## Scope

This is the **demo-script split**: `make_bag.py` and `write_demo_bag.py` live here,
while the MissionViz app retains the core `missionviz_msgs` schema, reader, and
writer package. Consequently, the generator requires that core package from a
MissionViz checkout; it is not a standalone reimplementation of the message
library.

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
