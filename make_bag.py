"""Regenerate the invented MissionViz demo recording.

When this repository is mounted as ``<MissionViz>/examples``, running
``python examples/make_bag.py`` writes to the app's ``data/recordings`` directory.
For a standalone checkout, set ``MVIZ_APP_ROOT`` to the MissionViz checkout that
provides the core :mod:`missionviz_msgs` package. ``MVIZ_BAG_OUT`` overrides the
output file in either layout.
"""

import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
APP_ROOT = Path(os.environ.get("MVIZ_APP_ROOT", str(HERE.parent))).resolve()

# The demo belongs to this repository; the schema/writer core remains in the
# MissionViz app (the intentionally limited scope of this split).
sys.path.insert(0, str(APP_ROOT))
sys.path.insert(0, str(HERE))
os.environ.setdefault(
    "MVIZ_BAG_OUT",
    str(APP_ROOT / "data" / "recordings" / "invented-ascent-multipart.bag"),
)

try:
    from write_demo_bag import main
except ModuleNotFoundError as exc:
    if exc.name and exc.name.split(".")[0] == "missionviz_msgs":
        raise SystemExit(
            "MissionViz core package not found. Set MVIZ_APP_ROOT to a MissionViz "
            "checkout containing missionviz_msgs/."
        ) from exc
    raise


if __name__ == "__main__":
    main()
