"""Regenerate the invented MissionViz demo recording.

Entry point (from this repository root)::

    python cases/launch/make_bag.py

The :mod:`missionviz_msgs` schema/writer package lives in THIS repository
(``missionviz_msgs/`` at the root), so generation is standalone — no
MissionViz app checkout is needed for imports. The output defaults to the
app's ``data/recordings`` directory when this repository is mounted as
``<MissionViz>/generator``; set ``MVIZ_APP_ROOT`` to the MissionViz checkout
when running standalone, and ``MVIZ_BAG_OUT`` to override the output file in
either layout.
"""

import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent            # cases/launch
REPO_ROOT = HERE.parent.parent                    # generator repo root
APP_ROOT = Path(os.environ.get("MVIZ_APP_ROOT", str(REPO_ROOT.parent))).resolve()

# missionviz_msgs/ lives at the repo root; write_demo_bag.py sits next to this file.
sys.path.insert(0, str(REPO_ROOT))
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
            "missionviz_msgs package not found at the repository root — "
            "is this a complete MissionViz-Generator checkout?"
        ) from exc
    raise


if __name__ == "__main__":
    main()
