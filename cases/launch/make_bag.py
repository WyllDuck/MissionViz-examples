"""Regenerate the invented MissionViz demo recording.

Entry point (from this repository root)::

    python cases/launch/make_bag.py

The :mod:`missionviz_msgs` schema/writer package lives in THIS repository
(``missionviz_msgs/`` at the root), so generation is standalone — no
MissionViz app checkout is needed. The output defaults to this case's own
recording, ``cases/launch/invented-ascent-multipart.bag`` (the file the
MissionViz app opens by default when this repository is mounted as
``<MissionViz>/generator``); set ``MVIZ_BAG_OUT`` to override the output file.
"""

import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent            # cases/launch
REPO_ROOT = HERE.parent.parent                    # generator repo root

# missionviz_msgs/ lives at the repo root; write_demo_bag.py sits next to this file.
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(HERE))
os.environ.setdefault("MVIZ_BAG_OUT", str(HERE / "invented-ascent-multipart.bag"))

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
