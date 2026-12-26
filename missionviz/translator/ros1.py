"""ROS1 .bag translator — the concrete Translator for MissionViz recordings.

Writes a validated recording dict as a ROS1 .bag (rosbag1 format, lz4 chunks)
via the append-style `Rosbag` builder and the `write_bag` dict writer, both
living in this subfolder. Publication is atomic (temp file + rename).
"""

from pathlib import Path

from .base import Translator
from .bagio import write_bag


class Ros1BagTranslator(Translator):
    """Translate a recording dict to a ROS1 .bag file."""

    def __init__(self, compression: str = "lz4", typestore=None):
        self.compression = compression
        self.typestore = typestore

    def translate(self, recording: dict, out_path) -> Path:
        return write_bag(out_path, recording,
                         typestore=self.typestore, compression=self.compression)
