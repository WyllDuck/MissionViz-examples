"""Translator base class — the missionviz module's writing layer.

A Translator turns a validated recording dict into a recording file. The
orchestrator (missionviz.orchestrator) polices the MissionViz rules and then
calls the translator to provide the file; subclasses decide the on-disk
format (ROS1 .bag today).
"""

from abc import ABC, abstractmethod
from pathlib import Path


class Translator(ABC):
    """Base class for recording-file translators."""

    @abstractmethod
    def translate(self, recording: dict, out_path) -> Path:
        """Write `recording` (a recording dict) to `out_path`; return the path."""
        raise NotImplementedError
