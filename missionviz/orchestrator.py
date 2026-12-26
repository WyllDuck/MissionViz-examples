"""The orchestrator — polices the MissionViz rules, then calls the translator.

`Orchestrator.generate()` is a template method: validate the user's data
against every rule (fail fast — one error listing all violations, nothing
written), then hand the recording dict to the translator, which provides the
file. Inherit `Orchestrator` (or `MissionVizOrchestrator`) to customize the
rule set or the translator.
"""

from abc import ABC, abstractmethod
from pathlib import Path

from .model import Recording
from .rules import (Rule, Violation, ReservedNamespaceRule, PositionRule,
                    ObjectTreeRule, ConnectionRule, GeometryRule, StateRule,
                    LifecycleRule)
from .translator import Translator, Ros1BagTranslator


class RuleViolationError(Exception):
    """Raised by generate() when any rule fails — nothing was written."""

    def __init__(self, violations: list[Violation]):
        self.violations = list(violations)
        report = "\n".join(f"  - {v}" for v in self.violations)
        super().__init__(f"MissionViz rule violations ({len(self.violations)}) — "
                         f"nothing was written:\n{report}")


class Orchestrator(ABC):
    """Base orchestrator: validate (police rules) then translate."""

    def __init__(self, rules: list[Rule], translator: Translator):
        self.rules = list(rules)
        self.translator = translator

    def generate(self, recording: Recording, out_path) -> Path:
        """Validate `recording` against every rule, then write the file.

        Raises RuleViolationError listing all violations; nothing is written
        when any rule fails.
        """
        violations = self.validate(recording)
        if violations:
            raise RuleViolationError(violations)
        return self.translate(recording, out_path)

    def validate(self, recording: Recording) -> list[Violation]:
        """Run every rule and collect all violations."""
        return [v for rule in self.rules for v in rule.check(recording)]

    @abstractmethod
    def translate(self, recording: Recording, out_path) -> Path:
        """Hand the validated recording to the translator."""
        raise NotImplementedError


class MissionVizOrchestrator(Orchestrator):
    """The default orchestrator: the full MissionViz rule set + ROS1 .bag."""

    DEFAULT_RULES = (ReservedNamespaceRule, PositionRule, ObjectTreeRule,
                     ConnectionRule, GeometryRule, StateRule, LifecycleRule)

    def __init__(self, rules: list[Rule] | None = None, translator: Translator | None = None):
        super().__init__(rules if rules is not None else [r() for r in self.DEFAULT_RULES],
                         translator if translator is not None else Ros1BagTranslator())

    def translate(self, recording: Recording, out_path) -> Path:
        return self.translator.translate(recording.to_dict(), out_path)
