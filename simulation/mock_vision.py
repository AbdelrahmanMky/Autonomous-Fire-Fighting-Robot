"""Mock vision providers matching Member 1's ``get_vision_state(frame)`` contract (M6).

**MOCK SOFTWARE DATA ONLY**: Every returned payload includes ``"_mock": True``
so simulated frames can never be mistaken for real camera/CNN/ArUco output.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import copy
import math
from typing import TYPE_CHECKING, Any

from simulation.world import SimulatedWorld

if TYPE_CHECKING:
    from simulation.scenarios import Scenario

DEFAULT_MOCK_FIRE_CONF: float = 0.94  # EXAMPLE unapproved mock confidence


class MockVisionProvider:
    """Callable vision provider reading live state from a ``SimulatedWorld`` (or ``Scenario``).

    Matches ``vision.detector.get_vision_state(frame=None) -> dict`` so
    ``main.py`` can swap providers solely via ``config["vision"]["source"]``.
    """

    def __init__(
        self,
        source: SimulatedWorld | Scenario,
        *,
        conf: float = DEFAULT_MOCK_FIRE_CONF,
    ) -> None:
        """Bind a ``MockVisionProvider`` to a ``SimulatedWorld`` or ``Scenario``.

        Inputs:
            source: ``SimulatedWorld`` instance or ``Scenario`` (from which a
                fresh ``SimulatedWorld`` is built via ``source.build_world()``).
            conf: mock confidence in ``[0.0, 1.0]`` reported on each fire cell
                (default ``0.94``, EXAMPLE).
        Outputs:
            Callable ``MockVisionProvider``.
        Failure behavior:
            ``TypeError`` if ``source`` is neither a ``SimulatedWorld`` nor a
            ``Scenario``; ``ValueError`` if ``conf`` is outside ``[0.0, 1.0]``.
        """
        if (
            isinstance(conf, bool)
            or not isinstance(conf, (int, float))
            or not math.isfinite(float(conf))
            or not (0.0 <= float(conf) <= 1.0)
        ):
            raise ValueError(f"conf must be a finite float in [0, 1], got {conf!r}")

        if isinstance(source, SimulatedWorld):
            self._world = source
        elif hasattr(source, "build_world") and callable(source.build_world):
            world = source.build_world()
            if not isinstance(world, SimulatedWorld):
                raise TypeError("source.build_world() did not return a SimulatedWorld")
            self._world = world
        else:
            raise TypeError(
                f"source must be a SimulatedWorld or Scenario, got {type(source).__name__}"
            )

        self._conf = float(conf)

    @property
    def world(self) -> SimulatedWorld:
        """Underlying ``SimulatedWorld`` backing this provider."""
        return self._world

    def __call__(self, frame: Any = None) -> dict[str, Any]:
        """Return a fresh deep-copied Member 1 vision dict (plus ``"_mock": True``).

        Inputs:
            frame: optional camera frame argument (ignored in mock mode; kept
                for signature parity with ``get_vision_state(frame)``).
        Outputs:
            ``{"status": "SAFE"|"SMOKE"|"FIRE", "fire_cells": [...], "robot": {...}, "_mock": True}``.
        Failure behavior: none.
        """
        del frame  # Unused in mock mode; accepted for interface compatibility.
        fires = self._world.fires
        if fires:
            status = "FIRE"
        elif self._world.smoke:
            status = "SMOKE"
        else:
            status = "SAFE"

        fire_cells = [
            {"row": cell.row, "col": cell.col, "conf": self._conf}
            for cell in fires
        ]

        if self._world.robot_visible:
            robot: dict[str, Any] = {
                "detected": True,
                "row": self._world.robot_cell.row,
                "col": self._world.robot_cell.col,
                "heading": self._world.robot_heading.value,
            }
        else:
            robot = {"detected": False}

        return {
            "status": status,
            "fire_cells": fire_cells,
            "robot": robot,
            "_mock": True,
        }


class StepSequenceProvider:
    """Scripted sequence of vision dicts for deterministic multi-frame tests.

    Returns one deep-copied vision state per call and repeats the final state
    once the end of the sequence is reached.
    """

    def __init__(self, states: Sequence[Mapping[str, Any]]) -> None:
        """Initialize with a non-empty sequence of vision dicts.

        Inputs:
            states: non-empty sequence of vision state mappings.
        Outputs:
            Callable ``StepSequenceProvider``.
        Failure behavior:
            ``TypeError``/``ValueError`` if ``states`` is empty or contains
            non-mapping elements.
        """
        if isinstance(states, (str, bytes)) or not isinstance(states, Sequence):
            raise TypeError(
                f"states must be a sequence of dicts, got {type(states).__name__}"
            )
        if not states:
            raise ValueError("states must contain at least one vision dict")

        copied: list[dict[str, Any]] = []
        for idx, state in enumerate(states):
            if not isinstance(state, Mapping):
                raise TypeError(
                    f"states[{idx}] must be a mapping, got {type(state).__name__}"
                )
            item = copy.deepcopy(dict(state))
            item.setdefault("_mock", True)
            copied.append(item)

        self._states = copied
        self._index: int = 0

    @property
    def index(self) -> int:
        """Current step index (clamped at ``len(states) - 1`` after exhaustion)."""
        return self._index

    def __call__(self, frame: Any = None) -> dict[str, Any]:
        """Return a deep copy of the current vision dict and advance the cursor.

        Inputs:
            frame: optional unused frame parameter.
        Outputs:
            Deep-copied vision dict with ``"_mock": True``.
        Failure behavior: none.
        """
        del frame
        payload = copy.deepcopy(self._states[self._index])
        if self._index < len(self._states) - 1:
            self._index += 1
        return payload
