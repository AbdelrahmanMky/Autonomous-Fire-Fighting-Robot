"""Simulation package: virtual arena, mock vision providers, and mock scenarios (M6).

**SOFTWARE TEST / SIMULATION TOOLS ONLY**: Nothing in ``simulation/`` is
imported by production packages (``navigation/``, ``bluetooth/``, ``shared/``);
``main.py`` wires simulation providers explicitly only when configured in mock mode.
"""

from __future__ import annotations

from simulation.mock_vision import (
    DEFAULT_MOCK_FIRE_CONF,
    MockVisionProvider,
    StepSequenceProvider,
)
from simulation.scenarios import (
    ExpectedFirstDecision,
    Scenario,
    get_scenario,
    list_scenarios,
)
from simulation.world import DEFAULT_SPRAY_TICKS_TO_EXTINGUISH, SimulatedWorld

__all__ = [
    "DEFAULT_MOCK_FIRE_CONF",
    "DEFAULT_SPRAY_TICKS_TO_EXTINGUISH",
    "ExpectedFirstDecision",
    "MockVisionProvider",
    "Scenario",
    "SimulatedWorld",
    "StepSequenceProvider",
    "get_scenario",
    "list_scenarios",
]
