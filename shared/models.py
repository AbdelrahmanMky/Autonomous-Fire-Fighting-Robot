"""Domain enums and dataclasses shared by navigation, Bluetooth, and the controller.

These types describe the contracts in ``docs/CONTRACTS.md``. They do not perform
I/O.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


SCHEMA_VERSION: int = 1

DECISION_KEYS: tuple[str, ...] = (
    "schema_version",
    "timestamp",
    "action_state",
    "selected_fire_zone",
    "selected_fire_cluster",
    "target_standoff_cell",
    "path",
    "next_command",
    "commands_queue",
    "water_allowed",
    "priority_score",
    "robot_position",
    "robot_heading",
    "fire_clusters",
    "unreachable_clusters",
    "last_ack",
    "flame_confirmed",
    "pump_on",
    "bluetooth_connected",
    "obstacle_detected",
    "error_code",
    "error_message",
    "warnings",
    "command_log",
)


class Heading(str, Enum):
    """Robot heading. N is up, E is right, S is down, W is left.

    ``[0, 0]`` is the top-left (North-West) cell.
    """

    N = "N"
    E = "E"
    S = "S"
    W = "W"

    def turned(self, quarter_turns_clockwise: int) -> Heading:
        """Return the heading after clockwise quarter-turns.

        Inputs:
            quarter_turns_clockwise: number of 90° clockwise steps.
                Negative values turn counter-clockwise.
        Outputs:
            The resulting ``Heading``. Steps wrap modulo 4.
        Failure behavior:
            ``TypeError`` if the step count is not an ``int``. ``bool`` is rejected.
        """
        if type(quarter_turns_clockwise) is not int:
            raise TypeError("quarter_turns_clockwise must be an int")
        order = (Heading.N, Heading.E, Heading.S, Heading.W)
        index = order.index(self)
        return order[(index + quarter_turns_clockwise) % 4]


class ActionState(str, Enum):
    """Controller / decision action states published to Member 3."""

    IDLE = "IDLE"
    PLANNING = "PLANNING"
    NAVIGATING = "NAVIGATING"
    ARRIVED = "ARRIVED"
    SPRAYING = "SPRAYING"
    SAFETY_HOLD = "SAFETY_HOLD"
    OBSTACLE_BLOCKED = "OBSTACLE_BLOCKED"
    COMPLETED = "COMPLETED"
    COMMUNICATION_ERROR = "COMMUNICATION_ERROR"
    PLANNING_ERROR = "PLANNING_ERROR"


class ErrorCode(str, Enum):
    """Machine-readable reason when ``action_state`` carries a failure."""

    INVALID_INPUT = "INVALID_INPUT"
    ROBOT_NOT_DETECTED = "ROBOT_NOT_DETECTED"
    ROBOT_IN_FIRE_CELL = "ROBOT_IN_FIRE_CELL"
    NO_REACHABLE_STANDOFF = "NO_REACHABLE_STANDOFF"
    CONFIG_ERROR = "CONFIG_ERROR"
    ACK_TIMEOUT = "ACK_TIMEOUT"
    BT_DISCONNECTED = "BT_DISCONNECTED"
    OBSTACLE = "OBSTACLE"
    INTERNAL_ERROR = "INTERNAL_ERROR"
    SPRAY_TIMEOUT = "SPRAY_TIMEOUT"


class Command(str, Enum):
    """One laptop-to-Arduino protocol byte. ``W1`` / ``W0`` are not commands."""

    F = "F"
    L = "L"
    R = "R"
    S = "S"
    W = "W"
    X = "X"

    @classmethod
    def parse(cls, raw: str) -> Command:
        """Parse a single protocol command.

        Inputs:
            raw: the candidate command text.
        Outputs:
            The matching ``Command``.
        Failure behavior:
            ``ValueError`` if ``raw`` is not exactly ``F``, ``L``, ``R``, ``S``,
            ``W``, or ``X``. ``W1``, ``W0``, lowercase, and multi-character
            strings fail. The Bluetooth sender (M5) raises its own
            ``InvalidCommandError`` at the I/O boundary; this method is the
            shared parse rule.
        """
        try:
            return cls(raw)
        except ValueError as exc:
            raise ValueError(
                f"Invalid command {raw!r}. Protocol commands are F, L, R, S, W, X "
                "(W1/W0 are rejected)."
            ) from exc


class InboundCode(str, Enum):
    """One Arduino-to-laptop byte: ack, obstacle, or flame."""

    K = "K"
    O = "O"
    B = "B"


class AckResult(str, Enum):
    """Inbound event / outcome of waiting for a Bluetooth command ack."""

    K = "K"
    O = "O"
    B = "B"
    TIMEOUT = "TIMEOUT"
    DISCONNECTED = "DISCONNECTED"


@dataclass(frozen=True, order=True)
class Cell:
    """One grid coordinate. Row 0, column 0 is the North-West corner.

    Ordered lexicographically by ``(row, col)``. Inputs are the row and column
    indexes. There is no bounds check here; ``Grid`` (M1) owns the map.
    Failure behavior: frozen, so assignment raises ``FrozenInstanceError``.
    """

    row: int
    col: int

    def as_list(self) -> list[int]:
        """Return ``[row, col]`` for JSON contracts.

        Inputs: none beyond this cell.
        Outputs: a new two-integer list.
        Failure behavior: none.
        """
        return [self.row, self.col]


@dataclass(frozen=True)
class ZoneInfo:
    """Metadata for a named arena zone or the ``"default"`` fallback zone.

    Inputs:
        name: zone identifier (e.g. ``"electrical_room"`` or ``"default"``).
        weight: priority weight assigned to fires in this zone.
        water_allowed: whether water spraying is permitted in this zone.
    Failure behavior:
        Frozen dataclass; mutation raises ``FrozenInstanceError``.
    """

    name: str
    weight: float
    water_allowed: bool


@dataclass
class FireCluster:
    """A 4-connected group of fire cells with aggregated zone and standoff data.

    ``size`` must equal ``len(cells)``. ``zone`` is a config zone name or
    ``"default"`` (highest-weight touched zone, ties broken alphabetically).
    ``water_allowed`` is the logical AND across all zones touched by ``cells``.
    ``candidate_standoff_cells`` are sorted free, in-bounds, non-fire cells
    4-adjacent to any cell in ``cells``.
    """

    id: int
    cells: list[Cell]
    size: int
    zone: str
    water_allowed: bool = True
    candidate_standoff_cells: list[Cell] = field(default_factory=list)

    def __post_init__(self) -> None:
        """Reject a cluster whose declared size does not match its cells.

        Inputs: the fields already assigned on this instance.
        Outputs: none.
        Failure behavior: ``ValueError`` when ``size != len(cells)``.
        """
        if self.size != len(self.cells):
            raise ValueError(
                f"FireCluster {self.id} size is {self.size} but it has {len(self.cells)} cells"
            )

    def as_dict(self) -> dict[str, object]:
        """Serialize to the decision-schema cluster object.

        Inputs: none beyond this cluster.
        Outputs: dict with ``id``, ``cells`` as ``[row, col]`` lists, ``size``,
        ``zone``, ``water_allowed``, and ``candidate_standoff_cells``.
        Failure behavior: none.
        """
        return {
            "id": self.id,
            "cells": [cell.as_list() for cell in self.cells],
            "size": self.size,
            "zone": self.zone,
            "water_allowed": self.water_allowed,
            "candidate_standoff_cells": [
                cell.as_list() for cell in self.candidate_standoff_cells
            ],
        }


def _enum_value(value: Enum | None) -> str | None:
    if value is None:
        return None
    return str(value.value)


@dataclass
class Decision:
    """Schema v1 decision / state object published for Member 3.

    Every key in ``DECISION_KEYS`` is always present in ``to_dict``. Missing
    values are ``None`` (JSON null), never omitted.
    """

    schema_version: int = SCHEMA_VERSION
    timestamp: str | None = None
    action_state: ActionState = ActionState.IDLE
    selected_fire_zone: str | None = None
    selected_fire_cluster: dict[str, object] | None = None
    target_standoff_cell: list[int] | None = None
    path: list[list[int]] = field(default_factory=list)
    next_command: str | None = None
    commands_queue: list[str] = field(default_factory=list)
    water_allowed: bool | None = None
    priority_score: float | None = None
    robot_position: list[int] | None = None
    robot_heading: str | None = None
    fire_clusters: list[dict[str, object]] = field(default_factory=list)
    unreachable_clusters: list[dict[str, object]] = field(default_factory=list)
    last_ack: str | None = None
    flame_confirmed: bool = False
    pump_on: bool = False
    bluetooth_connected: bool = False
    obstacle_detected: bool = False
    error_code: ErrorCode | None = None
    error_message: str | None = None
    warnings: list[str] = field(default_factory=list)
    command_log: list[dict[str, object]] = field(default_factory=list)

    def to_dict(self) -> dict[str, object]:
        """Return the schema-v1 object with every required key present.

        Inputs: none beyond this decision.
        Outputs: a new dict suitable for JSON. Enums are their string values.
        Failure behavior: ``ValueError`` if ``schema_version`` is not
        ``SCHEMA_VERSION`` — callers must not publish an unknown schema.
        """
        if self.schema_version != SCHEMA_VERSION:
            raise ValueError(
                f"schema_version must be {SCHEMA_VERSION}, got {self.schema_version}"
            )
        payload: dict[str, object] = {
            "schema_version": self.schema_version,
            "timestamp": self.timestamp,
            "action_state": _enum_value(self.action_state),
            "selected_fire_zone": self.selected_fire_zone,
            "selected_fire_cluster": self.selected_fire_cluster,
            "target_standoff_cell": self.target_standoff_cell,
            "path": self.path,
            "next_command": self.next_command,
            "commands_queue": self.commands_queue,
            "water_allowed": self.water_allowed,
            "priority_score": self.priority_score,
            "robot_position": self.robot_position,
            "robot_heading": self.robot_heading,
            "fire_clusters": self.fire_clusters,
            "unreachable_clusters": self.unreachable_clusters,
            "last_ack": self.last_ack,
            "flame_confirmed": self.flame_confirmed,
            "pump_on": self.pump_on,
            "bluetooth_connected": self.bluetooth_connected,
            "obstacle_detected": self.obstacle_detected,
            "error_code": _enum_value(self.error_code),
            "error_message": self.error_message,
            "warnings": self.warnings,
            "command_log": self.command_log,
        }
        missing = [key for key in DECISION_KEYS if key not in payload]
        if missing:
            raise ValueError(f"decision is missing keys: {missing}")
        return payload
