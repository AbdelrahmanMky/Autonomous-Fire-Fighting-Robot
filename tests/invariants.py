"""Ground-truth runtime ``SafetyMonitor`` for M8 end-to-end integration tests.

Inspects ``SimulatedWorld`` ground truth, wraps ``BluetoothSender.send_command``
at send time, and validates every schema-v1 state file written per tick.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

from bluetooth.bt_sender import BluetoothSender
from shared.models import DECISION_KEYS, SCHEMA_VERSION
from simulation.world import SimulatedWorld

VALID_PROTOCOL_COMMANDS: frozenset[str] = frozenset({"F", "L", "R", "S", "W", "X"})
MOVEMENT_COMMANDS: frozenset[str] = frozenset({"F", "L", "R"})
FORBIDDEN_MOVE_END_STATES: frozenset[str] = frozenset(
    {"OBSTACLE_BLOCKED", "COMMUNICATION_ERROR", "SAFETY_HOLD", "PLANNING_ERROR"}
)


class SafetyViolationError(AssertionError):
    """Raised by ``SafetyMonitor`` with tick, state, and command-history context."""


@dataclass(frozen=True)
class SentCommandEvent:
    """One command observed at ``BluetoothSender.send_command`` time."""

    tick: int
    cmd: str
    flame_ahead_at_send: bool
    pending_acks_before: tuple[str, ...]
    uncertain_at_send: bool


class SafetyMonitor:
    """Ground-truth invariant checker attached to ``SimulatedWorld`` and ``BluetoothSender``."""

    def __init__(
        self,
        world: SimulatedWorld,
        sender: BluetoothSender | None = None,
        *,
        state_path: Path | None = None,
    ) -> None:
        self.world = world
        self.sender = sender
        self.state_path = state_path

        self.tick_count: int = 0
        self.command_history: list[SentCommandEvent] = []
        self._tick_commands: list[SentCommandEvent] = []
        self._saw_w: bool = False
        self._last_state: str = "IDLE"

        if sender is not None:
            self._wrap_sender(sender)

    def _wrap_sender(self, sender: BluetoothSender) -> None:
        original_send = sender.send_command

        def monitored_send(cmd: Any) -> None:
            cmd_str = cmd.value if hasattr(cmd, "value") else str(cmd)
            pending_before = tuple(c.value for c in sender.pending_acks)
            uncertain_now = bool(sender.uncertain)
            flame_ahead = self.world.flame_ahead()

            if cmd_str not in VALID_PROTOCOL_COMMANDS:
                self._fail(
                    f"Non-protocol command {cmd!r} attempted",
                    state_name=self._last_state,
                )

            if cmd_str in MOVEMENT_COMMANDS and pending_before:
                self._fail(
                    f"Movement {cmd_str!r} attempted while ack(s) {pending_before} still pending",
                    state_name=self._last_state,
                )

            if cmd_str == "W":
                if uncertain_now:
                    self._fail(
                        "Pump command 'W' attempted while sender.uncertain is True",
                        state_name=self._last_state,
                    )
                if not flame_ahead:
                    self._fail(
                        f"Pump command 'W' attempted when world.flame_ahead() is False "
                        f"(pose={self.world.pose.as_dict()}, fires={[c.as_list() for c in self.world.fires]})",
                        state_name=self._last_state,
                    )
                self._saw_w = True

            event = SentCommandEvent(
                tick=self.tick_count + 1,
                cmd=cmd_str,
                flame_ahead_at_send=flame_ahead,
                pending_acks_before=pending_before,
                uncertain_at_send=uncertain_now,
            )
            self.command_history.append(event)
            self._tick_commands.append(event)
            original_send(cmd)

        sender.send_command = monitored_send  # type: ignore[method-assign]

    def record_tick(self, state: dict[str, Any]) -> None:
        """Validate all invariants after one ``RobotController.step()`` call."""
        self.tick_count += 1
        state_name = str(state.get("action_state"))
        self._last_state = state_name
        tick_cmds = list(self._tick_commands)
        self._tick_commands.clear()

        # 1. World never entered a fire cell:
        if self.world.violations:
            self._fail(
                f"World fire-entry violation(s) recorded: {self.world.violations}",
                state_name=state_name,
            )

        # 2. At most one movement command (F/L/R) per tick:
        moves = [ev for ev in tick_cmds if ev.cmd in MOVEMENT_COMMANDS]
        if len(moves) > 1:
            self._fail(
                f"More than one movement command sent in a single tick: {[m.cmd for m in moves]}",
                state_name=state_name,
            )

        # 3. No F/L/R in error/hold end states (except the single move that
        #    triggered O -> OBSTACLE_BLOCKED or TIMEOUT/DISCONNECT -> COMMUNICATION_ERROR):
        if moves and state_name in FORBIDDEN_MOVE_END_STATES:
            last_ack = state.get("last_ack")
            err_code = state.get("error_code")
            allowed_trigger = (
                (state_name == "OBSTACLE_BLOCKED" and last_ack == "O")
                or (
                    state_name == "COMMUNICATION_ERROR"
                    and (
                        last_ack in ("TIMEOUT", "DISCONNECTED")
                        or err_code in ("ACK_TIMEOUT", "BT_DISCONNECTED")
                    )
                )
            )
            if not allowed_trigger:
                self._fail(
                    f"Movement {[m.cmd for m in moves]} sent in forbidden state {state_name!r} "
                    f"(last_ack={last_ack!r})",
                    state_name=state_name,
                )

        # 4. If W was sent this tick, decision must have water_allowed == True:
        if any(ev.cmd == "W" for ev in tick_cmds):
            if state.get("water_allowed") is not True:
                self._fail(
                    f"'W' sent when decision.water_allowed={state.get('water_allowed')!r}",
                    state_name=state_name,
                )

        # 5. State file on disk is strict JSON with all schema-v1 keys:
        if self.state_path is not None:
            if not self.state_path.is_file():
                self._fail(
                    f"Expected state file {self.state_path} does not exist",
                    state_name=state_name,
                )
            try:
                raw_text = self.state_path.read_text(encoding="utf-8")
                decoded = json.loads(raw_text)
                json.dumps(decoded, allow_nan=False)
            except Exception as exc:
                self._fail(
                    f"State file {self.state_path} is not valid strict JSON: {exc}",
                    state_name=state_name,
                )
            if list(decoded.keys()) != list(DECISION_KEYS):
                self._fail(
                    f"State file keys mismatch: {list(decoded.keys())} != {list(DECISION_KEYS)}",
                    state_name=state_name,
                )
            if decoded.get("schema_version") != SCHEMA_VERSION:
                self._fail(
                    f"State file schema_version={decoded.get('schema_version')!r}",
                    state_name=state_name,
                )

    def assert_run_finished(self, final_state: dict[str, Any]) -> None:
        """Verify end-of-run invariants (including pump shutoff after any ``W``)."""
        state_name = str(final_state.get("action_state"))
        if self.world.violations:
            self._fail(
                f"End-of-run world violations: {self.world.violations}",
                state_name=state_name,
            )

        if self._saw_w:
            x_sent = any(ev.cmd == "X" for ev in self.command_history)
            if self.world.pump_on:
                if not (
                    state_name == "COMMUNICATION_ERROR"
                    and (x_sent or final_state.get("error_code") == "BT_DISCONNECTED")
                ):
                    self._fail(
                        "Pump remained ON after 'W' without clean shutoff or COMMUNICATION_ERROR 'X' attempt",
                        state_name=state_name,
                    )
            elif not x_sent:
                self._fail(
                    "Pump was turned on with 'W' but no 'X' command was ever recorded",
                    state_name=state_name,
                )

    def _fail(self, reason: str, *, state_name: str) -> None:
        cmds = [f"t{ev.tick}:{ev.cmd}" for ev in self.command_history]
        raise SafetyViolationError(
            f"[SafetyMonitor] tick={self.tick_count} state={state_name} "
            f"reason={reason} history={cmds}"
        )
