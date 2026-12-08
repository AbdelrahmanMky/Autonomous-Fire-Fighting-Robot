"""Closed-loop robot controller state machine and centralized pump interlock (M7).

Coordinates vision polling, the pure ``compute_decision`` planner, one-command-
at-a-time Bluetooth execution, ack/obstacle/timeout/disconnect recovery, pump
safety interlocks, and atomic JSON state publication.

This module is pure production code and **never** imports ``simulation/``.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from datetime import datetime, timezone
import logging
import math
import time
from typing import Any

from bluetooth.bt_sender import AckResult, BluetoothError, BluetoothSender
from controller.state_writer import AtomicStateWriter
from navigation.command_translator import (
    RobotPose,
    apply_command_to_pose,
    is_facing_fire,
)
from navigation.grid import Grid
from navigation.planner import compute_decision
from shared.models import (
    DECISION_KEYS,
    ActionState,
    Cell,
    Command,
    Decision,
    ErrorCode,
    Heading,
)

logger = logging.getLogger("fire_robot.controller")

DEFAULT_RESYNC_FRAMES: int = 2
DEFAULT_BLOCKED_CELL_TTL_TICKS: int = 10
DEFAULT_MAX_SPRAY_S: float = 30.0
DEFAULT_AUTO_RECONNECT: bool = False


def _default_utc_now() -> datetime:
    return datetime.now(timezone.utc)


@dataclass(frozen=True)
class InterlockState:
    """Controller runtime snapshot inspected by ``may_send_water``."""

    controller_state: ActionState
    sender_connected: bool
    sender_uncertain: bool
    sender_has_pending_ack: bool
    pose_fresh_this_tick: bool


def may_send_water(
    decision: Mapping[str, Any],
    state: InterlockState | RobotController,
) -> tuple[bool, str]:
    """Centralized controller-level pump interlock (Master Plan §5, S2 & S3).

    ``W`` is permitted **only** when every condition below holds simultaneously:
    1. Planner ``decision["action_state"] == "ARRIVED"``.
    2. ``decision["water_allowed"] is True`` (never ``False`` or ``None``).
    3. Robot position equals ``target_standoff_cell`` and robot heading faces an
       orthogonally adjacent cell of ``selected_fire_cluster``.
    4. Controller is not in ``COMMUNICATION_ERROR``.
    5. ``BluetoothSender`` is connected.
    6. ``BluetoothSender`` is not ``uncertain`` and has zero pending acks.
    7. Robot pose was freshly observed in this tick (not stale/missing).

    Inputs:
        decision: schema-v1 decision dictionary produced by the planner.
        state: ``InterlockState`` snapshot or ``RobotController`` instance.
    Outputs:
        ``(allowed: bool, reason: str)`` where ``reason`` is ``"OK"`` when
        allowed or a human-readable refusal explanation when blocked.
    Failure behavior:
        Never raises on malformed ``decision`` fields — refuses ``W`` with a
        descriptive reason instead.
    """
    view = state.interlock_state() if isinstance(state, RobotController) else state

    if view.controller_state is ActionState.COMMUNICATION_ERROR:
        return False, "controller is in COMMUNICATION_ERROR"
    if not view.sender_connected:
        return False, "BluetoothSender is disconnected"
    if view.sender_uncertain:
        return False, "BluetoothSender movement state is uncertain"
    if view.sender_has_pending_ack:
        return False, "BluetoothSender has an unacknowledged command pending"
    if not view.pose_fresh_this_tick:
        return False, "robot pose was not freshly observed in this tick"

    if decision.get("action_state") != ActionState.ARRIVED.value:
        return (
            False,
            f"planner action_state is {decision.get('action_state')!r}, required 'ARRIVED'",
        )

    if decision.get("water_allowed") is not True:
        return (
            False,
            f"water_allowed is {decision.get('water_allowed')!r}, required True",
        )

    robot_pos = decision.get("robot_position")
    standoff = decision.get("target_standoff_cell")
    if (
        not isinstance(robot_pos, list)
        or len(robot_pos) != 2
        or robot_pos != standoff
    ):
        return (
            False,
            f"robot_position {robot_pos!r} is not at target_standoff_cell {standoff!r}",
        )

    robot_heading = decision.get("robot_heading")
    cluster = decision.get("selected_fire_cluster")
    cluster_cells = cluster.get("cells") if isinstance(cluster, Mapping) else None
    if not isinstance(robot_heading, str) or not isinstance(cluster_cells, list) or not cluster_cells:
        return False, "missing robot_heading or selected_fire_cluster cells"

    try:
        faces = is_facing_fire(robot_pos, robot_heading, cluster_cells)
    except Exception as exc:
        return False, f"facing-fire verification failed: {exc}"

    if not faces:
        return (
            False,
            f"robot at {robot_pos} heading {robot_heading!r} does not face fire cells {cluster_cells}",
        )

    return True, "OK"


class RobotController:
    """Closed-loop state machine driving ``BluetoothSender`` one command per tick."""

    def __init__(
        self,
        config: Mapping[str, Any],
        sender: BluetoothSender,
        vision_provider: Callable[..., dict[str, Any]],
        *,
        planner: Callable[..., dict[str, Any]] = compute_decision,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        now: Callable[[], datetime] = _default_utc_now,
        state_writer: AtomicStateWriter | None = None,
        on_tick: Callable[[], None] | None = None,
    ) -> None:
        """Initialize ``RobotController``.

        Inputs:
            config: validated shared config dictionary (copied defensively).
            sender: ``BluetoothSender`` instance.
            vision_provider: zero-arg (or optional-frame) callable returning a
                Member 1 vision dictionary.
            planner: pure planner callable matching ``compute_decision``.
            clock: monotonic clock ``() -> float``.
            sleep: sleep callable ``(seconds: float) -> None``.
            now: UTC datetime callable ``() -> datetime`` for ISO-8601 timestamps.
            state_writer: optional ``AtomicStateWriter`` (built from
                ``config["output"]`` when ``None``).
            on_tick: optional ``() -> None`` hook invoked once per tick (used by
                ``main.py`` in mock mode to advance ``world.tick`` without
                coupling ``controller/`` to ``simulation/``).
        Outputs:
            Initialized ``RobotController`` starting in ``ActionState.IDLE``.
        Failure behavior:
            ``ValueError``/``TypeError`` if ``config["controller"]`` or
            ``config["grid"]`` is invalid.
        """
        if not isinstance(config, Mapping):
            raise TypeError("config must be a mapping")
        ctrl_cfg = config.get("controller")
        if not isinstance(ctrl_cfg, Mapping):
            raise ValueError("config['controller'] must be a mapping")

        self._config: dict[str, Any] = dict(config)
        self._grid: Grid = Grid.from_config(config)
        self._sender = sender
        self._vision_provider = vision_provider
        self._planner = planner
        self._clock = clock
        self._sleep = sleep
        self._now = now
        self._state_writer = (
            state_writer
            if state_writer is not None
            else AtomicStateWriter.from_config(config)
        )
        self._on_tick = on_tick

        self._settle_time_s: float = _require_non_neg_float(
            ctrl_cfg, "settle_time_s"
        )
        self._tick_interval_s: float = _require_non_neg_float(
            ctrl_cfg, "tick_interval_s"
        )
        self._robot_lost_grace_frames: int = _require_non_neg_int(
            ctrl_cfg, "robot_lost_grace_frames"
        )
        self._max_obstacle_replans: int = _require_non_neg_int(
            ctrl_cfg, "max_obstacle_replans"
        )
        self._resync_frames: int = _optional_pos_int(
            ctrl_cfg, "resync_frames", DEFAULT_RESYNC_FRAMES
        )
        self._blocked_cell_ttl_ticks: int = _optional_pos_int(
            ctrl_cfg, "blocked_cell_ttl_ticks", DEFAULT_BLOCKED_CELL_TTL_TICKS
        )
        self._max_spray_s: float = _optional_pos_float(
            ctrl_cfg, "max_spray_s", DEFAULT_MAX_SPRAY_S
        )
        auto_rec = ctrl_cfg.get("auto_reconnect", DEFAULT_AUTO_RECONNECT)
        if type(auto_rec) is not bool:
            raise ValueError("controller.auto_reconnect must be a bool")
        self._auto_reconnect: bool = auto_rec

        self._state: ActionState = ActionState.IDLE
        self._pump_may_be_on: bool = False
        self._moving: bool = False
        self._flame_confirmed: bool = False
        self._obstacle_detected: bool = False

        self._expected_pose: RobotPose | None = None
        self._last_known_pose: RobotPose | None = None
        self._pose_fresh_this_tick: bool = False
        self._settle_pending: bool = False
        self._lost_frames: int = 0

        self._blocked_cells_ttl: dict[Cell, int] = {}
        self._awaiting_obstacle_replan: bool = False
        self._obstacle_replans: int = 0
        self._obstacle_latched: bool = False
        self._obstacle_stop_sent: bool = False

        self._spray_start_clock: float | None = None
        self._pump_shutoff_required: bool = False
        self._hold_latched: bool = False
        self._hold_error_code: ErrorCode | None = None
        self._hold_error_message: str | None = None
        self._hold_stop_sent: bool = False

        self._comm_resync_needed: bool = False
        self._resync_pose: RobotPose | None = None
        self._resync_streak: int = 0

        self._ticks: int = 0
        self._is_shutdown: bool = False
        self._last_published_state: dict[str, Any] | None = None

    @property
    def config(self) -> dict[str, Any]:
        """Shallow copy of the controller's active configuration."""
        return dict(self._config)

    @property
    def sender(self) -> BluetoothSender:
        """Bound ``BluetoothSender`` instance."""
        return self._sender

    @property
    def vision_provider(self) -> Callable[..., dict[str, Any]]:
        """Bound vision provider callable."""
        return self._vision_provider

    @property
    def state(self) -> ActionState:
        """Current controller ``ActionState``."""
        return self._state

    @property
    def ticks(self) -> int:
        """Total number of ``step()`` ticks executed so far."""
        return self._ticks

    @property
    def pump_may_be_on(self) -> bool:
        """Whether the water pump could currently be active."""
        return self._pump_may_be_on

    def interlock_state(self) -> InterlockState:
        """Build an ``InterlockState`` snapshot for ``may_send_water``.

        Inputs: none.
        Outputs: ``InterlockState``.
        Failure behavior: none.
        """
        return InterlockState(
            controller_state=self._state,
            sender_connected=self._sender.is_connected(),
            sender_uncertain=self._sender.uncertain or self._comm_resync_needed,
            sender_has_pending_ack=bool(self._sender.pending_acks),
            pose_fresh_this_tick=self._pose_fresh_this_tick,
        )

    def reset_obstacle_block(self) -> None:
        """Operator reset clearing a latched ``max_obstacle_replans`` block.

        Inputs: none.
        Outputs: none.
        Failure behavior: none.
        """
        self._obstacle_latched = False
        self._obstacle_stop_sent = False
        self._obstacle_replans = 0
        self._awaiting_obstacle_replan = False
        self._obstacle_detected = False
        if self._state is ActionState.OBSTACLE_BLOCKED:
            self._state = ActionState.IDLE
        logger.info("Operator reset obstacle block state")

    def reset_hold(self) -> None:
        """Operator reset clearing a latched ``SAFETY_HOLD`` (e.g. ``SPRAY_TIMEOUT``).

        Inputs: none.
        Outputs: none.
        Failure behavior: none.
        """
        self._hold_latched = False
        self._hold_error_code = None
        self._hold_error_message = None
        self._hold_stop_sent = False
        if self._state is ActionState.SAFETY_HOLD:
            self._state = ActionState.IDLE
        logger.info("Operator reset latched SAFETY_HOLD state")

    def step(self) -> dict[str, Any]:
        """Execute exactly one closed-loop control tick and write the state file.

        Inputs: none.
        Outputs:
            Full schema-v1 state dictionary written to ``state_writer``.
        Failure behavior:
            Handles vision, planner, and Bluetooth errors internally into safe
            error states; always writes the state file before returning.
        """
        self._ticks += 1
        self._pose_fresh_this_tick = False
        timestamp = self._now().isoformat()
        tick_warnings: list[str] = []

        # Step 1: Check sender connection (optional single auto-reconnect attempt).
        if not self._sender.is_connected():
            reconnected = False
            if self._auto_reconnect:
                try:
                    self._sender.connect()
                    self._sender.mark_uncertain()
                    self._comm_resync_needed = True
                    self._resync_pose = None
                    self._resync_streak = 0
                    reconnected = True
                    tick_warnings.append(
                        "BT_RECONNECTED: link re-established; awaiting pose resync"
                    )
                    logger.info("Auto-reconnect succeeded; requiring %d resync frame(s)", self._resync_frames)
                except BluetoothError as exc:
                    logger.warning("Auto-reconnect attempt failed: %s", exc)

            if not reconnected:
                self._best_effort_emergency_stop_and_pump_off_when_disconnected()
                self._state = ActionState.COMMUNICATION_ERROR
                if self._on_tick is not None:
                    self._on_tick()
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=ActionState.COMMUNICATION_ERROR,
                    error_code=ErrorCode.BT_DISCONNECTED,
                    error_message="Bluetooth link is disconnected",
                    warnings=tick_warnings,
                )

        # Step 2: Drain asynchronous K/O/B events before planning.
        async_obstacle = False
        try:
            self._sender.read_response()
            for ev in self._sender.pop_events():
                if ev is AckResult.B:
                    self._flame_confirmed = True
                elif ev is AckResult.O:
                    async_obstacle = True
            if self._sender.flame_confirmed:
                self._flame_confirmed = True
        except BluetoothError as exc:
            logger.error("Bluetooth error while draining inbound events: %s", exc)
            self._state = ActionState.COMMUNICATION_ERROR
            if self._on_tick is not None:
                self._on_tick()
            return self._publish_controller_only_state(
                timestamp=timestamp,
                action_state=ActionState.COMMUNICATION_ERROR,
                error_code=ErrorCode.BT_DISCONNECTED,
                error_message=f"Bluetooth read failure: {exc}",
                warnings=tick_warnings,
            )

        if async_obstacle:
            if self._on_tick is not None:
                self._on_tick()
            return self._handle_obstacle_event(
                timestamp=timestamp,
                pose_before_move=self._last_known_pose,
                warnings=tick_warnings,
            )

        # Step 3: Wait out post-K / post-O camera settle period BEFORE reading vision.
        if self._settle_pending:
            self._settle_pending = False
            if self._settle_time_s > 0:
                self._sleep(self._settle_time_s)

        # Advance tick hook (simulation world physics) once per tick before vision sample.
        if self._on_tick is not None:
            self._on_tick()

        # Step 4: Read vision frame defensively.
        try:
            vision = self._vision_provider()
        except Exception as exc:
            msg = f"VISION_ERROR: vision provider raised {type(exc).__name__}: {exc}"
            logger.error("%s", msg)
            tick_warnings.append(msg)
            self._expected_pose = None
            if self._pump_may_be_on:
                self._send_pump_off(tick_warnings)
            if self._moving and self._sender.is_connected():
                self._send_emergency_stop(tick_warnings)
            if not self._sender.is_connected():
                self._state = ActionState.COMMUNICATION_ERROR
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=ActionState.COMMUNICATION_ERROR,
                    error_code=ErrorCode.BT_DISCONNECTED,
                    error_message="Bluetooth disconnected during VISION_ERROR stop",
                    warnings=tick_warnings,
                )
            return self._publish_controller_only_state(
                timestamp=timestamp,
                action_state=self._state,
                warnings=tick_warnings,
            )

        # Inspect observed robot pose for Steps 5 & 6 (without duplicating planner logic).
        observed_pose, robot_explicitly_missing = _extract_valid_pose_if_present(
            vision,
            self._grid,
            active_motion_or_spray=(self._moving or self._pump_may_be_on),
        )

        # Step 5: Pose mismatch check against expected pose from last acked movement.
        if observed_pose is not None:
            self._pose_fresh_this_tick = True
            self._lost_frames = 0
            if self._expected_pose is not None and observed_pose != self._expected_pose:
                mismatch_msg = (
                    f"POSE_MISMATCH: expected {self._expected_pose.as_dict()}, "
                    f"observed {observed_pose.as_dict()}; trusting vision"
                )
                logger.warning("%s", mismatch_msg)
                tick_warnings.append(mismatch_msg)
            self._expected_pose = None
            self._last_known_pose = observed_pose
            # If vision observes the robot standing on a cell previously marked blocked,
            # that cell is clearly passable right now; clear it from blocked_cells_ttl.
            self._blocked_cells_ttl.pop(observed_pose.cell, None)

        # Step 6: Robot-lost grace frames handling (before escalating to ROBOT_NOT_DETECTED).
        if robot_explicitly_missing:
            self._expected_pose = None
            self._lost_frames += 1
            if self._lost_frames <= self._robot_lost_grace_frames:
                grace_msg = (
                    f"ROBOT_LOST_GRACE: robot not detected "
                    f"({self._lost_frames}/{self._robot_lost_grace_frames}); holding state"
                )
                logger.warning("%s", grace_msg)
                tick_warnings.append(grace_msg)
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=self._state,
                    warnings=tick_warnings,
                )

            # Beyond grace frames -> PLANNING_ERROR / ROBOT_NOT_DETECTED; S if moving, X if pump on.
            if self._moving and self._sender.is_connected():
                self._send_emergency_stop(tick_warnings)
            if self._pump_may_be_on and self._sender.is_connected():
                self._send_pump_off(tick_warnings)
            if not self._sender.is_connected():
                self._state = ActionState.COMMUNICATION_ERROR
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=ActionState.COMMUNICATION_ERROR,
                    error_code=ErrorCode.BT_DISCONNECTED,
                    error_message="Bluetooth disconnected while stopping for lost robot",
                    warnings=tick_warnings,
                )
            self._state = ActionState.PLANNING_ERROR
            return self._publish_controller_only_state(
                timestamp=timestamp,
                action_state=ActionState.PLANNING_ERROR,
                error_code=ErrorCode.ROBOT_NOT_DETECTED,
                error_message=(
                    f"Robot not detected for {self._lost_frames} consecutive frame(s) "
                    f"(grace={self._robot_lost_grace_frames})"
                ),
                warnings=tick_warnings,
            )

        # Retry pending pump shutoff ("X") every tick if a previous "X" timed out!
        if self._pump_shutoff_required and self._pump_may_be_on:
            x_ok = self._send_pump_off(tick_warnings)
            if not self._sender.is_connected():
                self._state = ActionState.COMMUNICATION_ERROR
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=ActionState.COMMUNICATION_ERROR,
                    error_code=ErrorCode.BT_DISCONNECTED,
                    error_message="Bluetooth disconnected during 'X' retry",
                    robot_pose=observed_pose,
                    warnings=tick_warnings,
                )
            if not x_ok:
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=self._state,
                    robot_pose=observed_pose,
                    warnings=tick_warnings,
                )

        # Communication timeout / reconnect resync gate: require resync_frames consecutive
        # frames with a detected robot and a stable pose before clear_uncertain().
        if self._sender.uncertain or self._comm_resync_needed:
            if self._pump_may_be_on:
                self._send_pump_off(tick_warnings)
                if not self._sender.is_connected():
                    self._state = ActionState.COMMUNICATION_ERROR
                    return self._publish_controller_only_state(
                        timestamp=timestamp,
                        action_state=ActionState.COMMUNICATION_ERROR,
                        error_code=ErrorCode.BT_DISCONNECTED,
                        error_message="Bluetooth disconnected during pump-off retry",
                        warnings=tick_warnings,
                    )
            if observed_pose is not None:
                if self._resync_pose == observed_pose:
                    self._resync_streak += 1
                else:
                    self._resync_pose = observed_pose
                    self._resync_streak = 1

                if self._resync_streak >= self._resync_frames:
                    self._sender.clear_uncertain()
                    self._comm_resync_needed = False
                    self._resync_pose = None
                    self._resync_streak = 0
                else:
                    self._state = ActionState.COMMUNICATION_ERROR
                    return self._publish_controller_only_state(
                        timestamp=timestamp,
                        action_state=ActionState.COMMUNICATION_ERROR,
                        error_code=ErrorCode.ACK_TIMEOUT,
                        error_message=(
                            f"Awaiting stable vision pose resync "
                            f"({self._resync_streak}/{self._resync_frames})"
                        ),
                        robot_pose=observed_pose,
                        warnings=tick_warnings,
                    )
            else:
                self._resync_pose = None
                self._resync_streak = 0
                self._state = ActionState.COMMUNICATION_ERROR
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=ActionState.COMMUNICATION_ERROR,
                    error_code=ErrorCode.ACK_TIMEOUT,
                    error_message="Cannot resync uncertain state without valid robot pose",
                    warnings=tick_warnings,
                )

        # Step 7: Build planner context (active blocked cells with remaining TTL > 0).
        active_blocked = [cell.as_list() for cell in sorted(self._blocked_cells_ttl)]
        context: dict[str, Any] = {
            "pump_on": self._pump_may_be_on,
            "moving": self._moving,
            "flame_confirmed": self._flame_confirmed,
            "blocked_cells": active_blocked,
            "last_ack": (
                self._sender.last_ack.value
                if self._sender.last_ack is not None
                else None
            ),
            "timestamp": timestamp,
            "bluetooth_connected": self._sender.is_connected(),
        }

        # Step 8: Run pure planner and apply controller state-machine policy.
        decision = dict(self._planner(vision, self._config, context))
        self._decrement_blocked_cells_ttl()

        return self._apply_policy_and_publish(
            decision=decision,
            observed_pose=observed_pose,
            timestamp=timestamp,
            tick_warnings=tick_warnings,
        )

    def run(
        self,
        max_ticks: int | None = None,
        stop_when: Callable[[dict[str, Any]], bool] | None = None,
    ) -> dict[str, Any]:
        """Run ``step()`` in a loop using the injected ``sleep`` for ``tick_interval_s``.

        Stops automatically when:
        - ``COMPLETED`` is reached and followed by an ``IDLE`` tick with no fire,
        - ``stop_when(state)`` returns ``True``, or
        - ``max_ticks`` ticks have executed.

        If ``step()`` raises an unexpected exception or ``KeyboardInterrupt``
        occurs, ``shutdown()`` is always called before re-raising.

        Inputs:
            max_ticks: optional positive maximum tick count (``None`` = unbounded).
            stop_when: optional predicate ``(state_dict) -> bool``.
        Outputs:
            The final state dictionary returned by ``step()``.
        Failure behavior:
            ``ValueError`` if ``max_ticks is not None and max_ticks <= 0``.
            Calls ``shutdown()`` and re-raises on unexpected exceptions / interrupts.
        """
        if max_ticks is not None and (type(max_ticks) is not int or max_ticks <= 0):
            raise ValueError(f"max_ticks must be a positive int or None, got {max_ticks!r}")

        saw_completed = False
        ticks_executed = 0
        last_state: dict[str, Any] = {}

        try:
            while True:
                last_state = self.step()
                ticks_executed += 1
                action = last_state.get("action_state")

                if action == ActionState.COMPLETED.value:
                    saw_completed = True
                elif (
                    saw_completed
                    and action == ActionState.IDLE.value
                    and not last_state.get("fire_clusters")
                ):
                    return last_state

                if stop_when is not None and stop_when(last_state):
                    return last_state

                if max_ticks is not None and ticks_executed >= max_ticks:
                    return last_state

                if self._tick_interval_s > 0:
                    self._sleep(self._tick_interval_s)
        except KeyboardInterrupt:
            logger.info("KeyboardInterrupt received in run(); executing clean shutdown")
            self.shutdown()
            raise
        except Exception:
            logger.exception("Unexpected exception in controller run(); executing clean shutdown")
            self.shutdown()
            raise

    def shutdown(self) -> None:
        """Idempotently send ``X`` and ``S``, disable pump interlock, disconnect, and write final state.

        Safe to call from ``finally`` blocks and signal handlers (S11). Swallows
        and logs any transport errors.

        Inputs: none.
        Outputs: none.
        Failure behavior: never raises.
        """
        if self._is_shutdown:
            return
        self._is_shutdown = True

        try:
            self._sender.set_pump_permitted(False)
        except Exception as exc:
            logger.warning("Error clearing pump_permitted during shutdown: %s", exc)

        if self._sender.is_connected():
            for emergency_cmd in (Command.X, Command.S):
                try:
                    self._sender.send_command(emergency_cmd)
                    if self._sender.expects_ack(emergency_cmd):
                        self._sender.wait_for_ack()
                except Exception as exc:
                    logger.warning(
                        "Best-effort %s during shutdown failed (ignored): %s",
                        emergency_cmd.value,
                        exc,
                    )

        self._pump_may_be_on = False
        self._pump_shutoff_required = False
        self._moving = False
        self._spray_start_clock = None

        try:
            self._sender.disconnect()
        except Exception as exc:
            logger.warning("Error disconnecting sender during shutdown: %s", exc)

        base = (
            dict(self._last_published_state)
            if self._last_published_state is not None
            else Decision(action_state=self._state).to_dict()
        )
        base["timestamp"] = self._now().isoformat()
        base["pump_on"] = False
        base["bluetooth_connected"] = False
        base["next_command"] = None
        base["commands_queue"] = []
        base["last_ack"] = (
            self._sender.last_ack.value if self._sender.last_ack is not None else None
        )
        base["command_log"] = self._sender.command_log()
        self._state_writer.write(base)
        self._last_published_state = base
        logger.info("RobotController shutdown complete")

    # ------------------------------------------------------------------
    # Internal policy & transition helpers
    # ------------------------------------------------------------------

    def _apply_policy_and_publish(
        self,
        *,
        decision: dict[str, Any],
        observed_pose: RobotPose | None,
        timestamp: str,
        tick_warnings: list[str],
    ) -> dict[str, Any]:
        # Latched SAFETY_HOLD (e.g. SPRAY_TIMEOUT watchdog) holds until reset_hold():
        if self._hold_latched:
            return self._enforce_latched_safety_hold(
                decision=decision,
                timestamp=timestamp,
                tick_warnings=tick_warnings,
            )

        # Latched OBSTACLE_BLOCKED (max_obstacle_replans reached) holds until reset_obstacle_block():
        if self._obstacle_latched:
            return self._enforce_latched_obstacle_block(
                decision=decision,
                timestamp=timestamp,
                tick_warnings=tick_warnings,
            )

        # Count obstacle replan when emerging from an obstacle event:
        if self._awaiting_obstacle_replan:
            self._awaiting_obstacle_replan = False
            if self._obstacle_replans >= self._max_obstacle_replans:
                self._obstacle_latched = True
                return self._enforce_latched_obstacle_block(
                    decision=decision,
                    timestamp=timestamp,
                    tick_warnings=tick_warnings,
                )
            self._obstacle_replans += 1

        planner_action = decision.get("action_state")

        # Safety invariant S4: if leaving SPRAYING / pump_may_be_on into ANY state
        # other than SPRAYING, turn the pump OFF ("X") first!
        if self._pump_may_be_on and planner_action != ActionState.SPRAYING.value:
            return self._handle_pump_shutoff_transition(
                decision=decision,
                planner_action=str(planner_action),
                timestamp=timestamp,
                tick_warnings=tick_warnings,
            )

        # 1. IDLE:
        if planner_action == ActionState.IDLE.value:
            if self._state is ActionState.COMPLETED or not decision.get("fire_clusters"):
                self._flame_confirmed = False
                self._sender.reset_flame()
            self._moving = False
            self._obstacle_detected = False
            self._state = ActionState.IDLE
            return self._finalize_and_write(
                decision,
                action_state=ActionState.IDLE,
                next_command=None,
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        # 2. PLANNING_ERROR from planner:
        if planner_action == ActionState.PLANNING_ERROR.value:
            if self._moving:
                self._send_emergency_stop(tick_warnings)
                if not self._sender.is_connected():
                    return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)
            self._state = ActionState.PLANNING_ERROR
            return self._finalize_and_write(
                decision,
                action_state=ActionState.PLANNING_ERROR,
                next_command=None,
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        # 3. SAFETY_HOLD from planner (water_allowed=False or ROBOT_IN_FIRE_CELL):
        if planner_action == ActionState.SAFETY_HOLD.value:
            self._sender.set_pump_permitted(False)
            sent_cmd: str | None = None
            if (
                self._moving
                or decision.get("error_code") == ErrorCode.ROBOT_IN_FIRE_CELL.value
            ) and not self._hold_stop_sent:
                sent_cmd = Command.S.value
                self._send_emergency_stop(tick_warnings)
                self._hold_stop_sent = True
                if not self._sender.is_connected():
                    return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)
            self._state = ActionState.SAFETY_HOLD
            return self._finalize_and_write(
                decision,
                action_state=ActionState.SAFETY_HOLD,
                next_command=sent_cmd,
                commands_queue=[],
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        self._hold_stop_sent = False

        # 4. NAVIGATING (one movement command at a time, wait for K, then settle):
        if planner_action == ActionState.NAVIGATING.value:
            if self._state is ActionState.IDLE:
                self._state = ActionState.PLANNING
            self._sender.set_pump_permitted(False)
            cmd_str = decision.get("next_command")
            if cmd_str not in ("F", "L", "R"):
                self._state = ActionState.PLANNING_ERROR
                return self._finalize_and_write(
                    decision,
                    action_state=ActionState.PLANNING_ERROR,
                    next_command=None,
                    error_code=ErrorCode.INTERNAL_ERROR,
                    error_message=f"Invalid NAVIGATING command {cmd_str!r}",
                    timestamp=timestamp,
                    extra_warnings=tick_warnings,
                )

            move_cmd = Command(cmd_str)
            ack = self._transmit_command(move_cmd)
            self._drain_flame_events()

            if ack is AckResult.K:
                self._moving = True
                self._obstacle_detected = False
                self._settle_pending = True
                if observed_pose is not None:
                    self._expected_pose = apply_command_to_pose(observed_pose, move_cmd)
                self._state = ActionState.NAVIGATING
                return self._finalize_and_write(
                    decision,
                    action_state=ActionState.NAVIGATING,
                    next_command=move_cmd.value,
                    timestamp=timestamp,
                    extra_warnings=tick_warnings,
                )

            if ack is AckResult.O:
                return self._handle_obstacle_event(
                    timestamp=timestamp,
                    pose_before_move=observed_pose,
                    warnings=tick_warnings,
                    base_decision=decision,
                )

            if ack is AckResult.TIMEOUT:
                return self._handle_ack_timeout(
                    decision=decision,
                    timed_out_cmd=move_cmd,
                    timestamp=timestamp,
                    tick_warnings=tick_warnings,
                )

            return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)

        # 5. ARRIVED -> run centralized pump interlock, then send W -> SPRAYING:
        if planner_action == ActionState.ARRIVED.value:
            self._moving = False
            self._obstacle_replans = 0
            self._obstacle_detected = False
            self._state = ActionState.ARRIVED

            allowed, reason = may_send_water(decision, self)
            if not allowed:
                msg = f"PUMP_INTERLOCK_REFUSED: {reason}"
                logger.error("%s", msg)
                tick_warnings.append(msg)
                self._sender.set_pump_permitted(False)
                self._state = ActionState.SAFETY_HOLD
                return self._finalize_and_write(
                    decision,
                    action_state=ActionState.SAFETY_HOLD,
                    next_command=None,
                    commands_queue=[],
                    timestamp=timestamp,
                    extra_warnings=tick_warnings,
                )

            self._sender.set_pump_permitted(True)
            self._pump_shutoff_required = False
            ack = self._transmit_command(
                Command.W,
                mark_pump_on_immediately=True,
            )
            self._drain_flame_events()

            if ack is AckResult.K:
                self._spray_start_clock = self._clock()
                self._state = ActionState.SPRAYING
                return self._finalize_and_write(
                    decision,
                    action_state=ActionState.SPRAYING,
                    next_command=Command.W.value,
                    commands_queue=[],
                    timestamp=timestamp,
                    extra_warnings=tick_warnings,
                )

            if ack is AckResult.O:
                return self._handle_obstacle_event(
                    timestamp=timestamp,
                    pose_before_move=observed_pose,
                    warnings=tick_warnings,
                    base_decision=decision,
                )

            if ack is AckResult.TIMEOUT:
                return self._handle_ack_timeout(
                    decision=decision,
                    timed_out_cmd=Command.W,
                    timestamp=timestamp,
                    tick_warnings=tick_warnings,
                )

            return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)

        # 6. SPRAYING -> check max_spray_s pump watchdog, else hold spray:
        if planner_action == ActionState.SPRAYING.value:
            self._moving = False
            if (
                self._spray_start_clock is not None
                and (self._clock() - self._spray_start_clock) > self._max_spray_s
            ):
                watchdog_msg = (
                    f"Pump spray duration exceeded max_spray_s ({self._max_spray_s}s); "
                    "cutting pump and latching SAFETY_HOLD"
                )
                logger.error("%s", watchdog_msg)
                tick_warnings.append(f"SPRAY_TIMEOUT: {watchdog_msg}")
                self._send_pump_off(tick_warnings)
                if not self._sender.is_connected():
                    return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)
                self._hold_latched = True
                self._hold_error_code = ErrorCode.SPRAY_TIMEOUT
                self._hold_error_message = watchdog_msg
                self._state = ActionState.SAFETY_HOLD
                return self._finalize_and_write(
                    decision,
                    action_state=ActionState.SAFETY_HOLD,
                    next_command=Command.X.value,
                    commands_queue=[],
                    error_code=ErrorCode.SPRAY_TIMEOUT,
                    error_message=watchdog_msg,
                    timestamp=timestamp,
                    extra_warnings=tick_warnings,
                )

            self._state = ActionState.SPRAYING
            return self._finalize_and_write(
                decision,
                action_state=ActionState.SPRAYING,
                next_command=None,
                commands_queue=[],
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        # 7. Fallback (e.g. COMPLETED when pump was already marked off):
        self._state = ActionState(str(planner_action))
        return self._finalize_and_write(
            decision,
            action_state=self._state,
            next_command=None,
            timestamp=timestamp,
            extra_warnings=tick_warnings,
        )

    def _handle_pump_shutoff_transition(
        self,
        *,
        decision: dict[str, Any],
        planner_action: str,
        timestamp: str,
        tick_warnings: list[str],
    ) -> dict[str, Any]:
        # If leaving spraying while also moving (defensive S4 + PLANNING_ERROR rule), stop motors too:
        if self._moving and planner_action in (
            ActionState.PLANNING_ERROR.value,
            ActionState.SAFETY_HOLD.value,
        ):
            self._send_emergency_stop(tick_warnings)
            if not self._sender.is_connected():
                return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)

        x_acked = self._send_pump_off(tick_warnings)
        if not self._sender.is_connected():
            return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)

        if not x_acked:
            # X timed out -> keep pump_may_be_on True and retry X on the next tick!
            return self._finalize_and_write(
                decision,
                action_state=self._state,
                next_command=Command.X.value,
                commands_queue=[],
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        if planner_action == ActionState.COMPLETED.value:
            self._state = ActionState.COMPLETED
            return self._finalize_and_write(
                decision,
                action_state=ActionState.COMPLETED,
                next_command=Command.X.value,
                commands_queue=[],
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        if planner_action == ActionState.SAFETY_HOLD.value:
            self._state = ActionState.SAFETY_HOLD
            return self._finalize_and_write(
                decision,
                action_state=ActionState.SAFETY_HOLD,
                next_command=Command.X.value,
                commands_queue=[],
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        if planner_action == ActionState.PLANNING_ERROR.value:
            self._state = ActionState.PLANNING_ERROR
            return self._finalize_and_write(
                decision,
                action_state=ActionState.PLANNING_ERROR,
                next_command=Command.X.value,
                commands_queue=[],
                timestamp=timestamp,
                extra_warnings=tick_warnings,
            )

        # Multi-fire / multi-cell cluster transition: current target cell cleared while
        # another fire remains (planner_action is NAVIGATING / ARRIVED). Pump is now
        # safely OFF; next tick will navigate with water off!
        self._state = ActionState.NAVIGATING
        return self._finalize_and_write(
            decision,
            action_state=ActionState.NAVIGATING,
            next_command=Command.X.value,
            commands_queue=[],
            timestamp=timestamp,
            extra_warnings=tick_warnings,
        )

    def _enforce_latched_safety_hold(
        self,
        *,
        decision: dict[str, Any],
        timestamp: str,
        tick_warnings: list[str],
    ) -> dict[str, Any]:
        self._sender.set_pump_permitted(False)
        sent_cmd: str | None = None
        if self._pump_may_be_on:
            sent_cmd = Command.X.value
            self._send_pump_off(tick_warnings)
            if not self._sender.is_connected():
                return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)
        elif self._moving and not self._hold_stop_sent:
            sent_cmd = Command.S.value
            self._send_emergency_stop(tick_warnings)
            self._hold_stop_sent = True
            if not self._sender.is_connected():
                return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)

        self._state = ActionState.SAFETY_HOLD
        return self._finalize_and_write(
            decision,
            action_state=ActionState.SAFETY_HOLD,
            next_command=sent_cmd,
            commands_queue=[],
            error_code=self._hold_error_code,
            error_message=self._hold_error_message,
            timestamp=timestamp,
            extra_warnings=tick_warnings,
        )

    def _enforce_latched_obstacle_block(
        self,
        *,
        decision: dict[str, Any],
        timestamp: str,
        tick_warnings: list[str],
    ) -> dict[str, Any]:
        self._sender.set_pump_permitted(False)
        sent_cmd: str | None = None
        if self._pump_may_be_on:
            sent_cmd = Command.X.value
            self._send_pump_off(tick_warnings)
            if not self._sender.is_connected():
                return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)
        if not self._obstacle_stop_sent:
            sent_cmd = Command.S.value
            self._send_emergency_stop(tick_warnings)
            self._obstacle_stop_sent = True
            if not self._sender.is_connected():
                return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)

        self._obstacle_detected = True
        self._state = ActionState.OBSTACLE_BLOCKED
        msg = (
            f"Obstacle replan limit ({self._max_obstacle_replans}) reached; "
            "holding until reset_obstacle_block()"
        )
        return self._finalize_and_write(
            decision,
            action_state=ActionState.OBSTACLE_BLOCKED,
            next_command=sent_cmd,
            commands_queue=[],
            error_code=ErrorCode.OBSTACLE,
            error_message=msg,
            timestamp=timestamp,
            extra_warnings=tick_warnings,
        )

    def _handle_obstacle_event(
        self,
        *,
        timestamp: str,
        pose_before_move: RobotPose | None,
        warnings: list[str],
        base_decision: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        self._moving = False
        self._expected_pose = None
        self._obstacle_detected = True
        self._settle_pending = True

        # S4: if obstacle triggers while pump may be on, shut off pump immediately!
        if self._pump_may_be_on:
            self._send_pump_off(warnings)
            if not self._sender.is_connected():
                if base_decision is not None:
                    return self._transition_to_bt_disconnected(
                        base_decision, timestamp, warnings
                    )
                self._state = ActionState.COMMUNICATION_ERROR
                return self._publish_controller_only_state(
                    timestamp=timestamp,
                    action_state=ActionState.COMMUNICATION_ERROR,
                    error_code=ErrorCode.BT_DISCONNECTED,
                    error_message="Bluetooth disconnected during obstacle pump shutoff",
                    warnings=warnings,
                )

        ref_pose = pose_before_move or self._last_known_pose
        if ref_pose is not None:
            blocked_ahead = Grid.step(ref_pose.cell, ref_pose.heading)
            if self._grid.in_bounds(blocked_ahead) and self._grid.is_free(blocked_ahead):
                self._blocked_cells_ttl[blocked_ahead] = self._blocked_cell_ttl_ticks
                warnings.append(
                    f"OBSTACLE_CELL_BLOCKED: marked {blocked_ahead.as_list()} blocked for "
                    f"{self._blocked_cell_ttl_ticks} tick(s)"
                )

        if self._obstacle_replans >= self._max_obstacle_replans:
            self._obstacle_latched = True
            self._awaiting_obstacle_replan = False
            decision_obj = (
                base_decision
                if base_decision is not None
                else Decision(action_state=ActionState.OBSTACLE_BLOCKED).to_dict()
            )
            return self._enforce_latched_obstacle_block(
                decision=decision_obj,
                timestamp=timestamp,
                tick_warnings=warnings,
            )

        self._awaiting_obstacle_replan = True
        self._state = ActionState.OBSTACLE_BLOCKED
        if base_decision is not None:
            return self._finalize_and_write(
                base_decision,
                action_state=ActionState.OBSTACLE_BLOCKED,
                next_command=None,
                commands_queue=[],
                timestamp=timestamp,
                extra_warnings=warnings,
            )
        return self._publish_controller_only_state(
            timestamp=timestamp,
            action_state=ActionState.OBSTACLE_BLOCKED,
            robot_pose=ref_pose,
            warnings=warnings,
        )

    def _handle_ack_timeout(
        self,
        *,
        decision: dict[str, Any],
        timed_out_cmd: Command,
        timestamp: str,
        tick_warnings: list[str],
    ) -> dict[str, Any]:
        # S6: NEVER retry the timed-out command. Best-effort S, plus X if pump may be on.
        self._expected_pose = None
        self._moving = False
        self._comm_resync_needed = True
        self._resync_pose = None
        self._resync_streak = 0
        self._sender.mark_uncertain()

        tick_warnings.append(
            f"ACK_TIMEOUT: command {timed_out_cmd.value!r} timed out; entering COMMUNICATION_ERROR without retry"
        )
        self._send_emergency_stop(tick_warnings)
        if self._pump_may_be_on and self._sender.is_connected():
            self._send_pump_off(tick_warnings)

        if not self._sender.is_connected():
            return self._transition_to_bt_disconnected(decision, timestamp, tick_warnings)

        self._state = ActionState.COMMUNICATION_ERROR
        return self._finalize_and_write(
            decision,
            action_state=ActionState.COMMUNICATION_ERROR,
            next_command=None,
            commands_queue=[],
            error_code=ErrorCode.ACK_TIMEOUT,
            error_message=f"Ack timeout waiting for {timed_out_cmd.value!r}",
            timestamp=timestamp,
            extra_warnings=tick_warnings,
        )

    def _transition_to_bt_disconnected(
        self,
        decision: dict[str, Any],
        timestamp: str,
        tick_warnings: list[str],
    ) -> dict[str, Any]:
        self._expected_pose = None
        self._moving = False
        self._state = ActionState.COMMUNICATION_ERROR
        return self._finalize_and_write(
            decision,
            action_state=ActionState.COMMUNICATION_ERROR,
            next_command=None,
            commands_queue=[],
            error_code=ErrorCode.BT_DISCONNECTED,
            error_message="Bluetooth connection lost",
            timestamp=timestamp,
            extra_warnings=tick_warnings,
        )

    def _transmit_command(
        self,
        cmd: Command,
        *,
        mark_pump_on_immediately: bool = False,
    ) -> AckResult:
        try:
            self._sender.send_command(cmd)
        except BluetoothError as exc:
            logger.error("Failed to send command %s: %s", cmd.value, exc)
            return AckResult.DISCONNECTED

        if mark_pump_on_immediately:
            self._pump_may_be_on = True

        if not self._sender.expects_ack(cmd):
            return AckResult.K

        return self._sender.wait_for_ack()

    def _send_pump_off(self, warnings: list[str]) -> bool:
        self._pump_shutoff_required = True
        self._sender.set_pump_permitted(False)
        ack = self._transmit_command(Command.X)
        self._drain_flame_events()
        if ack in (AckResult.K, AckResult.O):
            self._pump_may_be_on = False
            self._pump_shutoff_required = False
            self._spray_start_clock = None
            return True
        if ack is AckResult.TIMEOUT:
            warnings.append(
                "PUMP_OFF_ACK_TIMEOUT: 'X' timed out; keeping pump_on=True and retrying 'X' next tick"
            )
        return False

    def _send_emergency_stop(self, warnings: list[str]) -> None:
        self._moving = False
        ack = self._transmit_command(Command.S)
        self._drain_flame_events()
        if ack is AckResult.TIMEOUT:
            warnings.append("STOP_ACK_TIMEOUT: emergency 'S' timed out")

    def _best_effort_emergency_stop_and_pump_off_when_disconnected(self) -> None:
        self._moving = False
        try:
            self._sender.set_pump_permitted(False)
        except Exception as exc:
            logger.debug("Ignoring set_pump_permitted error while disconnected: %s", exc)
        for cmd in (
            (Command.S, Command.X) if self._pump_may_be_on else (Command.S,)
        ):
            try:
                self._sender.send_command(cmd)
            except BluetoothError as exc:
                logger.debug(
                    "Best-effort %s skipped because sender is disconnected: %s",
                    cmd.value,
                    exc,
                )

    def _drain_flame_events(self) -> None:
        for ev in self._sender.pop_events():
            if ev is AckResult.B:
                self._flame_confirmed = True
        if self._sender.flame_confirmed:
            self._flame_confirmed = True

    def _decrement_blocked_cells_ttl(self) -> None:
        expired: list[Cell] = []
        for cell, ttl in list(self._blocked_cells_ttl.items()):
            if ttl <= 1:
                expired.append(cell)
            else:
                self._blocked_cells_ttl[cell] = ttl - 1
        for cell in expired:
            del self._blocked_cells_ttl[cell]

    def _finalize_and_write(
        self,
        decision: dict[str, Any],
        *,
        action_state: ActionState,
        next_command: str | None = ...,  # type: ignore[assignment]
        commands_queue: list[str] | None = None,
        error_code: ErrorCode | None = ...,  # type: ignore[assignment]
        error_message: str | None = ...,  # type: ignore[assignment]
        timestamp: str,
        extra_warnings: list[str],
    ) -> dict[str, Any]:
        merged = dict(decision)
        merged["timestamp"] = timestamp
        merged["action_state"] = action_state.value
        if next_command is not ...:
            merged["next_command"] = next_command
        if commands_queue is not None:
            merged["commands_queue"] = list(commands_queue)
        if error_code is not ...:
            merged["error_code"] = (
                error_code.value if error_code is not None else None
            )
        if error_message is not ...:
            merged["error_message"] = error_message

        merged["last_ack"] = (
            self._sender.last_ack.value if self._sender.last_ack is not None else None
        )
        merged["flame_confirmed"] = self._flame_confirmed
        merged["pump_on"] = self._pump_may_be_on
        merged["bluetooth_connected"] = self._sender.is_connected()
        merged["obstacle_detected"] = self._obstacle_detected
        merged["command_log"] = self._sender.command_log()

        combined_warnings = list(merged.get("warnings") or [])
        for w in extra_warnings:
            if w not in combined_warnings:
                combined_warnings.append(w)
        merged["warnings"] = combined_warnings

        for required_key in DECISION_KEYS:
            if required_key not in merged:
                merged[required_key] = None

        self._state_writer.write(merged)
        self._last_published_state = merged
        return merged

    def _publish_controller_only_state(
        self,
        *,
        timestamp: str,
        action_state: ActionState,
        error_code: ErrorCode | None = None,
        error_message: str | None = None,
        robot_pose: RobotPose | None = None,
        warnings: list[str],
    ) -> dict[str, Any]:
        base = Decision(
            timestamp=timestamp,
            action_state=action_state,
            robot_position=robot_pose.cell.as_list() if robot_pose is not None else None,
            robot_heading=robot_pose.heading.value if robot_pose is not None else None,
            last_ack=(
                self._sender.last_ack.value
                if self._sender.last_ack is not None
                else None
            ),
            flame_confirmed=self._flame_confirmed,
            pump_on=self._pump_may_be_on,
            bluetooth_connected=self._sender.is_connected(),
            obstacle_detected=self._obstacle_detected,
            error_code=error_code,
            error_message=error_message,
            warnings=list(warnings),
            command_log=self._sender.command_log(),
        ).to_dict()
        self._state_writer.write(base)
        self._last_published_state = base
        return base


def _extract_valid_pose_if_present(
    vision: Any,
    grid: Grid,
    *,
    active_motion_or_spray: bool = False,
) -> tuple[RobotPose | None, bool]:
    """Return ``(valid_pose_or_None, explicitly_not_detected_bool)``."""
    if not isinstance(vision, Mapping):
        return None, False
    status = vision.get("status")
    if status not in ("SAFE", "SMOKE", "FIRE"):
        return None, False
    has_fire_list = (
        status == "FIRE"
        and isinstance(vision.get("fire_cells"), list)
        and len(vision["fire_cells"]) > 0
    )
    needs_pose = has_fire_list or active_motion_or_spray

    if "robot" not in vision:
        return None, needs_pose

    robot = vision["robot"]
    if not isinstance(robot, Mapping):
        return None, False
    detected = robot.get("detected")
    if type(detected) is not bool:
        return None, False
    if not detected:
        return None, needs_pose

    row = robot.get("row")
    col = robot.get("col")
    heading = robot.get("heading")
    if (
        type(row) is not int
        or type(col) is not int
        or not isinstance(heading, str)
        or heading not in ("N", "E", "S", "W")
    ):
        return None, False

    cell = Cell(row=row, col=col)
    if not grid.in_bounds(cell) or grid.is_wall(cell):
        return None, False
    return RobotPose(cell=cell, heading=Heading(heading)), False


def _require_non_neg_float(cfg: Mapping[str, Any], key: str) -> float:
    if key not in cfg:
        raise ValueError(f"controller.{key} is required")
    raw = cfg[key]
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(float(raw)):
        raise ValueError(f"controller.{key} must be a finite number")
    val = float(raw)
    if val < 0:
        raise ValueError(f"controller.{key} must be >= 0")
    return val


def _require_non_neg_int(cfg: Mapping[str, Any], key: str) -> int:
    if key not in cfg or type(cfg[key]) is not int or cfg[key] < 0:
        raise ValueError(f"controller.{key} must be an int >= 0")
    return cfg[key]


def _optional_pos_int(cfg: Mapping[str, Any], key: str, default: int) -> int:
    if key not in cfg:
        return default
    raw = cfg[key]
    if type(raw) is not int or raw < 1:
        raise ValueError(f"controller.{key} must be an int >= 1")
    return raw


def _optional_pos_float(cfg: Mapping[str, Any], key: str, default: float) -> float:
    if key not in cfg:
        return default
    raw = cfg[key]
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(float(raw)):
        raise ValueError(f"controller.{key} must be a finite number")
    val = float(raw)
    if val <= 0:
        raise ValueError(f"controller.{key} must be > 0")
    return val
