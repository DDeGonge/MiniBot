"""
planning/base_planner.py  —  MiniBot Chess Swarm Coordinator

Abstract base class for all path planning algorithms.
New planners must subclass BasePlanner and implement plan_moves().

Chess engine integration point:
    BasePlanner.plan_moves() accepts an optional ``validator`` callable.
    When provided, it is called before each move is added to the output list.
    Signature: validator(piece_id, target_x_mm, target_y_mm) -> bool
    This is the injection point for a chess rules engine.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from config import PLANNING

# ---------------------------------------------------------------------------
# MoveCommand — the unit of work returned by a planner
# ---------------------------------------------------------------------------


@dataclass
class MoveCommand:
    """Represents a single motor move to be sent to one robot.

    Attributes:
        piece_id:      Target robot ID (0x01–0x22).
        target_x_mm:   Destination X in playing-area mm.
        target_y_mm:   Destination Y in playing-area mm.
        target_theta:  Target orientation in degrees. None = don't change.
        duration_ms:   Time budget for the move in milliseconds. The wire
                       carries no speed field, so the firmware derives
                       velocity as distance / duration_ms — this value IS the
                       speed command.
        sequence_num:  Planner-assigned ordering. Lower numbers move first.
        uci_move:      Optional algebraic notation for chess engine logging.
        planner_debug:  Optional planner debug note for queue/log visibility.
        rotateOnly:     True = the command turns the robot in place. It goes out
                        on the wire as the firmware's rotate_only flag, which
                        makes the bot ignore x/y and anchor the turn to the
                        point it actually stands on.
        correctAfterMove:
                        True = the firmware runs its position-correction loop
                        after this move (wait for a fresh sensed pose, then
                        drive back into tolerance).
    """

    piece_id: int
    target_x_mm: float
    target_y_mm: float
    target_theta: Optional[float] = None
    duration_ms: int = PLANNING.DEFAULT_MOVE_DURATION_MS
    sequence_num: int = 0
    uci_move: Optional[str] = None
    planner_debug: Optional[str] = None
    rotateOnly: bool = False
    correctAfterMove: bool = False

    def distance_mm(self, from_x: float, from_y: float) -> float:
        """Euclidean distance from a given origin to this command's target."""
        return math.hypot(self.target_x_mm - from_x, self.target_y_mm - from_y)


# ---------------------------------------------------------------------------
# BasePlanner
# ---------------------------------------------------------------------------


class BasePlanner(ABC):
    """Abstract base class for path planning algorithms.

    Subclasses implement plan_moves() to translate a dict of desired target
    positions into an ordered list of MoveCommand objects.

    The validator callback is the integration point for the chess rules engine.
    Pass a callable that returns False for illegal moves; the planner must
    then skip or handle those moves appropriately.
    """

    @property
    def name(self) -> str:
        """Human-readable planner name shown in the GUI dropdown."""
        return self.__class__.__name__

    @abstractmethod
    def plan_moves(
        self,
        piece_positions: Dict[int, Tuple[float, float]],
        targets: Dict[int, Tuple[float, float]],
        orientations: Optional[Dict[int, float]] = None,
        validator: Optional[Callable[[int, float, float], bool]] = None,
    ) -> List[MoveCommand]:
        """Generate an ordered list of move commands.

        CHESS ENGINE INTEGRATION POINT:
            If ``validator`` is provided, call it before including each move:
                if not validator(piece_id, target_x, target_y):
                    # skip or handle illegal move
                    continue

        Args:
            piece_positions:
                Dict mapping piece_id → current (x_mm, y_mm).
            targets:
                Dict mapping piece_id → desired (target_x_mm, target_y_mm).
                Only IDs present in this dict need to be planned.
            orientations:
                Optional dict mapping piece_id → current orientation_deg.
                Planners may use this to decide facing direction at target.
            validator:
                Optional callable(piece_id, target_x_mm, target_y_mm) → bool.
                Return False to block an illegal move (chess rules engine hook).

        Returns:
            Ordered list of MoveCommand objects.  The sequence_num field
            determines dispatch order (lower = earlier).
        """
        ...

    # ------------------------------------------------------------------
    # Shared helpers available to all planners
    # ------------------------------------------------------------------

    @staticmethod
    def duration_for_distance(
        distance_mm: float,
        speed_mm_per_s: float = PLANNING.NOMINAL_SPEED_MM_S,
    ) -> int:
        """Estimate a move duration in ms based on distance and nominal speed.

        The wire carries a time budget, not a speed: the firmware derives
        velocity as ``distance_mm / duration_ms``.  A fixed absolute floor
        (the old ``max(ms, 500)``) therefore acts as a hard speed limit for
        short segments — a 5 mm segment at 500 ms crawls at 10 mm/s.  The
        floor is now applied only to sub-``MIN_SEGMENT_MM`` settle moves, and
        the result is clamped so a runaway duration can never stall a wave.

        Args:
            distance_mm:    Straight-line travel distance.
            speed_mm_per_s: Nominal robot speed (default PLANNING.NOMINAL_SPEED_MM_S).

        Returns:
            Duration in milliseconds, clamped to [1, MAX_MOVE_DURATION_MS].
        """
        if speed_mm_per_s <= 0:
            raise ValueError("speed_mm_per_s must be positive")

        ms = int(round((distance_mm / speed_mm_per_s) * 1000))

        if distance_mm < PLANNING.MIN_SEGMENT_MM:
            # Settle/nudge move: allow a small fixed budget so the robot has
            # time to accelerate and stop.  Never applied to real travel.
            ms = max(ms, int(PLANNING.MIN_MOVE_MS))

        return max(1, min(ms, int(PLANNING.MAX_MOVE_DURATION_MS)))

    @staticmethod
    def apply_segment_durations(
        commands: List[MoveCommand],
        start_positions: Dict[int, Tuple[float, float]],
    ) -> None:
        """Re-derive every command's duration from its own segment length.

        Callers that receive a fixed time budget from a UI default (home /
        graveyard / FEN plans used to be stamped with HOME_MOVE_DURATION_MS)
        must run this so each segment carries a duration proportional to its
        length.  Commands are walked in dispatch order, so a piece with several
        waves is measured from the end of its previous wave.

        Args:
            commands:          Ordered planner output for one dispatch.
            start_positions:   piece_id → (x_mm, y_mm) at plan time.
        """
        cursor: Dict[int, Tuple[float, float]] = dict(start_positions or {})
        for cmd in commands:
            start = cursor.get(cmd.piece_id)
            if start is None:
                # Unknown origin: assume the piece is already where it is going.
                start = (cmd.target_x_mm, cmd.target_y_mm)
            dist = math.hypot(cmd.target_x_mm - start[0], cmd.target_y_mm - start[1])
            cmd.duration_ms = BasePlanner.duration_for_distance(dist)
            cursor[cmd.piece_id] = (cmd.target_x_mm, cmd.target_y_mm)

    @staticmethod
    def mark_rotate_only_moves(
        commands: List[MoveCommand],
        start_positions: Dict[int, Tuple[float, float]],
    ) -> None:
        """Flag every command that turns a robot in place instead of driving it.

        Args:
            commands:          Ordered planner output for one dispatch.
            start_positions:   piece_id → (x_mm, y_mm) at plan time.
        """
        cursor: Dict[int, Tuple[float, float]] = dict(start_positions or {})
        eps = float(PLANNING.ROTATE_ONLY_EPS_MM)
        for cmd in sorted(commands, key=lambda c: (c.sequence_num, c.piece_id)):
            start = cursor.get(cmd.piece_id)
            if start is None:
                # Unknown origin: assume the piece is already where it is going,
                # which makes the command a rotation rather than a bogus drive.
                start = (cmd.target_x_mm, cmd.target_y_mm)
            cmd.rotateOnly = (
                math.hypot(cmd.target_x_mm - start[0], cmd.target_y_mm - start[1])
                <= eps
            )
            cursor[cmd.piece_id] = (cmd.target_x_mm, cmd.target_y_mm)

    @staticmethod
    def mark_final_moves(commands: List[MoveCommand]) -> None:
        """Set ``correctAfterMove`` on the last command each piece makes.

        The firmware's correction loop waits for a fresh sensed pose and then
        drives the robot back into tolerance of the target — a pose round-trip
        that is only worth paying once the piece has finished its route.  Marking
        mid-plan segments would serialise every wave behind a sensing cycle.

        Every command is cleared first, so re-running this on a longer list
        (e.g. a queue holding several plans) moves the mark to the true final
        command of each piece instead of leaving one per plan.

        Args:
            commands:  Ordered command list for one dispatch (or a whole queue).
        """
        for cmd in commands:
            cmd.correctAfterMove = False

        last_of: Dict[int, MoveCommand] = {}
        for cmd in sorted(commands, key=lambda c: (c.sequence_num, c.piece_id)):
            last_of[cmd.piece_id] = cmd

        for cmd in last_of.values():
            cmd.correctAfterMove = True


    @staticmethod
    def group_by_sequence(commands: List[MoveCommand]) -> List[List[MoveCommand]]:
        """Split a command list into waves, one wave per sequence_num.

        Commands sharing a sequence_num move simultaneously; lower numbers
        move first.  This is the single definition of "what is a wave" — the
        dispatcher and the tests must agree on it.
        """
        grouped: Dict[int, List[MoveCommand]] = {}
        for cmd in sorted(commands, key=lambda c: (c.sequence_num, c.piece_id)):
            grouped.setdefault(cmd.sequence_num, []).append(cmd)
        return [grouped[seq] for seq in sorted(grouped.keys())]

    @staticmethod
    def offset_sequence_numbers(commands: List[MoveCommand], offset: int) -> None:
        """Shift every sequence_num in ``commands`` by ``offset``, in place.

        Used when appending a plan to a queue that already holds one.  Each
        planner numbers its waves from 0, so a second plan's wave 0 would
        otherwise be merged into the first plan's wave 0 and dispatched
        simultaneously — even though it was planned assuming the first plan
        had already completed.  Offsetting keeps the plans sequential.
        """
        if offset == 0:
            return
        for cmd in commands:
            cmd.sequence_num += offset



# ---------------------------------------------------------------------------
# Factory helper — load a planner by display name from the registry
# ---------------------------------------------------------------------------


def load_planner(display_name: str) -> BasePlanner:
    """Instantiate a planner by its display name as defined in PLANNING.PLANNERS.

    Args:
        display_name: One of the keys in PLANNING.PLANNERS.

    Returns:
        An instance of the corresponding BasePlanner subclass.

    Raises:
        KeyError:      display_name not found in PLANNING.PLANNERS.
        ImportError:   Module not found.
        AttributeError: Class not found in module.
    """
    import importlib

    module_path, class_name = PLANNING.PLANNERS[display_name]
    module = importlib.import_module(module_path)
    cls = getattr(module, class_name)
    return cls()
