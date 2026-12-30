"""
planning/direct_planner.py  —  MiniBot Chess Swarm Coordinator

DirectPlanner: trivially sends every piece straight to its target in a single
wave, with no collision avoidance.  All pieces share sequence_num 0 so they
are dispatched together (matching README "All pieces move simultaneously");
giving each piece its own wave made a 32-piece plan look like "only the first
command was sent", because the remaining 31 waves were gated behind the first.

Intended for single-piece debugging only.  Do not use for multi-piece moves.
"""

from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional, Tuple

from planning.base_planner import BasePlanner, MoveCommand


class DirectPlanner(BasePlanner):
    """Send every piece directly to its goal — no collision avoidance."""

    @property
    def name(self) -> str:
        return "Direct (debug only)"

    def plan_moves(
        self,
        piece_positions: Dict[int, Tuple[float, float]],
        targets: Dict[int, Tuple[float, float]],
        orientations: Optional[Dict[int, float]] = None,
        validator: Optional[Callable[[int, float, float], bool]] = None,
        **kwargs,
    ) -> List[MoveCommand]:
        """Return one MoveCommand per piece, all in a single wave.

        Args:
            piece_positions: piece_id → (x_mm, y_mm)
            targets:         piece_id → (x_mm, y_mm)
            orientations:    Optional piece_id → heading in degrees. Carried
                             through as target_theta so the dispatcher does not
                             have to re-derive the heading later.
            validator:       Optional piece_id, x, y → bool (base-class contract;
                             a command that fails validation is dropped).
            **kwargs:        Accepted and ignored (e.g. skip_target_optimisation
                             from the assignment optimiser) so planner-specific
                             options cannot raise TypeError here.

        Returns:
            List of MoveCommand, one per piece, all with sequence_num 0.
        """
        # The assignment optimiser re-runs the winning planner with its target-
        # optimisation pass disabled; DirectPlanner never optimises, so the flag
        # is consumed rather than raising TypeError.
        kwargs.pop("skip_target_optimisation", None)

        orientations = orientations or {}
        commands: List[MoveCommand] = []

        for pid, (tx, ty) in targets.items():
            if pid not in piece_positions:
                continue
            sx, sy = piece_positions[pid]

            if validator is not None and not validator(pid, tx, ty):
                continue

            dist = math.hypot(tx - sx, ty - sy)
            commands.append(
                MoveCommand(
                    piece_id=pid,
                    target_x_mm=tx,
                    target_y_mm=ty,
                    target_theta=orientations.get(pid),
                    duration_ms=self.duration_for_distance(dist),
                    sequence_num=0,
                    planner_debug="direct",
                )
            )
        # Wire flags: a command that does not translate (e.g. the bystanders
        # every UI plan sends as "stay where you are") becomes an explicit
        # rotate-only frame, and only the last move of each piece asks the
        # firmware to re-sense and correct its pose afterwards.
        BasePlanner.mark_rotate_only_moves(commands, piece_positions)
        BasePlanner.mark_final_moves(commands)
        return commands
