"""
comms/motion_frames.py  —  MiniBot Chess Swarm Coordinator

Turns planned `MoveCommand`s into the wire frames that implement them.

One move becomes at most two position frames (cmd_id=1):

    frame 1 (optional)  ROTATE IN PLACE — target is the point the robot is
                       already standing on, theta is the heading that points
                       at the real target.
    frame 2 (always)    DRIVE — target is the command's target, theta is
                       unchanged from frame 1.

The firmware (`Robot::setTargetPose`) computes the delta from its own
estimated pose and derives velocity as ``distance_mm / duration_ms``.  A
rotate frame is therefore only a rotation while its target equals the pose
the robot will actually be standing on when the frame arrives.  If the
origin handed to the builder is stale, the frame silently becomes a real
drive back to that stale point — at ``distance / rotate_duration`` mm/s,
which is fast.  This is why every caller must thread a pose cursor through
the plan instead of reading the live board: the board only holds the
correct origin for the first wave.

Callers that build several waves up front (the serial dispatcher does, so
the Server's bounded command queue is never overflowed) must advance the
cursor wave by wave, and must not advance it *within* a wave — pieces in
one wave all start from the same pre-wave snapshot.
"""

from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional, Tuple

from comms.protocol import build_position_command
from config import PLANNING, SIMULATOR
from planning.base_planner import MoveCommand

# (x_mm, y_mm, orientation_deg) — the pose a robot is expected to stand on.
Pose = Tuple[float, float, float]


def _fallback_pose(cmd: MoveCommand) -> Pose:
    """Origin to use when a piece's pose is unknown.

    Matches BasePlanner.apply_segment_durations: assume the piece is already
    where it is going.  A zero-length origin can never produce a bogus drive,
    which is the safe failure mode for a stale-pose bug.
    """
    return (cmd.target_x_mm, cmd.target_y_mm, 0.0)


def build_move_frames(
    cmd: MoveCommand,
    pose: Pose,
) -> Tuple[List[Tuple[bytes, int]], int, Pose]:
    """Build the wire frames for one move, given the pose it starts from.

    Args:
        cmd:  The move to encode.
        pose: The (x_mm, y_mm, orientation_deg) the robot is standing on when
              this move begins.  NOT read from the board — see the module
              docstring.

    Returns:
        (frames, est_duration_ms, end_pose)

        frames:           list of ``(bytes, piece_id)`` in send order.
        est_duration_ms:  rotate + drive time, used to pace the next wave.
        end_pose:         where the robot will be standing afterwards.  The
                          heading is the commanded ``rotate_theta`` because
                          the firmware finishes a rotate-then-straight (or
                          arc-then-rotate) at the theta it was given.
    """
    x_mm, y_mm, orientation_deg = pose

    dx = cmd.target_x_mm - x_mm
    dy = cmd.target_y_mm - y_mm
    dist = math.hypot(dx, dy)

    frames: List[Tuple[bytes, int]] = []
    rot_duration_ms = 0

    # ── Rotate-only command: turn in place, never leave the spot ───────────
    # Either the planner flagged the command (MoveCommand.rotateOnly, set by
    # BasePlanner.mark_rotate_only_moves for every command that does not
    # translate) or the segment is shorter than the rotation epsilon.  The
    # firmware's rotate_only flag ignores x/y and anchors the turn to the pose
    # the robot actually stands on, so this frame cannot become a drive back
    # to a stale origin no matter how out of date the cursor is.
    if bool(cmd.rotateOnly) or dist <= PLANNING.ROTATE_ONLY_EPS_MM:
        theta = (
            cmd.target_theta
            if cmd.target_theta is not None
            else orientation_deg
        )
        turn_deg = abs(
            (theta - orientation_deg + 180.0) % 360.0 - 180.0
        )
        if turn_deg > PLANNING.ROTATE_TOLERANCE_DEG:
            turn_ms = max(
                1,
                int(
                    math.radians(turn_deg)
                    / SIMULATOR.ROTATION_ANGULAR_VEL_RAD_S
                    * 1000
                ),
            )
            frames.append(
                (
                    build_position_command(
                        cmd.piece_id,
                        cmd.target_x_mm,
                        cmd.target_y_mm,
                        theta,
                        turn_ms,
                        rotate_only=True,
                        correct_position=cmd.correctAfterMove,
                    ),
                    cmd.piece_id,
                )
            )
            rot_duration_ms = turn_ms
        # Already facing theta: nothing is sent, and the cursor keeps the
        # robot on the point it is standing on with the new heading.
        end_pose: Pose = (x_mm, y_mm, theta)
        return frames, rot_duration_ms, end_pose

    # ── Driving command: optional rotate frame + the drive itself ─────────
    fwd = math.degrees(math.atan2(dy, dx)) % 360.0
    bwd = (fwd + 180.0) % 360.0
    diff_fwd = abs((fwd - orientation_deg + 180.0) % 360.0 - 180.0)
    diff_bwd = abs((bwd - orientation_deg + 180.0) % 360.0 - 180.0)
    # Either way round is legal; pick the heading that needs the smaller
    # turn and let the firmware reverse if it is ~180° away.
    rotate_theta = fwd if diff_fwd <= diff_bwd else bwd

    rot_angle_deg = abs(
        (rotate_theta - orientation_deg + 180.0) % 360.0 - 180.0
    )

    # Skip the rotate frame entirely when the heading is already close enough:
    # it targets the point the robot is standing on, so a zero-distance
    # frame commands 0 mm/s for the whole rotate duration before the real
    # move even starts.  It is sent with rotate_only so the firmware turns
    # in place even if the cursor has drifted.
    if rot_angle_deg > PLANNING.ROTATE_TOLERANCE_DEG:
        rot_duration_ms = max(
            1,
            int(
                math.radians(rot_angle_deg)
                / SIMULATOR.ROTATION_ANGULAR_VEL_RAD_S
                * 1000
            ),
        )
        frames.append(
            (
                build_position_command(
                    cmd.piece_id,
                    x_mm,
                    y_mm,
                    rotate_theta,
                    rot_duration_ms,
                    rotate_only=True,
                ),
                cmd.piece_id,
            )
        )
    # The drive itself never corrects: only the last command of a piece's
    # route carries correctAfterMove, so the robot pays the sense-and-correct
    # round-trip once instead of after every wave.
    frames.append(
        (
            build_position_command(
                cmd.piece_id,
                cmd.target_x_mm,
                cmd.target_y_mm,
                rotate_theta,
                cmd.duration_ms,
                correct_position=cmd.correctAfterMove,
            ),
            cmd.piece_id,
        )
    )
    end_pose: Pose = (cmd.target_x_mm, cmd.target_y_mm, rotate_theta)
    return frames, rot_duration_ms + max(1, int(cmd.duration_ms)), end_pose


def build_wave_frames(
    wave: List[MoveCommand],
    poses: Dict[int, Pose],
    on_error: Optional[Callable[[int, Exception], None]] = None,
) -> Tuple[List[Tuple[bytes, int]], int, Dict[int, Pose]]:
    """Build every frame for one wave and return the poses it ends on.

    ``poses`` is the pre-wave snapshot and is never mutated: pieces in the
    same wave move simultaneously, so each one must be encoded against the
    origin it held when the wave began.  The returned dict is what the caller
    merges into its cursor *after* the whole wave has been built.

    Args:
        wave:     the commands sharing one sequence_num.
        poses:    piece_id -> Pose as of the start of this wave.
        on_error: optional callable(piece_id, exception).  A command that
                  cannot be encoded is skipped so it does not strand every
                  remaining wave; the caller logs it.

    Returns:
        (frames, max_duration_ms, next_poses)
    """
    frames: List[Tuple[bytes, int]] = []
    max_duration_ms = 0
    next_poses: Dict[int, Pose] = {}

    for cmd in wave:
        try:
            cmd_frames, est_ms, end_pose = build_move_frames(
                cmd, poses.get(cmd.piece_id) or _fallback_pose(cmd)
            )
        except Exception as exc:
            if on_error is not None:
                # getattr: the failure may itself have been an attribute lookup
                # on the command, and the error path must not raise.
                on_error(getattr(cmd, "piece_id", 0), exc)
            continue
        frames.extend(cmd_frames)
        if est_ms > max_duration_ms:
            max_duration_ms = est_ms
        next_poses[cmd.piece_id] = end_pose

    return frames, max_duration_ms, next_poses
