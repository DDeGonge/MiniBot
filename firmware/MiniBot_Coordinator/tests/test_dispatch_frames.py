"""
tests/test_dispatch_frames.py  —  MiniBot Chess Swarm Coordinator

Regression tests for "a robot drives back to where it started between
queued moves".

Root cause: MainWindow._start_serial_dispatch encoded every wave in one
pass, before any robot had physically moved, and read each segment's origin
from the live board.  The board only holds the correct origin for wave 0,
so every later wave's rotate frame targeted the point the piece started the
plan on.  The wire carries a time budget rather than a speed and the firmware
derives velocity as distance / duration, so that frame was not a rotation at
all — it was a real drive home.

Guarantees pinned here:

  * a rotate frame never moves the robot: its target is the pose the robot
    is standing on, and it carries the wire's rotate_only flag so the
    firmware anchors the turn to the robot's real pose even when the cursor
    has drifted;
  * a command that does not translate is sent as a rotate-only frame
    (MoveCommand.rotateOnly, stamped by BasePlanner.mark_rotate_only_moves);
  * only the last command each piece makes carries correctAfterMove
    (BasePlanner.mark_final_moves), so the firmware's sense-and-correct
    loop runs once per route instead of once per wave;
  * the pose cursor advances between waves, so each wave starts from the
    previous wave's target and never back to the plan-time start;
  * encoding a wave never mutates the caller's pre-wave snapshot;
  * appending a plan to a non-empty queue cannot merge two plans' waves.

Usage:
    python tests/test_dispatch_frames.py
"""

from __future__ import annotations

import math
import os
import sys
from typing import Tuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import COMM, PIECES, PLANNING
from comms.motion_frames import build_move_frames, build_wave_frames
from planning.base_planner import BasePlanner, MoveCommand, load_planner


def decode_frame(data: bytes):
    """Decode a position frame back into
    (pid, x, y, theta_deg, duration_ms, rotate_only, correct_position)."""
    line = data.decode(COMM.ENCODING).strip()
    assert line.startswith(">1,"), f"not a position frame: {line!r}"
    parts = line[len(">1,"):].split(",")
    assert len(parts) == 7, f"bad frame arity: {line!r}"
    return (
        int(parts[0], 16),
        float(parts[1]),
        float(parts[2]),
        math.degrees(float(parts[3])),
        int(parts[4]),
        parts[5] == "1",
        parts[6] == "1",
    )


def frame_flags(data: bytes) -> Tuple[bool, bool]:
    """The rotate_only / correct_position flags carried by one frame."""
    return decode_frame(data)[5], decode_frame(data)[6]


def non_drive_displacement(frames, origin_x: float, origin_y: float) -> float:
    """Worst displacement of the frames that precede the final drive.

    Those are rotate frames.  A rotate frame must be zero-length; anything
    else is the robot driving somewhere the command never asked for.
    """
    worst = 0.0
    for data, _pid in frames[:-1]:
        _pid, x, y, _theta, _dur, _rot, _cor = decode_frame(data)
        worst = max(worst, math.hypot(x - origin_x, y - origin_y))
    # Frames carry two decimals; anything under half a hundredth of a
    # millimetre is rounding, not a drive.
    return worst if worst > 0.01 else 0.0


# ---------------------------------------------------------------------------
# Single-move frame encoding
# ---------------------------------------------------------------------------


def test_rotate_frame_never_moves_the_robot():
    # Facing +Y, target straight out along +X: a 90° turn is required, so a
    # rotate frame must be emitted.
    pose = (100.0, 100.0, 90.0)
    cmd = MoveCommand(
        piece_id=0x01, target_x_mm=200.0, target_y_mm=100.0, duration_ms=1000
    )
    frames, est_ms, end_pose = build_move_frames(cmd, pose)

    assert len(frames) == 2, "expected a rotate frame plus a drive frame"

    pid, x, y, theta, dur, rot_only, correct = decode_frame(frames[0][0])
    assert pid == 0x01
    assert math.hypot(x - 100.0, y - 100.0) < 1e-6, (
        f"rotate frame drives the robot to ({x}, {y}) instead of turning "
        f"in place at (100, 100)"
    )
    assert dur >= 1
    assert rot_only, "a rotate frame must carry the wire's rotate_only flag"
    assert not correct, "a mid-route rotate frame must not correct its pose"

    pid, x, y, theta, dur, rot_only, correct = decode_frame(frames[1][0])
    assert math.hypot(x - 200.0, y - 100.0) < 1e-6
    assert dur == 1000
    assert not rot_only, "the drive frame must not be flagged rotate-only"
    assert not correct, "correctAfterMove was never set on this command"

    # The cursor must carry the robot forward, including its new heading.
    assert end_pose[0] == 200.0 and end_pose[1] == 100.0
    assert abs(end_pose[2] - theta) < 1e-6


def test_no_rotate_frame_when_already_facing_target():
    frames, est_ms, end_pose = build_move_frames(
        MoveCommand(
            piece_id=0x01, target_x_mm=200.0, target_y_mm=100.0, duration_ms=1000
        ),
        (100.0, 100.0, 0.0),
    )
    assert len(frames) == 1, "a ~0° turn must not emit a zero-distance frame"
    assert est_ms == 1000


# ---------------------------------------------------------------------------
# The pose cursor across waves — the actual bug
# ---------------------------------------------------------------------------


def test_cursor_advances_across_waves():
    # One robot, three waves: (0,0) -> (100,0) -> (100,100) -> (200,100).
    plan_start = (0.0, 0.0)
    poses = {0x01: (0.0, 0.0, 90.0)}
    waves = [
        [MoveCommand(piece_id=0x01, target_x_mm=100.0, target_y_mm=0.0,
                     duration_ms=1000, sequence_num=0)],
        [MoveCommand(piece_id=0x01, target_x_mm=100.0, target_y_mm=100.0,
                     duration_ms=1000, sequence_num=1)],
        [MoveCommand(piece_id=0x01, target_x_mm=200.0, target_y_mm=100.0,
                     duration_ms=1000, sequence_num=2)],
    ]

    for wave in waves:
        frames, est_ms, next_poses = build_wave_frames(wave, poses)

        origin_x, origin_y = poses[0x01][0], poses[0x01][1]
        worst = non_drive_displacement(frames, origin_x, origin_y)
        assert worst < 1e-6, (
            f"wave {wave[0].sequence_num}: rotate frame displaces the robot "
            f"by {worst:.1f} mm"
        )

        # The cursor must have moved to this wave's target, so the next wave
        # can never aim back at the plan-time start.
        assert (next_poses[0x01][0], next_poses[0x01][1]) == (
            wave[0].target_x_mm,
            wave[0].target_y_mm,
        )
        assert est_ms >= 1000
        poses.update(next_poses)

    assert (poses[0x01][0], poses[0x01][1]) == (200.0, 100.0)
    assert plan_start != (poses[0x01][0], poses[0x01][1])


def test_wave_does_not_mutate_the_caller_snapshot():
    # Pieces in one wave move simultaneously; the snapshot handed in must
    # survive untouched so every piece is encoded against the same pre-wave
    # pose.  The caller commits the returned poses afterwards, wave by wave.
    poses = {
        0x01: (0.0, 0.0, 90.0),
        0x02: (0.0, 200.0, 90.0),
    }
    before = dict(poses)
    wave = [
        MoveCommand(piece_id=0x01, target_x_mm=100.0, target_y_mm=0.0,
                    duration_ms=1000, sequence_num=0),
        MoveCommand(piece_id=0x02, target_x_mm=100.0, target_y_mm=200.0,
                    duration_ms=1000, sequence_num=0),
    ]
    frames, est_ms, next_poses = build_wave_frames(wave, poses)
    assert poses == before, "build_wave_frames mutated the pre-wave snapshot"
    assert len(next_poses) == 2
    assert est_ms >= 1000


def test_unknown_piece_falls_back_to_a_zero_length_origin():
    # A piece missing from the cursor must not be sent on a bogus drive.  The
    # fallback origin is the command's own target, so the segment is zero-length
    # and the encoder treats it as a rotation: with no heading to turn to,
    # nothing is sent at all.
    frames, est_ms, next_poses = build_wave_frames(
        [MoveCommand(piece_id=0x07, target_x_mm=150.0, target_y_mm=150.0,
                    duration_ms=1000, sequence_num=0)],
        {},
    )
    assert frames == [], f"unknown piece was sent {len(frames)} frame(s)"
    assert est_ms == 0
    assert next_poses[0x07][:2] == (150.0, 150.0)


def test_bad_command_is_skipped_without_stranding_the_wave():
    reported = []
    good = MoveCommand(piece_id=0x01, target_x_mm=100.0, target_y_mm=0.0,
                       duration_ms=1000, sequence_num=0)
    # A duration the protocol layer cannot coerce: the frame cannot be built.
    broken = MoveCommand(piece_id=0x02, target_x_mm=100.0, target_y_mm=0.0,
                         duration_ms="not-a-number", sequence_num=0)
    frames, est_ms, next_poses = build_wave_frames(
        [broken, good],
        {0x01: (0.0, 0.0, 90.0), 0x02: (0.0, 200.0, 90.0)},
        on_error=lambda pid, exc: reported.append(pid),
    )
    assert reported == [0x02], "the failing command must be reported"
    assert 0x01 in next_poses, "the good command must still be encoded"
    assert 0x02 not in next_poses, "the failing command must not move the cursor"


# ---------------------------------------------------------------------------
# Planner-driven end-to-end check
# ---------------------------------------------------------------------------


def _four_pawns_home_plan():
    """Four pawns scattered mid-board, all sent to their home squares.

    The targets are not a permutation of the positions, so the target
    optimiser cannot collapse the plan into a no-op, and the ~200 mm runs
    exceed CONFLICT_MAX_SEGMENT_MM, so the planner must split them into
    several waves.
    """
    positions = {
        0x01: (100.0, 200.0),
        0x02: (150.0, 200.0),
        0x03: (100.0, 260.0),
        0x04: (150.0, 260.0),
    }
    targets = {
        pid: (float(PIECES.HOME_POSITIONS[pid][0]),
              float(PIECES.HOME_POSITIONS[pid][1]))
        for pid in positions
    }
    planner = load_planner(PLANNING.DEFAULT_PLANNER)
    commands = planner.plan_moves(positions, targets)
    BasePlanner.apply_segment_durations(commands, positions)
    return positions, commands


def test_home_plan_actually_needs_several_waves():
    # Guards the fixture: if the planner collapsed this into one wave the
    # regression below would be vacuous.
    positions, commands = _four_pawns_home_plan()
    waves = BasePlanner.group_by_sequence(commands)
    assert len(waves) >= 2, f"expected multiple waves, got {len(waves)}"
    multi = [
        pid for pid in positions
        if sum(1 for c in commands if c.piece_id == pid) > 1
    ]
    assert multi, "no piece makes more than one move"


def _rotate_frame_offenders(advance_cursor: bool):
    """Encode a real plan and report every rotate frame that moves the robot.

    ``true_pose`` tracks where the robots actually end up, derived straight
    from the commanded targets, and is deliberately independent of the encoder.
    ``advance_cursor`` selects whether the encoder's pose cursor is advanced
    between waves (True, correct) or left at the plan-time board state (False,
    the original bug).
    """
    positions, commands = _four_pawns_home_plan()
    waves = BasePlanner.group_by_sequence(commands)

    true_pose = {pid: (x, y, 90.0) for pid, (x, y) in positions.items()}
    poses = dict(true_pose)
    offenders = []

    for wave in waves:
        for cmd in wave:
            frames, _est_ms, end_pose = build_move_frames(cmd, poses[cmd.piece_id])
            true_x, true_y = true_pose[cmd.piece_id][:2]
            # Every frame but the last is a rotate frame and must be zero-length
            # from where the robot actually stands.
            for data, _pid in frames[:-1]:
                _fpid, x, y, _th, _dur, _rot, _cor = decode_frame(data)
                # Frames carry two decimals, so allow half a hundredth of a
                # millimetre of rounding.
                if math.hypot(x - true_x, y - true_y) > 0.01:
                    offenders.append(
                        (
                            f"seq{cmd.sequence_num} 0x{cmd.piece_id:02X} rotate "
                            f"frame drives to ({x:.1f},{y:.1f}); robot is at "
                            f"({true_x:.1f},{true_y:.1f})",
                            math.hypot(x - true_x, y - true_y),
                        )
                    )
            if advance_cursor:
                poses[cmd.piece_id] = end_pose
        # The robots really do finish on their commanded targets.
        for cmd in wave:
            true_pose[cmd.piece_id] = (
                cmd.target_x_mm,
                cmd.target_y_mm,
                true_pose[cmd.piece_id][2],
            )

    return offenders


def test_planned_frames_never_send_a_robot_back_to_start():
    offenders = _rotate_frame_offenders(advance_cursor=True)
    assert not offenders, "; ".join(msg for msg, _mm in offenders)


def test_offender_detector_catches_a_stale_origin():
    # Negative control: a cursor frozen at the plan-time pose is exactly the
    # original bug, so the check above must report it.  Without this the
    # regression test would pass for the wrong reason.
    offenders = _rotate_frame_offenders(advance_cursor=False)
    assert offenders, "the fixture must be capable of exposing the bug"
    worst = max(mm for _msg, mm in offenders)
    # A real stale-origin bug sends the robot most of the way back to where
    # it started; anything near rounding scale would prove nothing.
    assert worst > 10.0, f"worst stale displacement only {worst:.2f} mm"


# ---------------------------------------------------------------------------
# The wire flags: rotate_only and correct_position
# ---------------------------------------------------------------------------


def test_planner_marks_non_translating_moves_rotate_only():
    # Every UI plan commands its bystanders to stay where they are.  Those
    # commands must go out as explicit rotate-only frames so the firmware
    # turns in place on the spot the robot actually stands on instead of
    # driving it back to the commanded point.
    positions = {0x01: (100.0, 100.0), 0x02: (200.0, 100.0)}
    targets = {0x01: (100.0, 100.0), 0x02: (300.0, 100.0)}
    commands = load_planner("Direct (debug only)").plan_moves(positions, targets)
    by_pid = {c.piece_id: c for c in commands}

    assert by_pid[0x01].rotateOnly, "a stay-put command is not flagged"
    assert not by_pid[0x02].rotateOnly, "a real drive is flagged rotate-only"
    # One command per piece, so each one is also its final move.
    assert all(c.correctAfterMove for c in commands)


def test_zero_length_command_is_encoded_as_one_rotate_frame():
    cmd = MoveCommand(
        piece_id=0x02,
        target_x_mm=100.0,
        target_y_mm=100.0,
        target_theta=90.0,
        duration_ms=1000,
        sequence_num=0,
    )
    BasePlanner.mark_rotate_only_moves([cmd], {0x02: (100.0, 100.0)})
    assert cmd.rotateOnly

    frames, est_ms, end_pose = build_move_frames(cmd, (100.0, 100.0, 0.0))
    assert len(frames) == 1, "expected a single rotate frame"
    _pid, _x, _y, theta, _dur, rot_only, _cor = decode_frame(frames[0][0])
    assert rot_only, "rotate-only command lost its flag"
    # The wire carries theta in radians with four decimals, so allow the
    # rounding that implies (~0.006°).
    assert abs(theta - 90.0) < 1e-3, f"decoded heading is {theta}"
    # The cursor keeps the robot on its spot with the new heading.
    assert end_pose == (100.0, 100.0, 90.0)


def test_rotate_only_frame_survives_a_stale_cursor():
    # The cursor is a full board away from where the robot actually stands.
    # A rotate-only command must still be a turn in place: the firmware
    # ignores x/y when rotate_only is set, so no drive back is possible.
    cmd = MoveCommand(
        piece_id=0x01,
        target_x_mm=0.0,
        target_y_mm=0.0,
        target_theta=90.0,
        duration_ms=1000,
        rotateOnly=True,
    )
    frames, _est_ms, end_pose = build_move_frames(cmd, (300.0, 300.0, 0.0))
    assert len(frames) == 1
    _pid, _x, _y, theta, _dur, rot_only, _cor = decode_frame(frames[0][0])
    assert rot_only, "rotate-only command lost its flag"
    assert abs(theta - 90.0) < 1e-3, f"decoded heading is {theta}"
    assert end_pose[:2] == (300.0, 300.0), "cursor must not teleport the robot"


def test_only_the_final_move_of_each_piece_corrects():
    # The firmware's correction loop waits for a fresh sensed pose and then
    # drives back into tolerance.  Paying that cost after every wave would
    # serialise the plan behind a sensing cycle, so exactly one command per
    # piece — the last one it makes — may carry the flag.
    positions, commands = _four_pawns_home_plan()
    for pid in positions:
        mine = [c for c in commands if c.piece_id == pid]
        assert mine, f"0x{pid:02X} makes no moves"
        flagged = [c for c in mine if c.correctAfterMove]
        assert len(flagged) == 1, (
            f"0x{pid:02X}: {len(flagged)} of {len(mine)} moves correct"
        )
        assert flagged[0].sequence_num == max(c.sequence_num for c in mine), (
            f"0x{pid:02X}: correction is not on the final move"
        )


def test_remarking_a_queue_moves_the_correction_to_the_true_last_move():
    # Plans are appended to a queue that already holds one.  Re-marking the
    # whole queue must leave exactly one corrected command per piece, at the
    # end of that piece's whole route rather than at the end of each plan.
    plan_a = [
        MoveCommand(piece_id=0x01, target_x_mm=100.0, target_y_mm=0.0,
                    sequence_num=0),
        MoveCommand(piece_id=0x01, target_x_mm=200.0, target_y_mm=0.0,
                    sequence_num=1),
    ]
    plan_b = [
        MoveCommand(piece_id=0x01, target_x_mm=300.0, target_y_mm=0.0,
                    sequence_num=2),
    ]
    BasePlanner.mark_final_moves(plan_a)
    queue = plan_a + plan_b
    BasePlanner.mark_final_moves(queue)

    flagged = [c for c in queue if c.correctAfterMove]
    assert len(flagged) == 1, f"{len(flagged)} commands ask for correction"
    assert flagged[0] is plan_b[0]


def test_encoded_frames_honour_the_command_flags():
    # Whatever the planner decided, the last frame of a command must carry
    # exactly that command's correctAfterMove flag, and no other frame of
    # that command may carry it.
    positions, commands = _four_pawns_home_plan()
    poses = {pid: (x, y, 90.0) for pid, (x, y) in positions.items()}
    for wave in BasePlanner.group_by_sequence(commands):
        for cmd in wave:
            cmd_frames, _est_ms, _end = build_move_frames(
                cmd, poses[cmd.piece_id]
            )
            if not cmd_frames:
                continue
            for idx, (data, _pid) in enumerate(cmd_frames):
                _rot, cor = frame_flags(data)
                is_last = idx == len(cmd_frames) - 1
                assert cor == (is_last and cmd.correctAfterMove), (
                    f"seq{cmd.sequence_num} 0x{cmd.piece_id:02X} frame "
                    f"{idx}/{len(cmd_frames) - 1}: correct_position={cor}, "
                    f"expected {is_last and cmd.correctAfterMove}"
                )
        frames, _est_ms, next_poses = build_wave_frames(wave, poses)
        poses.update(next_poses)


# ---------------------------------------------------------------------------
# Queue renumbering
# ---------------------------------------------------------------------------


def test_queued_plans_do_not_merge_waves():
    plan_a = [
        MoveCommand(piece_id=0x01, target_x_mm=100.0, target_y_mm=0.0,
                    sequence_num=0),
        MoveCommand(piece_id=0x01, target_x_mm=200.0, target_y_mm=0.0,
                    sequence_num=1),
        MoveCommand(piece_id=0x02, target_x_mm=0.0, target_y_mm=100.0,
                    sequence_num=0),
    ]
    plan_b = [
        MoveCommand(piece_id=0x03, target_x_mm=0.0, target_y_mm=0.0,
                    sequence_num=0),
        MoveCommand(piece_id=0x03, target_x_mm=0.0, target_y_mm=200.0,
                    sequence_num=1),
    ]

    queue = list(plan_a)
    offset = max(c.sequence_num for c in queue) + 1
    BasePlanner.offset_sequence_numbers(plan_b, offset)
    queue.extend(plan_b)

    waves = BasePlanner.group_by_sequence(queue)
    assert len(waves) == 4, f"expected 4 waves, got {len(waves)}"
    # Plan B's first wave must not be dispatched alongside plan A's first wave.
    assert {c.piece_id for c in waves[0]} == {0x01, 0x02}
    assert {c.piece_id for c in waves[2]} == {0x03}


def test_offset_of_zero_is_a_noop():
    cmds = [MoveCommand(piece_id=0x01, target_x_mm=0.0, target_y_mm=0.0,
                        sequence_num=3)]
    BasePlanner.offset_sequence_numbers(cmds, 0)
    assert cmds[0].sequence_num == 3


if __name__ == "__main__":
    tests = [
        test_rotate_frame_never_moves_the_robot,
        test_no_rotate_frame_when_already_facing_target,
        test_cursor_advances_across_waves,
        test_wave_does_not_mutate_the_caller_snapshot,
        test_unknown_piece_falls_back_to_a_zero_length_origin,
        test_bad_command_is_skipped_without_stranding_the_wave,
        test_home_plan_actually_needs_several_waves,
        test_planned_frames_never_send_a_robot_back_to_start,
        test_offender_detector_catches_a_stale_origin,
        test_planner_marks_non_translating_moves_rotate_only,
        test_zero_length_command_is_encoded_as_one_rotate_frame,
        test_rotate_only_frame_survives_a_stale_cursor,
        test_only_the_final_move_of_each_piece_corrects,
        test_remarking_a_queue_moves_the_correction_to_the_true_last_move,
        test_encoded_frames_honour_the_command_flags,
        test_queued_plans_do_not_merge_waves,
        test_offset_of_zero_is_a_noop,
    ]
    failures = 0
    for t in tests:
        try:
            t()
            print(f"PASS  {t.__name__}")
        except AssertionError as exc:
            failures += 1
            print(f"FAIL  {t.__name__}: {exc}")
        except Exception as exc:
            failures += 1
            print(f"ERROR {t.__name__}: {type(exc).__name__}: {exc}")
    print(f"\n{len(tests) - failures}/{len(tests)} passed")
    raise SystemExit(0 if failures == 0 else 1)
