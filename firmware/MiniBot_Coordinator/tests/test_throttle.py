"""
tests/test_throttle.py  —  MiniBot Chess Swarm Coordinator

Unit tests for comms.throttle.SendThrottle.  Verifies the guarantees that
keep the Server's bounded command queue from overflowing:

  * the in-flight count never exceeds the configured cap,
  * frames are released in load (sequence) order,
  * a frame is never written before its wave start gate,
  * an ACK frees exactly one slot,
  * a lost ACK is recovered by the ACK-timeout valve so dispatch finishes.

Usage:
    python tests/test_throttle.py
"""

from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from comms.throttle import SendThrottle


class FakeClock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


def make_throttle(cap=3, ack_timeout_s=1.0, retry_s=0.05, clock=None):
    clock = clock or FakeClock()
    emitted = []
    scheduled = []
    logs = []
    done = {"called": 0}

    def emit(frame):
        emitted.append(frame)

    def schedule(delay):
        scheduled.append(delay)

    def log(msg):
        logs.append(msg)

    def on_done():
        done["called"] += 1

    th = SendThrottle(
        emit=emit,
        schedule=schedule,
        log=log,
        on_done=on_done,
        cap=cap,
        ack_timeout_s=ack_timeout_s,
        retry_s=retry_s,
        clock=clock,
    )
    return th, clock, emitted, scheduled, logs, done


def test_cap_never_exceeded_and_order_preserved():
    clock = FakeClock()
    th, _c, emitted, _sched, _logs, _done = make_throttle(cap=3, clock=clock)
    frames = [(b"f%d" % i, i, 0.0) for i in range(10)]
    th.load(frames)
    th.start()

    # Exactly cap frames released, in order.
    assert emitted == [(b"f0", 0), (b"f1", 1), (b"f2", 2)], emitted
    assert th.inflight == 3

    # An ACK frees exactly one slot and releases the next frame in order.
    clock.t = 0.1
    th.ack(0)
    assert emitted[-1] == (b"f3", 3)
    assert th.inflight == 3

    # Drive to completion via ACKs; in-flight must never exceed cap.
    peak = th.inflight
    while th.pending or th.inflight:
        # ACK the oldest still-outstanding piece.
        outstanding = sorted(
            pid for pid, d in th._outstanding.items() if d
        )
        if outstanding:
            th.ack(outstanding[0])
        peak = max(peak, th.inflight)
    assert peak <= 3, f"in-flight exceeded cap: peak={peak}"
    assert [pid for _data, pid in emitted] == list(range(10))
    assert th.inflight == 0


def test_wave_gate_delays_release():
    clock = FakeClock()
    th, _c, emitted, sched, _logs, _done = make_throttle(cap=3, clock=clock)
    # Wave 0 gate=0, wave 1 gate=5.0
    frames = [
        (b"a", 1, 0.0),
        (b"b", 2, 5.0),
    ]
    th.load(frames)
    th.start()
    # Only the gate-0 frame is released now.
    assert emitted == [(b"a", 1)], emitted
    assert th.pending == 1
    # A schedule was requested for the remaining gate delay.
    assert sched and sched[-1] >= 4.9

    # Once the clock passes the gate, the second frame is released.
    clock.t = 5.0
    th.tick()
    assert emitted == [(b"a", 1), (b"b", 2)], emitted


def test_ack_timeout_valve_makes_progress():
    clock = FakeClock()
    th, _c, emitted, _sched, logs, done = make_throttle(
        cap=2, ack_timeout_s=1.0, retry_s=0.05, clock=clock
    )
    frames = [(b"f%d" % i, i, 0.0) for i in range(4)]
    th.load(frames)
    th.start()
    assert len(emitted) == 2  # capped at cap

    # No ACKs arrive; advance past the ACK timeout and tick.  The valve frees
    # the expired slots so more frames are written.
    clock.t = 1.1
    th.tick()
    assert len(emitted) > 2
    assert any("ACK timeout" in m for m in logs)

    # Keep ticking past the timeout until everything is written and done fires.
    guard = 0
    while (th.pending or th.inflight) and guard < 20:
        clock.t += 1.1
        th.tick()
        guard += 1
    assert len(emitted) == 4
    assert th.inflight == 0
    assert done["called"] == 1


def test_done_fires_when_all_acked():
    clock = FakeClock()
    th, _c, emitted, _sched, _logs, done = make_throttle(cap=3, clock=clock)
    frames = [(b"f%d" % i, i, 0.0) for i in range(2)]
    th.load(frames)
    th.start()
    assert done["called"] == 0
    th.ack(0)
    th.ack(1)
    assert th.inflight == 0
    assert done["called"] == 1


def test_ack_for_unknown_piece_is_ignored():
    clock = FakeClock()
    th, _c, emitted, _sched, _logs, _done = make_throttle(cap=2, clock=clock)
    th.load([(b"a", 1, 0.0)])
    th.start()
    before = list(emitted)
    th.ack(0x99)  # no outstanding frame for this piece
    assert emitted == before


if __name__ == "__main__":
    tests = [
        test_cap_never_exceeded_and_order_preserved,
        test_wave_gate_delays_release,
        test_ack_timeout_valve_makes_progress,
        test_done_fires_when_all_acked,
        test_ack_for_unknown_piece_is_ignored,
    ]
    failures = 0
    for t in tests:
        try:
            t()
            print(f"PASS  {t.__name__}")
        except AssertionError as exc:
            failures += 1
            print(f"FAIL  {t.__name__}: {exc}")
    print(f"\n{len(tests) - failures}/{len(tests)} passed")
    raise SystemExit(0 if failures == 0 else 1)
