"""
comms/throttle.py  —  MiniBot Chess Swarm Coordinator

Paces outgoing motion commands so the Server's bounded command queue is never
overflowed.

The Server (MiniBot_Server) accepts commands into a 10-slot FreeRTOS queue
and drains it one command at a time, blocking until the target robot
acknowledges each one.  If the Coordinator writes more than that queue can
hold before the Server has consumed earlier commands, the Server drops the
surplus with ">ERR,queue full" and moves silently disappear.

``SendThrottle`` is pure logic (no Qt).  The owner supplies four callbacks:

    emit(frame)        -> write one (bytes, piece_id) frame to the wire
    schedule(delay_s)  -> ask the owner to call tick() again after delay_s
    log(message)       -> surface warnings (ACK timeouts, etc.)
    on_done()          -> called once every loaded frame has been acknowledged

and forwards every Server ACK via ``ack(piece_id)``.

Guarantees:
  * At most ``cap`` frames are ever written-but-unacknowledged, so the Server
    queue (capacity 10) is never overflowed as long as cap < 10.
  * A frame is never written before its wave "start gate" (a monotonic time),
    which preserves the planner's sequence-number ordering and inter-wave
    timing.
  * Frames are released strictly in load order, so sequence order is kept.
  * If an ACK is lost, an ``ack_timeout_s`` valve frees the slot so dispatch
    always makes progress.
"""

from __future__ import annotations

import time
from collections import deque
from typing import Callable, Deque, Dict, Iterable, Tuple

# A frame ready to be written: (payload_bytes, piece_id).
Frame = Tuple[bytes, int]
# A frame tagged with the earliest monotonic time it may be written.
GatedFrame = Tuple[bytes, int, float]


class SendThrottle:
    """Bounded, ACK-paced dispatcher for outgoing frames.

    Thread-safety: intended to be driven from a single thread (the GUI thread).
    ``tick``/``ack``/``load`` must all be called from that thread.
    """

    def __init__(
        self,
        *,
        emit: Callable[[Frame], None],
        schedule: Callable[[float], None],
        log: Callable[[str], None],
        on_done: Callable[[], None],
        cap: int,
        ack_timeout_s: float,
        retry_s: float,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._emit = emit
        self._schedule = schedule
        self._log = log
        self._on_done = on_done
        self._cap = max(1, int(cap))
        self._ack_timeout_s = float(ack_timeout_s)
        self._retry_s = float(retry_s)
        self._clock = clock

        self._queue: Deque[GatedFrame] = deque()
        # piece_id -> deque of monotonic send times awaiting an ACK.
        self._outstanding: Dict[int, Deque[float]] = {}
        self._active = False

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def reset(self) -> None:
        """Drop all pending state (e.g. on mode change or disconnect)."""
        self._queue.clear()
        self._outstanding.clear()
        self._active = False

    def load(self, frames: Iterable[GatedFrame]) -> None:
        """Replace the pending frame queue with ``frames`` (already ordered).

        Each frame is ``(bytes, piece_id, gate_time)`` where ``gate_time`` is
        the earliest monotonic time the frame may be written.
        """
        self._queue = deque(frames)
        self._outstanding = {}
        self._active = bool(self._queue)

    def start(self) -> None:
        self.tick()

    # ------------------------------------------------------------------
    # Core pacing
    # ------------------------------------------------------------------

    def tick(self) -> None:
        """Release as many frames as the cap and the wave gates allow."""
        now = self._clock()
        inflight = sum(len(d) for d in self._outstanding.values())

        # Safety valve: free every in-flight slot whose command has waited
        # longer than the ACK timeout, assuming those ACKs were lost.  This
        # runs even when the queue is drained so a lost final ACK cannot wedge
        # the dispatcher (or leave polling paused) forever.
        if inflight > 0:
            expired = True
            while expired and inflight > 0:
                expired = False
                oldest_pid = None
                oldest_ts = None
                for pid, d in self._outstanding.items():
                    if d and (oldest_ts is None or d[0] < oldest_ts):
                        oldest_ts = d[0]
                        oldest_pid = pid
                if oldest_ts is not None and (now - oldest_ts) > self._ack_timeout_s:
                    self._outstanding[oldest_pid].popleft()
                    inflight -= 1
                    expired = True
                    if self._queue:
                        self._log(
                            f"ACK timeout 0x{oldest_pid:02X}: releasing send slot"
                        )

        # Write frames while we have capacity and the next frame's gate has
        # been reached.  FIFO order preserves sequence-number ordering.
        while (
            self._queue
            and inflight < self._cap
            and now >= self._queue[0][2]
        ):
            data, pid, _gate = self._queue.popleft()
            self._emit((data, pid))
            self._outstanding.setdefault(pid, deque()).append(now)
            inflight += 1

        # Decide when to run again.
        if self._queue:
            if inflight >= self._cap:
                # Blocked on ACK feedback freeing a slot.
                self._schedule(self._retry_s)
            else:
                # Blocked on the next frame's wave start gate.
                gate = self._queue[0][2]
                self._schedule(max(self._retry_s, gate - now))
        elif inflight > 0:
            # All frames written; waiting on final ACKs (with an expiry valve).
            self._schedule(self._ack_timeout_s)
        else:
            self._active = False
            self._on_done()

    def ack(self, piece_id: int) -> None:
        """A Server ACK frees the slot held by that piece's oldest command."""
        d = self._outstanding.get(piece_id)
        if d:
            d.popleft()
            self.tick()

    # ------------------------------------------------------------------
    # Introspection
    # ------------------------------------------------------------------

    @property
    def active(self) -> bool:
        return self._active

    @property
    def inflight(self) -> int:
        return sum(len(d) for d in self._outstanding.values())

    @property
    def pending(self) -> int:
        return len(self._queue)

