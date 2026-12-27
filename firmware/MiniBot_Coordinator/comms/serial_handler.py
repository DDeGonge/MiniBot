"""
comms/serial_handler.py  —  MiniBot Chess Swarm Coordinator

Serial I/O runs on a QThread worker so the GUI thread is never blocked.

Usage:
    handler = SerialHandler()
    handler.position_received.connect(my_slot)
    handler.connect_port('/dev/ttyUSB0', 115200)
    handler.send(build_position_request(piece_id))
    handler.disconnect_port()
"""

from __future__ import annotations

import math
import queue
import time
from typing import Optional

import serial
import serial.tools.list_ports

from PyQt6.QtCore import QObject, QThread, pyqtSignal, pyqtSlot

from comms.protocol import parse_line, ParsedMessage, build_ping, _parse_id
from config import COMM

# ---------------------------------------------------------------------------
# Worker — lives on a background QThread
# ---------------------------------------------------------------------------


class _SerialWorker(QObject):
    """Reads lines from serial port and emits structured signals.

    This object must be moved to a QThread via moveToThread() before
    starting.  All I/O blocking happens inside run(); send() enqueues
    outgoing bytes that are flushed each loop iteration.
    """

    # Outgoing: parsed responses
    position_received = pyqtSignal(
        int, float, float, float, float
    )  # id, x, y, theta_deg, battery_v
    ack_received = pyqtSignal(int)  # id
    error_received = pyqtSignal(int, str)  # id, reason
    mag_field_received = pyqtSignal(int, float, float, float)  # id, bx, by, bz
    pong_received = pyqtSignal()
    raw_line_received = pyqtSignal(str)  # raw text for debug log
    wire_write = pyqtSignal(float, bytes)  # monotonic timestamp, frame bytes
    connection_changed = pyqtSignal(bool)  # True=connected
    worker_error = pyqtSignal(str)  # unrecoverable error msg

    finished = pyqtSignal()

    def __init__(self) -> None:
        super().__init__()
        self._port_name: Optional[str] = None
        self._baud_rate: int = COMM.DEFAULT_BAUD_RATE
        self._running: bool = False
        self._send_queue: queue.Queue[bytes] = queue.Queue()
        self._serial: Optional[serial.Serial] = None
        self._rx_buf: bytes = b""  # incomplete-line carry buffer
        self._rx_warn_at: int = COMM.RX_FLUSH_THRESHOLD_BYTES

    # ------------------------------------------------------------------
    # Public API (called from GUI thread — thread-safe via queue / flags)
    # ------------------------------------------------------------------

    def configure(self, port_name: str, baud_rate: int) -> None:
        self._port_name = port_name
        self._baud_rate = baud_rate

    def enqueue(self, data: bytes) -> None:
        """Enqueue bytes to be written on the next loop iteration."""
        self._send_queue.put(data)

    # ------------------------------------------------------------------
    # Main loop (runs on background QThread)
    # ------------------------------------------------------------------

    @pyqtSlot()
    def run(self) -> None:
        self._running = True
        try:
            self._serial = serial.Serial(
                self._port_name,
                self._baud_rate,
                timeout=COMM.READ_TIMEOUT_S,
            )
        except serial.SerialException as exc:
            self.worker_error.emit(f"Cannot open {self._port_name}: {exc}")
            self.finished.emit()
            return

        try:
            try:
                self._wait_for_server()
            except serial.SerialException as exc:
                self.worker_error.emit(f"Connect error: {exc}")
                self._running = False
            if self._running:
                self.connection_changed.emit(True)

            while self._running:
                backlog = self._send_queue.qsize()
                if backlog > COMM.SEND_QUEUE_MAX_DEPTH:
                    self.worker_error.emit(
                        f"Send queue backlog: {backlog} frames pending "
                        f"(threshold {COMM.SEND_QUEUE_MAX_DEPTH}); "
                        f"all frames will still be written"
                    )

                # drain send queue
                while not self._send_queue.empty():
                    try:
                        data = self._send_queue.get_nowait()
                        self._serial.write(data)
                        self.wire_write.emit(time.monotonic(), data)
                        if COMM.SEND_FRAME_SPACING_MS > 0:
                            time.sleep(COMM.SEND_FRAME_SPACING_MS / 1000.0)
                    except queue.Empty:
                        break
                    except serial.SerialException as exc:
                        self.worker_error.emit(f"Write error: {exc}")
                        self._running = False
                        break

                if not self._running:
                    break

                # bulk-read then process all complete lines
                try:
                    waiting = self._serial.in_waiting
                    if waiting:
                        self._rx_buf += self._serial.read(waiting)
                    else:
                        # Nothing ready
                        byte = self._serial.read(1)
                        if byte:
                            self._rx_buf += byte

                    # Process every complete newline-terminated line.
                    while b"\n" in self._rx_buf:
                        line, self._rx_buf = self._rx_buf.split(b"\n", 1)
                        if line:
                            self._dispatch(line)

                    size = len(self._rx_buf)
                    if size <= COMM.RX_FLUSH_THRESHOLD_BYTES:
                        self._rx_warn_at = COMM.RX_FLUSH_THRESHOLD_BYTES
                    elif size > self._rx_warn_at:
                        # Report again only after the buffer doubles
                        self._rx_warn_at = size * 2
                        report = (
                            f"RX carry buffer {size} bytes with no newline "
                            f"(kept, not flushed) at {self._baud_rate} baud\n"
                            f"first: {self._rx_buf[:120]!r}\n"
                            f"last:  {self._rx_buf[-120:]!r}"
                        )
                        print(report, flush=True)
                        self.worker_error.emit(report)

                except serial.SerialException as exc:
                    self.worker_error.emit(f"Read error: {exc}")
                    self._running = False
                    break

                except Exception as exc:
                    self.worker_error.emit(f"Worker fault: {exc}")
                    self._running = False
                    break

        finally:
            if self._serial and self._serial.is_open:
                self._serial.close()
            self.connection_changed.emit(False)
            self.finished.emit()

    def stop(self) -> None:
        """Signal the run loop to exit cleanly."""
        self._running = False

    def _wait_for_server(self, timeout_s: float = 5.0) -> None:
        """Ping until the server replies, then discard everything received.

        Drops the ESP32 boot ROM output, which is sent at 115200 baud and
        arrives as \\x00 / \\x80 garbage at higher rates.
        """
        pong = f"{COMM.MSG_PREFIX}{COMM.RESP_PONG}".encode("ascii")
        deadline = time.monotonic() + timeout_s
        next_ping = 0.0
        seen = b""
        while self._running and time.monotonic() < deadline:
            if time.monotonic() >= next_ping:
                self._serial.write(build_ping())
                next_ping = time.monotonic() + 0.2
            waiting = self._serial.in_waiting
            chunk = self._serial.read(waiting or 1)
            seen = seen[-16:] + chunk if chunk else seen
            if pong in seen:
                time.sleep(0.05)  # let replies to earlier pings arrive
                break
        else:
            if self._running:
                self.worker_error.emit(
                    f"No ping reply within {timeout_s:.0f} s; connecting anyway"
                )
        self._serial.reset_input_buffer()
        self._rx_buf = b""

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    # ACK prefix bytes for fast-path detection: b'>3,'
    _ACK_PREFIX = f"{COMM.MSG_PREFIX}{COMM.RESP_ACK}{COMM.DELIMITER}".encode("ascii")

    def _dispatch(self, raw: bytes) -> None:
        """Parse a raw line and emit the appropriate signal.

        Fast path: ACK (msg_id=3) messages are parsed inline without
        constructing a ParsedMessage, avoiding dataclass overhead on the
        hot path.  raw_line_received is NOT emitted for position ACKs so
        the debug QTextEdit doesn't receive 10+ updates/second.
        """
        # ---- fast path: position ACK ----
        if raw.startswith(self._ACK_PREFIX):
            try:
                parts = raw.split(b",")
                if len(parts) == 7:
                    piece_id = _parse_id(parts[1])
                    x_mm = float(parts[2])
                    y_mm = float(parts[3])
                    theta_deg = math.degrees(float(parts[4]))
                    battery_v = float(parts[6].strip())
                    if battery_v >= 0:
                        self.position_received.emit(
                            piece_id, x_mm, y_mm, theta_deg, battery_v
                        )
                    self.ack_received.emit(piece_id)
                    return
            except (ValueError, IndexError):
                pass  # fall through to slow path

        # ---- slow path: everything else ----
        msg: ParsedMessage = parse_line(raw)
        self.raw_line_received.emit(msg.raw)

        if msg.msg_type == COMM.RESP_NACK and msg.piece_id is not None:
            self.error_received.emit(msg.piece_id, msg.reason or "")
        elif msg.msg_type == COMM.RESP_MAG_FIELD and msg.piece_id is not None:
            self.mag_field_received.emit(
                msg.piece_id,
                msg.mag_x or 0.0,
                msg.mag_y or 0.0,
                msg.mag_z or 0.0,
            )
        elif msg.msg_type == COMM.RESP_PONG:
            self.pong_received.emit()
        # UNKNOWN and PARSE_ERROR lines are still surfaced via raw_line_received above


# ---------------------------------------------------------------------------
# SerialHandler — public facade (lives on GUI thread)
# ---------------------------------------------------------------------------


class SerialHandler(QObject):
    """Manages the serial worker thread.

    Connect to the public signals and call connect_port() / disconnect_port()
    from the GUI thread.  Use send() to enqueue outgoing bytes.
    """

    # Mirror worker signals (re-emitted so callers connect here, not to worker)
    position_received = pyqtSignal(int, float, float, float, float)
    ack_received = pyqtSignal(int)
    error_received = pyqtSignal(int, str)
    mag_field_received = pyqtSignal(int, float, float, float)
    pong_received = pyqtSignal()
    raw_line_received = pyqtSignal(str)
    wire_write = pyqtSignal(float, bytes)  # monotonic timestamp, frame bytes
    connection_changed = pyqtSignal(bool)  # True=connected
    serial_error = pyqtSignal(str)

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._thread: Optional[QThread] = None
        self._worker: Optional[_SerialWorker] = None
        self._connected: bool = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    # ------------------------------------------------------------------
    # Connection management
    # ------------------------------------------------------------------

    def connect_port(
        self, port_name: str, baud_rate: int = COMM.DEFAULT_BAUD_RATE
    ) -> None:
        """Open a serial connection on a background thread."""
        if self._thread and self._thread.isRunning():
            return  # already running; caller should disconnect first

        self._worker = _SerialWorker()
        self._worker.configure(port_name, baud_rate)

        self._thread = QThread(self)
        self._worker.moveToThread(self._thread)

        # Wire worker signals → our public signals
        self._worker.position_received.connect(self.position_received)
        self._worker.ack_received.connect(self.ack_received)
        self._worker.error_received.connect(self.error_received)
        self._worker.mag_field_received.connect(self.mag_field_received)
        self._worker.pong_received.connect(self.pong_received)
        self._worker.raw_line_received.connect(self.raw_line_received)
        self._worker.wire_write.connect(self.wire_write)
        self._worker.worker_error.connect(self.serial_error)
        self._worker.connection_changed.connect(self._on_connection_changed)

        # Lifecycle wiring
        self._thread.started.connect(self._worker.run)
        self._worker.finished.connect(self._thread.quit)
        self._worker.finished.connect(self._worker.deleteLater)
        self._thread.finished.connect(self._thread.deleteLater)
        self._thread.finished.connect(self._on_thread_finished)

        self._thread.start()

    def disconnect_port(self) -> None:
        """Stop the worker and close the serial port."""
        if self._worker:
            self._worker.stop()
        # Thread will finish and emit finished → quit chain above

    def send(self, data: bytes) -> bool:
        """Enqueue bytes to be sent from the worker thread.

        Returns False and surfaces the problem via ``serial_error`` instead of
        silently dropping the frame: a dead worker thread used to turn every
        later send() into an invisible no-op, which is indistinguishable from
        "the command was sent and ignored".
        """
        if self._worker is None or not self._connected:
            self.serial_error.emit(
                f"Send dropped: serial link is not connected "
                f"({len(data)} bytes discarded)"
            )
            return False
        self._worker.enqueue(data)
        return True

    # ------------------------------------------------------------------
    # Slots
    # ------------------------------------------------------------------

    @pyqtSlot(bool)
    def _on_connection_changed(self, connected: bool) -> None:
        self._connected = connected
        self.connection_changed.emit(connected)

    @pyqtSlot()
    def _on_thread_finished(self) -> None:
        self._thread = None
        self._worker = None

    # ------------------------------------------------------------------
    # Utility (static, no serial needed)
    # ------------------------------------------------------------------

    @staticmethod
    def available_ports() -> list[str]:
        """Return a list of available serial port names on the current OS."""
        return sorted(p.device for p in serial.tools.list_ports.comports())