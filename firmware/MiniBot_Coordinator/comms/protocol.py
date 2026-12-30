"""
comms/protocol.py  —  MiniBot Chess Swarm Coordinator

Numeric CSV-over-serial protocol (newline-terminated).
All messages are prefixed with '>'.

Host → ESP32 commands:
    >0,{id:02X},{mode},{duty1},{duty2}                       Motor test
    >1,{id:02X},{x_mm},{y_mm},{theta_rad},{duration_ms},{rotate_only:0|1},{correct_position:0|1}   Position command
    >2,{id:02X}                                              Position request
    >5,{id:02X}                                              Mag field request
    >7                                                   Sync broadcast
    >253,{index},{duration_ms},{0|1}                     Electromagnet hold test
    >254,{0|1}                                           Electromagnet enable/disable
    >255                                                 Ping

ESP32 → Host responses:
    >3,{id:02X},{x_mm},{y_mm},{theta_rad},{timestamp_ms},{battery_v}   ACK / position update
    >4,{id:02X},{err_type},{timestamp_ms}                              NACK
    >6,{id:02X},{bx},{by},{bz},{timestamp_ms}                          Mag field response
    >253,{index},{duration_ms}                                     Electromagnet test ack
    >255                                                           Pong
    >ERR,{message}                                                 Parse error

Theta is transmitted in radians on the wire.  Builder functions accept degrees
and convert internally; parse_line converts back to degrees so the rest of the
application can remain degree-based.

Piece IDs are transmitted as two uppercase HEX digits (COMM.ID_FORMAT), e.g.
piece 0x1A goes out as "1A".  Every UI surface is hex (Piece.id_hex, the tracker
column, the hex spinboxes), so builders and parsers must agree on hex.  A
decimal-out / hex-in mismatch silently misroutes every ID >= 0x0A, which looks
exactly like "only the first command was sent".
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Union

from config import COMM


def _fmt_id(piece_id: int) -> str:
    """Format a piece ID for the wire using the single agreed ID base."""
    return f"{piece_id:{COMM.ID_FORMAT}}"


def _parse_id(token: Union[str, bytes]) -> int:
    """Parse a wire piece ID using the single agreed ID base (hex)."""
    if isinstance(token, bytes):
        token = token.decode(COMM.ENCODING)
    return int(token, 16)


def _fmt_duration(duration_ms: float) -> int:
    """Coerce a move duration to a clamped integer number of milliseconds."""
    if duration_ms is None:
        return 1
    value = int(round(float(duration_ms)))
    return max(1, min(value, int(COMM.MAX_DURATION_MS)))


# ---------------------------------------------------------------------------
# Parsed message dataclass
# ---------------------------------------------------------------------------


@dataclass
class ParsedMessage:
    """Structured representation of one line received from the ESP32.

    Attributes:
        msg_type:     One of the COMM.RESP_* constants (int or 'ERR'), or
                      'UNKNOWN' for unrecognised lines.
        piece_id:     Integer piece ID, present for ACK / NACK / mag field.
        x_mm:         X position (mm), present for ACK only.
        y_mm:         Y position (mm), present for ACK only.
        theta_deg:    Orientation in degrees (converted from wire radians),
                      present for ACK only.
        timestamp_ms: ESP internal timestamp (ms), present for ACK / NACK /
                      mag field responses.
        battery_v:    Battery voltage (V), present for ACK only.
        err_type:     Numeric error code, present for NACK only.
        reason:       String representation of err_type for display / logging.
        mag_x:        Magnetic field X component, present for mag field only.
        mag_y:        Magnetic field Y component, present for mag field only.
        mag_z:        Magnetic field Z component, present for mag field only.
        parse_error:  Error message text, present for RESP_PARSE_ERROR only.
        raw:          The original raw string for logging / debug.
    """

    msg_type: Union[int, str]
    piece_id: Optional[int] = None
    x_mm: Optional[float] = None
    y_mm: Optional[float] = None
    theta_deg: Optional[float] = None
    timestamp_ms: Optional[int] = None
    battery_v: Optional[float] = None
    err_type: Optional[int] = None
    reason: Optional[str] = None
    mag_x: Optional[float] = None
    mag_y: Optional[float] = None
    mag_z: Optional[float] = None
    parse_error: Optional[str] = None
    raw: str = ""


# ---------------------------------------------------------------------------
# Command builders  (host → ESP32)
# ---------------------------------------------------------------------------


def build_motor_test(
    piece_id: int,
    mode: int,
    duty1: int,
    duty2: int,
) -> bytes:
    """Build a motor test command (cmd_id=0).

    Format: ``>0,{id:02X},{mode},{duty1},{duty2}\\n``
    """
    line = (
        f"{COMM.MSG_PREFIX}{COMM.CMD_MOTOR_TEST}"
        f"{COMM.DELIMITER}{_fmt_id(piece_id)}"
        f"{COMM.DELIMITER}{mode}"
        f"{COMM.DELIMITER}{duty1}"
        f"{COMM.DELIMITER}{duty2}"
        f"{COMM.TERMINATOR}"
    )
    return line.encode(COMM.ENCODING)


def build_position_command(
    piece_id: int,
    x_mm: float,
    y_mm: float,
    theta_deg: float,
    duration_ms: int,
    rotate_only: bool = False,
    correct_position: bool = False,
) -> bytes:
    """Build a position command (cmd_id=1).

    Format: ``>1,{id:02X},{x_mm:.2f},{y_mm:.2f},{theta_rad:.4f},{duration_ms},{rotate_only:0|1},{correct_position:0|1}\\n``

    Args:
        rotate_only: True = the firmware ignores x/y and turns in place to
                     theta, anchored to the pose the robot actually stands on.
        correct_position:
                     True = the firmware waits for a fresh sensed pose after
                     the move and drives back into tolerance of the target.
                     Only the last command of a piece's route should set it.

    Both flags are sent as ``1``/``0``.  The Server defaults them to 0 when the
    trailing fields are absent, so a 5-field frame still parses.
    """
    theta_rad = math.radians(theta_deg if theta_deg is not None else 0.0)
    line = (
        f"{COMM.MSG_PREFIX}{COMM.CMD_POSITION}"
        f"{COMM.DELIMITER}{_fmt_id(piece_id)}"
        f"{COMM.DELIMITER}{x_mm:.2f}"
        f"{COMM.DELIMITER}{y_mm:.2f}"
        f"{COMM.DELIMITER}{theta_rad:.4f}"
        f"{COMM.DELIMITER}{_fmt_duration(duration_ms)}"
        f"{COMM.DELIMITER}{1 if rotate_only else 0}"
        f"{COMM.DELIMITER}{1 if correct_position else 0}"
        f"{COMM.TERMINATOR}"
    )
    return line.encode(COMM.ENCODING)


def build_position_request(piece_id: int) -> bytes:
    """Build a position request for a single piece (cmd_id=2).

    Format: ``>2,{id:02X}\\n``  — the broadcast value 0xFF is sent as "FF".
    """
    line = (
        f"{COMM.MSG_PREFIX}{COMM.CMD_POSITION_REQUEST}"
        f"{COMM.DELIMITER}{_fmt_id(piece_id)}"
        f"{COMM.TERMINATOR}"
    )
    return line.encode(COMM.ENCODING)


def build_mag_field_request(piece_id: int) -> bytes:
    """Build a magnetic field request for a single piece (cmd_id=5).

    Format: ``>5,{id:02X}\\n``
    """
    line = (
        f"{COMM.MSG_PREFIX}{COMM.CMD_MAG_FIELD_REQUEST}"
        f"{COMM.DELIMITER}{_fmt_id(piece_id)}"
        f"{COMM.TERMINATOR}"
    )
    return line.encode(COMM.ENCODING)


def build_sync() -> bytes:
    """Build a sync broadcast command (cmd_id=7).

    Format: ``>7\\n``
    """
    return f"{COMM.MSG_PREFIX}{COMM.CMD_SYNC}{COMM.TERMINATOR}".encode(COMM.ENCODING)


def build_emag_test(
    index: int,
    duration_ms: int,
    forward: bool = True,
) -> bytes:
    """Build a single-electromagnet hold test command (cmd_id=253).

    Args:
        index: Electromagnet index to energise. Existence is verified on the
               ESP32, which replies ">ERR,..." when the index is not present.
        duration_ms: Hold time in milliseconds, within
                     [COMM.EMAG_TEST_MIN_MS, COMM.EMAG_TEST_MAX_MS].
        forward: True to apply forward power, False to apply reverse power.

    Format: ``>253,{index},{duration_ms},{0|1}\\n`` where the trailing flag
    is COMM.MAG_ON (1) for forward and COMM.MAG_OFF (0) for reverse.
    """
    if not isinstance(index, int) or not isinstance(duration_ms, int):
        raise TypeError("Electromagnet index and duration must be integers")
    if not COMM.EMAG_INDEX_MIN <= index <= COMM.EMAG_INDEX_MAX:
        raise ValueError(f"Invalid electromagnet index: {index!r}")
    if not COMM.EMAG_TEST_MIN_MS <= duration_ms <= COMM.EMAG_TEST_MAX_MS:
        raise ValueError(f"Invalid electromagnet test duration: {duration_ms!r} ms")
    direction = COMM.MAG_ON if forward else COMM.MAG_OFF
    line = (
        f"{COMM.MSG_PREFIX}{COMM.CMD_EMAG_TEST}"
        f"{COMM.DELIMITER}{index}"
        f"{COMM.DELIMITER}{duration_ms}"
        f"{COMM.DELIMITER}{direction}"
        f"{COMM.TERMINATOR}"
    )
    return line.encode(COMM.ENCODING)


def build_electromagnet(state: int) -> bytes:
    """Build an electromagnet enable/disable command (cmd_id=254).

    Args:
        state: COMM.MAG_OFF (0) to disable, COMM.MAG_ON (1) to enable.

    Format: ``>254,{0|1}\\n``
    """
    if state not in (COMM.MAG_OFF, COMM.MAG_ON):
        raise ValueError(f"Invalid electromagnet state: {state!r}")
    line = (
        f"{COMM.MSG_PREFIX}{COMM.CMD_ELECTROMAGNET}"
        f"{COMM.DELIMITER}{state}"
        f"{COMM.TERMINATOR}"
    )
    return line.encode(COMM.ENCODING)


def build_ping() -> bytes:
    """Build a ping command (cmd_id=255).

    Format: ``>255\\n``
    """
    return f"{COMM.MSG_PREFIX}{COMM.CMD_PING}{COMM.TERMINATOR}".encode(COMM.ENCODING)


# ---------------------------------------------------------------------------
# Response parser  (ESP32 → host)
# ---------------------------------------------------------------------------


def parse_line(raw: Union[str, bytes]) -> ParsedMessage:
    """Parse one newline-terminated line from the ESP32.

    Returns a ParsedMessage with msg_type='UNKNOWN' for lines that do not
    match the expected protocol.

    Args:
        raw: A single line (str or bytes).  Trailing whitespace is stripped.

    Returns:
        ParsedMessage with populated fields.  Theta is converted from wire
        radians to degrees.
    """
    if isinstance(raw, bytes):
        try:
            raw = raw.decode(COMM.ENCODING)
        except UnicodeDecodeError:
            return ParsedMessage(msg_type="UNKNOWN", raw=repr(raw))

    raw = raw.strip()

    if not raw:
        return ParsedMessage(msg_type="UNKNOWN", raw=raw)

    # All valid frames start with '>'
    if not raw.startswith(COMM.MSG_PREFIX):
        return ParsedMessage(msg_type="UNKNOWN", raw=raw)

    body = raw[len(COMM.MSG_PREFIX) :]
    parts = body.split(COMM.DELIMITER)

    # Parse error from ESP: >ERR,{message}
    if parts[0] == COMM.RESP_PARSE_ERROR:
        message = COMM.DELIMITER.join(parts[1:]) if len(parts) > 1 else ""
        return ParsedMessage(
            msg_type=COMM.RESP_PARSE_ERROR,
            parse_error=message,
            raw=raw,
        )

    try:
        msg_id = int(parts[0])
    except (ValueError, IndexError):
        return ParsedMessage(msg_type="UNKNOWN", raw=raw)

    try:
        if msg_id == COMM.RESP_ACK and len(parts) == 7:
            # >3,{id:02X},{x_mm},{y_mm},{theta_rad},{timestamp_ms},{battery_v}
            theta_deg = math.degrees(float(parts[4]))
            return ParsedMessage(
                msg_type=COMM.RESP_ACK,
                piece_id=_parse_id(parts[1]),
                x_mm=float(parts[2]),
                y_mm=float(parts[3]),
                theta_deg=theta_deg,
                timestamp_ms=int(parts[5]),
                battery_v=float(parts[6]),
                raw=raw,
            )

        if msg_id == COMM.RESP_NACK and len(parts) == 4:
            # >4,{id:02X},{err_type},{timestamp_ms}
            err_type_val = int(parts[2])
            return ParsedMessage(
                msg_type=COMM.RESP_NACK,
                piece_id=_parse_id(parts[1]),
                err_type=err_type_val,
                reason=str(err_type_val),
                timestamp_ms=int(parts[3]),
                raw=raw,
            )

        if msg_id == COMM.RESP_MAG_FIELD and len(parts) == 6:
            # >6,{id:02X},{bx},{by},{bz},{timestamp_ms}
            return ParsedMessage(
                msg_type=COMM.RESP_MAG_FIELD,
                piece_id=_parse_id(parts[1]),
                mag_x=float(parts[2]),
                mag_y=float(parts[3]),
                mag_z=float(parts[4]),
                timestamp_ms=int(parts[5]),
                raw=raw,
            )

        if msg_id == COMM.RESP_PONG and len(parts) == 1:
            # >255
            return ParsedMessage(msg_type=COMM.RESP_PONG, raw=raw)

    except (ValueError, IndexError):
        pass

    return ParsedMessage(msg_type="UNKNOWN", raw=raw)
