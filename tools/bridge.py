#!/usr/bin/env python3
"""
Host bridge for doom-s3-serial.

Receives framed video/logs from the ESP32-S3 and sends key frames back.

Modes:
  ansi  - device renders 80x50 half-block ANSI; bridge forwards the bytes
  raw   - device sends 160x100 indexed RLE frames; bridge can display them as
          ANSI locally and/or write PPM frames for capture

Examples:
  python3 tools/bridge.py --port /dev/ttyACM0 --mode ansi
  python3 tools/bridge.py --port /dev/ttyACM0 --mode raw --raw-out frame.ppm
  python3 tools/bridge.py --port /dev/ttyUSB0 --mode raw --no-display
  tools\\bridge.bat --port COM3 --mode ansi
"""

import argparse
import collections
import os
import struct
import sys
import threading
import time
import traceback

IS_WINDOWS = os.name == "nt"

if IS_WINDOWS:
    import ctypes
    import msvcrt
else:
    import select
    import termios
    import tty

try:
    import serial
except ImportError:
    sys.stderr.write("pyserial is required; install it in the local Python environment\n")
    raise

ESP_SYNC0 = 0xA5
ESP_SYNC1 = 0x5A
HOST_SYNC0 = 0x5A
HOST_SYNC1 = 0xA5

HOST_KEY = 0x10
HOST_MODE = 0x11

FRAME_ANSI = 1
FRAME_RAW = 2
FRAME_LOG = 3
FRAME_HELLO = 4
FRAME_PALETTE = 5

KEY_UP = 0xAD
KEY_DOWN = 0xAF
KEY_LEFT = 0xAC
KEY_RIGHT = 0xAE
KEY_STRAFE_L = 0xA0
KEY_STRAFE_R = 0xA1
KEY_USE = 0xA2
KEY_FIRE = 0xA3
KEY_TAB = 0x09
KEY_ENTER = 0x0D
KEY_ESCAPE = 0x1B
KEY_BACKSPACE = 0x7F
KEY_RSHIFT = 0x80 + 0x36
KEY_RCTRL = 0x80 + 0x1D


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class FrameParser:
    """Parser for A5 5A <type> <len:u16le> <payload> <crc16:u16le>."""

    S_SYNC0, S_SYNC1, S_TYPE, S_LEN0, S_LEN1, S_PAYLOAD, S_CRC0, S_CRC1 = range(8)

    def __init__(self, on_bad_crc=None, on_stall=None):
        self.state = self.S_SYNC0
        self.frame_type = 0
        self.length = 0
        self.pos = 0
        self.payload = bytearray()
        self.crc = 0
        self.on_bad_crc = on_bad_crc
        self.on_stall = on_stall
        # When the current frame started. A real frame is <=60000 bytes and
        # completes in well under a second at 3 Mbit/s; if it does not, the
        # length field was corrupted and we must abandon it (see reset_if_stalled).
        self.frame_start = 0.0

    def feed(self, data: bytes):
        frames = []
        for byte in data:
            if self.state == self.S_SYNC0:
                if byte == ESP_SYNC0:
                    self.state = self.S_SYNC1
                    self.frame_start = time.monotonic()

            elif self.state == self.S_SYNC1:
                if byte == ESP_SYNC1:
                    self.state = self.S_TYPE
                else:
                    self.state = self.S_SYNC1 if byte == ESP_SYNC0 else self.S_SYNC0

            elif self.state == self.S_TYPE:
                self.frame_type = byte
                self.crc = crc16_ccitt(bytes([byte]))
                self.state = self.S_LEN0

            elif self.state == self.S_LEN0:
                self.length = byte
                self.crc = crc16_ccitt(bytes([byte]), self.crc)
                self.state = self.S_LEN1

            elif self.state == self.S_LEN1:
                self.length |= byte << 8
                self.crc = crc16_ccitt(bytes([byte]), self.crc)
                self.pos = 0
                if self.length == 0:
                    self.state = self.S_CRC0
                elif self.length <= 65535:
                    self.payload = bytearray(self.length)
                    self.state = self.S_PAYLOAD
                else:
                    self.state = self.S_SYNC0

            elif self.state == self.S_PAYLOAD:
                self.payload[self.pos] = byte
                self.crc = crc16_ccitt(bytes([byte]), self.crc)
                self.pos += 1
                if self.pos == self.length:
                    self.state = self.S_CRC0

            elif self.state == self.S_CRC0:
                if byte != self.crc & 0xFF:
                    self._crc_failed()
                    self.state = self.S_SYNC0
                else:
                    self.state = self.S_CRC1

            elif self.state == self.S_CRC1:
                if byte != (self.crc >> 8) & 0xFF:
                    self._crc_failed()
                else:
                    frames.append((self.frame_type, bytes(self.payload)))
                self.state = self.S_SYNC0
        return frames

    def _crc_failed(self):
        self._log_bad_crc()
        if self.on_bad_crc is not None:
            self.on_bad_crc()

    def reset_if_stalled(self, timeout: float = 1.5) -> bool:
        """Abandon an incomplete frame that has been hanging too long.

        A corrupted length field can make the parser wait for up to 65535
        payload bytes. On a static screen (e.g. the main menu) the firmware
        emits only a few delta bytes per keypress, so the bogus payload never
        fills, no CRC check is ever reached, no bad_crc is reported, and the
        display freezes permanently. A legitimate frame never takes this long,
        so treat an over-time frame as a wire error, resync to the next SYNC
        marker, and ask for a full repaint.
        """
        if self.state == self.S_SYNC0:
            return False
        if time.monotonic() - self.frame_start <= timeout:
            return False
        sys.stderr.write("[bridge] frame stalled, resyncing\r\n")
        self.state = self.S_SYNC0
        self.pos = 0
        self.payload = bytearray()
        cb = self.on_stall if self.on_stall is not None else self.on_bad_crc
        if cb is not None:
            cb()
        return True

    @staticmethod
    def _log_bad_crc():
        sys.stderr.write("[bridge] bad frame CRC\r\n")


ENABLE_EXTENDED_FLAGS = 0x0080
ENABLE_QUICK_EDIT_MODE = 0x0040


def disable_console_quickedit() -> bool:
    """Turn QuickEdit off on the Windows console input handle.

    QuickEdit is on by default. While a text selection is active the console
    stops accepting output, so a process writing to stdout blocks inside that
    write until the selection is cleared. For a video streamer that is fatal:
    the write never returns and the screen looks permanently frozen.
    """
    if not IS_WINDOWS:
        return True
    try:
        k32 = ctypes.windll.kernel32
        k32.GetStdHandle.restype = ctypes.c_void_p
        k32.GetStdHandle.argtypes = [ctypes.c_uint32]
        k32.GetConsoleMode.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
        k32.SetConsoleMode.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        STD_INPUT_HANDLE = -10 & 0xFFFFFFFF
        handle = k32.GetStdHandle(STD_INPUT_HANDLE)
        if not handle or handle == ctypes.c_void_p(-1).value:
            return False
        mode = ctypes.c_uint32()
        if not k32.GetConsoleMode(handle, ctypes.byref(mode)):
            return False
        # ENABLE_EXTENDED_FLAGS must be set for the QuickEdit change to apply.
        new_mode = (mode.value | ENABLE_EXTENDED_FLAGS) & ~ENABLE_QUICK_EDIT_MODE
        if new_mode == mode.value:
            return True
        return bool(k32.SetConsoleMode(handle, new_mode))
    except Exception:
        return False


class TerminalWriter:
    """Single thread that owns the terminal, so serial reads never block on it.

    A console write can block for a very long time (QuickEdit selection, paused
    output, a terminal that stopped draining its pipe). When the *reader* thread
    performed that write, one blocked write stopped every further serial read
    and the display stayed frozen forever even though the device kept running.
    Now the reader only enqueues data and this thread drains it.

    Backpressure: if the pending backlog exceeds `limit` bytes the queue is
    dropped and new frames are discarded until the queue drains, then a full
    repaint is requested (`on_backlog`). ANSI video is delta encoded, so
    replaying a huge stale backlog would show a wrong picture anyway; draining
    first guarantees the repaint frame itself is not dropped, bounds memory, and
    converges on the correct screen.
    """

    def __init__(self, out, on_backlog=None, limit=256 * 1024, log=None):
        self.out = out
        self.on_backlog = on_backlog
        self.limit = limit
        self.log = log or (lambda _msg: None)
        self.cv = threading.Condition()
        self.queue = collections.deque()
        self.pending = 0
        self.submitted = 0
        self.written = 0
        self.dropped = 0
        self.throttled = False
        self.blocked_since = 0.0
        self.stopped = False
        self.thread = threading.Thread(target=self._run, name="terminal-writer", daemon=True)
        self.thread.start()

    def submit(self, data: bytes):
        """Queue bytes for the terminal. Never blocks; returns immediately."""
        if not data:
            return
        overflowed = False
        with self.cv:
            self.submitted += len(data)
            if self.throttled:
                # Terminal is behind: discard deltas until the queue drains.
                # Dropping the *repaint* too would leave the screen stale, so
                # the repaint is only requested once the queue is empty.
                self.dropped += 1
                return
            if self.queue and self.pending + len(data) > self.limit:
                overflowed = True
                self.queue.clear()
                self.pending = 0
                self.dropped += 1
                self.throttled = True
                self.cv.notify()
            else:
                self.queue.append(bytes(data))
                self.pending += len(data)
                self.cv.notify()
        if overflowed:
            self.log(f"writer: backlog over {self.limit} bytes -> dropping deltas until drained")

    def text(self, msg: str):
        self.submit(msg.encode("utf-8", "replace"))

    def blocked_for(self) -> float:
        since = self.blocked_since
        return (time.monotonic() - since) if since else 0.0

    def _run(self):
        while True:
            with self.cv:
                while not self.queue and not self.stopped:
                    self.cv.wait(0.5)
                if not self.queue:
                    return
                chunk = self.queue.popleft()
                self.pending -= len(chunk)
            self.blocked_since = time.monotonic()
            try:
                self.out.write(chunk)
                self.out.flush()
                self.written += len(chunk)
            except Exception as exc:
                self.log(f"writer: terminal write failed: {exc!r}")
            finally:
                self.blocked_since = 0.0
            resume = False
            with self.cv:
                if self.throttled and not self.queue and self.pending == 0:
                    self.throttled = False
                    resume = True
            if resume:
                # Queue is empty again, so a full repaint will fit and the
                # screen converges on the current state instead of a stale mix.
                self.log("writer: queue drained -> full repaint, resuming")
                if self.on_backlog is not None:
                    try:
                        self.on_backlog()
                    except Exception:
                        pass

    def close(self, timeout=3.0):
        with self.cv:
            self.stopped = True
            self.cv.notify()
        self.thread.join(timeout)


class Sender:
    def __init__(self, ser):
        self.ser = ser
        self.lock = threading.Lock()

    def send(self, frame_type: int, payload: bytes):
        header = bytes([HOST_SYNC0, HOST_SYNC1, frame_type,
                        len(payload) & 0xFF, (len(payload) >> 8) & 0xFF])
        crc = crc16_ccitt(header[2:5] + payload)
        with self.lock:
            self.ser.write(header + payload + struct.pack("<H", crc))

    def key(self, pressed: bool, key: int):
        self.send(HOST_KEY, bytes([1 if pressed else 0, key & 0xFF]))

    def mode(self, raw: bool):
        self.send(HOST_MODE, bytes([1 if raw else 0]))


XTERM_LEVELS = (0, 95, 135, 175, 215, 255)
XTERM_BASE = (
    (0, 0, 0), (128, 0, 0), (0, 128, 0), (128, 128, 0),
    (0, 0, 128), (128, 0, 128), (0, 128, 128), (192, 192, 192),
    (128, 128, 128), (255, 0, 0), (0, 255, 0), (255, 255, 0),
    (0, 0, 255), (255, 0, 255), (0, 255, 255), (255, 255, 255),
)


def xterm_rgb(idx: int):
    if idx < 16:
        return XTERM_BASE[idx]
    if idx < 232:
        n = idx - 16
        return XTERM_LEVELS[n // 36], XTERM_LEVELS[(n // 6) % 6], XTERM_LEVELS[n % 6]
    v = 8 + (idx - 232) * 10
    return v, v, v


XTERM_RGB = [xterm_rgb(i) for i in range(256)]


def nearest_xterm(r: int, g: int, b: int) -> int:
    best, best_dist = 0, 1 << 60
    for idx, (tr, tg, tb) in enumerate(XTERM_RGB):
        dr, dg, db = r - tr, g - tg, b - tb
        dist = dr * dr * 2 + dg * dg * 3 + db * db
        if dist < best_dist:
            best_dist, best = dist, idx
            if dist == 0:
                break
    return best


class RawTerminal:
    """Convert raw indexed frames into dirty-cell half-block ANSI."""

    def __init__(self, writer=None):
        self.cols = 80
        self.rows = 50
        self.map = list(range(256))
        self.prev = {}
        self.writer = writer

    def _write(self, data: bytes):
        if self.writer is not None:
            self.writer.submit(data)
        else:
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()

    def set_palette(self, palette: bytes):
        if len(palette) < 768:
            return
        self.map = [
            nearest_xterm(palette[i * 3], palette[i * 3 + 1], palette[i * 3 + 2])
            for i in range(256)
        ]
        self.prev = {}
        self._write(b"\x1b[2J\x1b[H")

    def draw(self, payload: bytes):
        if len(payload) < 4:
            return
        width, height = struct.unpack_from("<HH", payload, 0)
        if width == 0 or height == 0:
            return

        fb = bytearray(width * height)
        pos = 4
        for y in range(height):
            x = 0
            while x < width and pos + 1 < len(payload):
                run = payload[pos]
                idx = payload[pos + 1]
                pos += 2
                if run == 0:
                    break
                end = min(x + run, width)
                fb[y * width + x:y * width + end] = bytes([idx]) * (end - x)
                x = end

        cols = min(self.cols, (width + 1) // 2)
        rows = min(self.rows, (height + 1) // 2)
        cells = {}
        for cy in range(rows):
            y0 = cy * height // rows
            y1 = min((cy + 1) * height // rows - 1, height - 1)
            for cx in range(cols):
                x = cx * width // cols
                top = self.map[fb[y0 * width + x]]
                bot = self.map[fb[y1 * width + x]]
                cells[(cy, cx)] = (top, bot)

        out = bytearray()
        last_fg = last_bg = -1
        full = not self.prev
        for cy in range(rows):
            cx = 0
            while cx < cols:
                cell = cells[(cy, cx)]
                if not full and self.prev.get((cy, cx)) == cell:
                    cx += 1
                    continue

                out += f"\x1b[{cy + 1};{cx + 1}H".encode()
                while cx < cols:
                    cell = cells[(cy, cx)]
                    if not full and self.prev.get((cy, cx)) == cell:
                        break
                    fg, bg = cell
                    if fg != last_fg:
                        out += f"\x1b[38;5;{fg}m".encode()
                        last_fg = fg
                    if bg != last_bg:
                        out += f"\x1b[48;5;{bg}m".encode()
                        last_bg = bg
                    out += "\u2580".encode()
                    cx += 1

        self.prev = cells
        if out:
            self._write(bytes(out))


def decode_raw(payload: bytes):
    width, height = struct.unpack_from("<HH", payload, 0)
    fb = bytearray(width * height)
    pos = 4
    for y in range(height):
        x = 0
        while x < width and pos + 1 < len(payload):
            run, idx = payload[pos], payload[pos + 1]
            pos += 2
            if run == 0:
                break
            end = min(x + run, width)
            fb[y * width + x:y * width + end] = bytes([idx]) * (end - x)
            x = end
    return width, height, fb


def write_ppm(path: str, payload: bytes, palette: bytes):
    width, height, fb = decode_raw(payload)
    rgb = bytearray(width * height * 3)
    if len(palette) >= 768:
        for i, idx in enumerate(fb):
            rgb[i * 3:i * 3 + 3] = palette[idx * 3:idx * 3 + 3]
    data = f"P6\n{width} {height}\n255\n".encode() + bytes(rgb)
    if path == "-":
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()
    else:
        with open(path, "wb") as f:
            f.write(data)


def map_key(data: bytes):
    if len(data) == 1:
        ch = data
        table = {
            b"w": KEY_UP, b"W": KEY_UP,
            b"s": KEY_DOWN, b"S": KEY_DOWN,
            b"a": KEY_LEFT, b"A": KEY_LEFT,
            b"d": KEY_RIGHT, b"D": KEY_RIGHT,
            b"q": KEY_STRAFE_L, b"Q": KEY_STRAFE_L,
            b"e": KEY_STRAFE_R, b"E": KEY_STRAFE_R,
            b" ": KEY_FIRE,
            b"f": KEY_USE, b"F": KEY_USE,
            b"\t": KEY_TAB,
            b"\r": KEY_ENTER, b"\n": KEY_ENTER,
            b"\x7f": KEY_BACKSPACE, b"\x08": KEY_BACKSPACE,
            b"\x1b": KEY_ESCAPE,
        }
        if ch in table:
            return table[ch]
        if b"a" <= ch <= b"z":
            return ch[0] - 32
        if b"A" <= ch <= b"Z" or b"0" <= ch <= b"9":
            return ch[0]
    else:
        table = {
            b"\x1b[A": KEY_UP,
            b"\x1b[B": KEY_DOWN,
            b"\x1b[C": KEY_RIGHT,
            b"\x1b[D": KEY_LEFT,
            b"\x1b[Z": KEY_RSHIFT,
        }
        return table.get(data)
    return None


if IS_WINDOWS:
    WINDOWS_SPECIAL_KEYS = {
        "H": b"\x1b[A",  # Up
        "P": b"\x1b[B",  # Down
        "M": b"\x1b[C",  # Right
        "K": b"\x1b[D",  # Left
        "\t": b"\x1b[Z",  # Shift+Tab
        "S": b"\x7f",    # Delete
    }

    def enable_windows_ansi() -> None:
        """Enable xterm-style escape processing in Windows Terminal / console."""
        try:
            kernel32 = ctypes.windll.kernel32
            handle = kernel32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
            mode = ctypes.c_uint32()
            if kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
                kernel32.SetConsoleMode(handle, mode.value | 0x0004)  # ENABLE_VIRTUAL_TERMINAL_PROCESSING
        except Exception:
            pass

    def read_key() -> bytes:
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):
            code = msvcrt.getwch()
            return WINDOWS_SPECIAL_KEYS.get(code, code.encode("utf-8", "replace"))
        return ch.encode("utf-8", "replace")

else:
    def enable_windows_ansi() -> None:
        pass

    def read_escape() -> bytes:
        data = b"\x1b"
        if select.select([sys.stdin], [], [], 0.03)[0]:
            data += os.read(sys.stdin.fileno(), 8)
        return data

    def read_key() -> bytes:
        data = os.read(sys.stdin.fileno(), 1)
        if data == b"\x1b":
            data = read_escape()
        return data


def main(argv=None):
    parser = argparse.ArgumentParser(description="DOOM ESP32-S3 serial bridge")
    default_port = "COM3" if IS_WINDOWS else "/dev/ttyACM0"
    parser.add_argument("--port", default=os.environ.get("DOOM_PORT", default_port))
    parser.add_argument("--baud", type=int, default=int(os.environ.get("DOOM_BAUD", "3000000")))
    parser.add_argument("--mode", choices=("ansi", "raw"), default="ansi")
    parser.add_argument("--raw-out", help="Write each RAW frame as PPM to this path ('-' for stdout)")
    parser.add_argument("--no-display", action="store_true", help="Do not locally display RAW frames")
    parser.add_argument("--log", default=os.environ.get("DOOM_LOG"),
                        help="Append a diagnostic heartbeat/event log to this file "
                             "(default: $DOOM_LOG)")
    parser.add_argument("--repaint-idle", type=float, default=4.0,
                        help="Force a full repaint after this many idle seconds (0 disables)")
    args = parser.parse_args(argv)

    enable_windows_ansi()
    quickedit_off = disable_console_quickedit()
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    if IS_WINDOWS:
        # At 3 Mbit/s a full ANSI repaint is ~80 KiB and RAW is ~20 KiB/frame.
        # pyserial defaults to a 4 KiB RX buffer on Windows, which overflows as
        # soon as the terminal write blocks and silently desyncs the delta stream.
        try:
            ser.set_buffer_size(rx_size=4 * 1024 * 1024, tx_size=65536)
        except Exception:
            pass
    sender = Sender(ser)
    raw_mode = args.mode == "raw"

    # Optional diagnostics: a heartbeat + event log that survives a freeze so we
    # can tell whether the device stopped sending, the reader thread died, or the
    # terminal stopped accepting output (write_blocked keeps climbing).
    log_fp = None
    if args.log:
        try:
            # Keep the file bounded: rotate (truncate) once it passes 2 MiB.
            mode = "a"
            try:
                if os.path.getsize(args.log) > 2 * 1024 * 1024:
                    mode = "w"
            except OSError:
                pass
            log_fp = open(args.log, mode, encoding="utf-8", buffering=1)
        except Exception as exc:
            sys.stderr.write(f"[bridge] cannot open log {args.log}: {exc}\r\n")
    log_lock = threading.Lock()

    def log(msg):
        if log_fp is None:
            return
        with log_lock:
            log_fp.write(time.strftime("%H:%M:%S") + f".{int(time.time() * 1000) % 1000:03d} {msg}\n")

    stats = {"frames": 0, "cells": 0, "bytes": 0, "hellos": 0, "crc": 0, "stalls": 0}
    last_frame = [time.monotonic()]
    reader_alive = threading.Event()
    reader_alive.set()

    # ANSI video is delta-encoded: the firmware only sends changed cells and
    # never resends the rest. A single dropped/corrupt frame therefore leaves
    # the terminal permanently out of sync (stuck or inverted colours) until a
    # full repaint happens. Re-sending the mode frame makes the firmware clear
    # its "previous cell" cache and emit a complete 80x50 screen next frame.
    resync_lock = threading.Lock()
    last_resync = [0.0]

    def request_full_repaint(force=False):
        now = time.monotonic()
        with resync_lock:
            if not force and now - last_resync[0] < 0.5:
                return
            last_resync[0] = now
        try:
            sender.mode(raw_mode)
        except Exception:
            pass

    def on_crc():
        stats["crc"] += 1
        log("event: bad CRC -> full repaint")
        request_full_repaint()

    def on_stall():
        stats["stalls"] += 1
        log("event: frame stalled -> full repaint")
        request_full_repaint()

    parser_frames = FrameParser(on_bad_crc=on_crc, on_stall=on_stall)
    palette = bytearray(768)
    # All terminal output goes through one thread; the reader must never block on
    # a console write (that is what produced the permanent freezes).
    writer = TerminalWriter(sys.stdout.buffer, on_backlog=lambda: request_full_repaint(True),
                            log=log)
    terminal = RawTerminal(writer)

    sender.mode(raw_mode)
    writer.submit(b"\x1b[2J\x1b[H\x1b[?25l")
    sys.stderr.write(f"[bridge] {args.port} @ {args.baud}, mode={args.mode}\r\n")
    sys.stderr.write("[bridge] WASD/arrows move, Q/E strafe, Space fire, F use, "
                     "Esc menu, Ctrl+C exit\r\n")
    if IS_WINDOWS and not quickedit_off:
        sys.stderr.write("[bridge] warning: could not disable console QuickEdit; "
                         "avoid selecting text in this window\r\n")
    log(f"=== bridge start port={args.port} baud={args.baud} mode={args.mode} ===")
    if log_fp is not None:
        sys.stderr.write(f"[bridge] diagnostics -> {args.log} (send this after a freeze)\r\n")

    stop = threading.Event()

    def dispatch(frame_type, payload):
        if frame_type == FRAME_HELLO:
            stats["hellos"] += 1
            if len(payload) >= 6:
                writer.text(f"\r\n[bridge] firmware: {payload[:6].decode('ascii', 'replace')}\r\n")
                log("event: HELLO (device boot/handshake)")
        elif frame_type == FRAME_LOG:
            writer.text("\r\n[doom] " + payload.decode("utf-8", "replace") + "\r\n")
        elif frame_type == FRAME_PALETTE:
            palette[:] = payload[:768]
            terminal.set_palette(bytes(palette))
        elif frame_type == FRAME_ANSI:
            if not raw_mode:
                gap = time.monotonic() - last_frame[0]
                if gap > 1.5:
                    log(f"event: frame after {gap:.1f}s gap")
                last_frame[0] = time.monotonic()
                stats["frames"] += 1
                stats["cells"] += payload.count(b"\xe2\x96\x80")
                # Never writes to the console from this thread: queueing keeps
                # serial reads flowing even if the terminal stalls.
                writer.submit(payload)
        elif frame_type == FRAME_RAW:
            if raw_mode:
                if args.raw_out:
                    write_ppm(args.raw_out, payload, bytes(palette))
                if not args.no_display:
                    terminal.draw(payload)

    def reader():
        try:
            while not stop.is_set():
                data = ser.read(4096)
                if data:
                    stats["bytes"] += len(data)
                    for frame_type, payload in parser_frames.feed(data):
                        try:
                            dispatch(frame_type, payload)
                        except Exception:
                            log("event: frame handler exception\n" + traceback.format_exc())
                # Runs even on empty reads, so a frame left hanging mid-payload is
                # abandoned even when the link goes completely quiet.
                parser_frames.reset_if_stalled()
        except Exception:
            reader_alive.clear()
            tb = traceback.format_exc()
            sys.stderr.write("[bridge] READER THREAD CRASHED:\r\n" + tb + "\r\n")
            log("event: READER THREAD CRASHED\n" + tb)

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    def watchdog():
        last_repaint = [time.monotonic()]
        warned_blocked = [False]
        while not stop.wait(1.0):
            now = time.monotonic()
            idle = now - last_frame[0]
            blocked = writer.blocked_for()
            log(f"hb frames={stats['frames']} cells={stats['cells']} bytes={stats['bytes']} "
                f"hello={stats['hellos']} crc={stats['crc']} stall={stats['stalls']} "
                f"idle={idle:.1f}s write_blocked={blocked:.1f}s queued={writer.pending} "
                f"dropped={writer.dropped} reader_alive={reader_alive.is_set()}")
            if blocked >= 2.0:
                # The terminal stopped accepting output. Keep retrying the
                # QuickEdit fix (selection halts console output) and say what is
                # happening. Serial keeps streaming meanwhile, so nothing is lost
                # and the repaint below runs as soon as output resumes.
                if IS_WINDOWS:
                    disable_console_quickedit()
                if not warned_blocked[0]:
                    warned_blocked[0] = True
                    log(f"terminal blocked for {blocked:.1f}s (QuickEdit selection or "
                        f"paused output?); serial still streaming")
            elif warned_blocked[0]:
                warned_blocked[0] = False
                log("terminal output resumed -> full repaint")
                request_full_repaint()
            # Self-healing: if the device is quiet for a while but the reader is
            # alive, force a full repaint. On a static screen this is invisible
            # (identical pixels); if the display had desynced it recovers instead
            # of staying frozen forever. Skipped once the reader thread is dead
            # (nothing can be received then) and in RAW mode.
            if (not raw_mode and args.repaint_idle > 0 and reader_alive.is_set()
                    and idle >= args.repaint_idle and now - last_repaint[0] >= args.repaint_idle):
                last_repaint[0] = now
                log(f"watchdog: no frame for {idle:.1f}s -> forcing full repaint")
                request_full_repaint()
    threading.Thread(target=watchdog, daemon=True).start()

    old_termios = None
    try:
        if not IS_WINDOWS and sys.stdin.isatty():
            old_termios = termios.tcgetattr(sys.stdin.fileno())
            tty.setraw(sys.stdin.fileno())

        while True:
            data = read_key()
            if not data:
                break
            if data == b"\x03":  # Ctrl+C
                break
            key = map_key(data)
            if key is None:
                continue
            sender.key(True, key)
            time.sleep(0.05)
            sender.key(False, key)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if old_termios is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_termios)
        enable_windows_ansi()
        writer.submit(b"\x1b[?25h\x1b[0m\x1b[2J\x1b[H")
        writer.close()
        log("=== bridge stop ===")
        if log_fp is not None:
            try:
                log_fp.close()
            except Exception:
                pass
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
