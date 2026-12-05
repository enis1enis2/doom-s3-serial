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
import os
import struct
import sys
import threading
import time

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

    def __init__(self, on_bad_crc=None):
        self.state = self.S_SYNC0
        self.frame_type = 0
        self.length = 0
        self.pos = 0
        self.payload = bytearray()
        self.crc = 0
        self.on_bad_crc = on_bad_crc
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
        if self.on_bad_crc is not None:
            self.on_bad_crc()
        return True

    @staticmethod
    def _log_bad_crc():
        sys.stderr.write("[bridge] bad frame CRC\r\n")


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

    def __init__(self):
        self.cols = 80
        self.rows = 50
        self.map = list(range(256))
        self.prev = {}

    def set_palette(self, palette: bytes):
        if len(palette) < 768:
            return
        self.map = [
            nearest_xterm(palette[i * 3], palette[i * 3 + 1], palette[i * 3 + 2])
            for i in range(256)
        ]
        self.prev = {}
        sys.stdout.write("\x1b[2J\x1b[H")
        sys.stdout.flush()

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
            sys.stdout.buffer.write(out)
            sys.stdout.buffer.flush()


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
    args = parser.parse_args(argv)

    enable_windows_ansi()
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

    # ANSI video is delta-encoded: the firmware only sends changed cells and
    # never resends the rest. A single dropped/corrupt frame therefore leaves
    # the terminal permanently out of sync (stuck or inverted colours) until a
    # full repaint happens. Re-sending the mode frame makes the firmware clear
    # its "previous cell" cache and emit a complete 80x50 screen next frame.
    resync_lock = threading.Lock()
    last_resync = [0.0]

    def request_full_repaint():
        now = time.monotonic()
        with resync_lock:
            if now - last_resync[0] < 0.5:
                return
            last_resync[0] = now
        try:
            sender.mode(raw_mode)
        except Exception:
            pass

    parser_frames = FrameParser(on_bad_crc=request_full_repaint)
    palette = bytearray(768)
    terminal = RawTerminal()

    sender.mode(raw_mode)
    sys.stdout.write("\x1b[2J\x1b[H\x1b[?25l")
    sys.stdout.flush()
    sys.stderr.write(f"[bridge] {args.port} @ {args.baud}, mode={args.mode}\r\n")
    sys.stderr.write("[bridge] WASD/arrows move, Q/E strafe, Space fire, F use, "
                     "Esc menu, Ctrl+C exit\r\n")

    stop = threading.Event()

    def reader():
        while not stop.is_set():
            data = ser.read(4096)
            if data:
                for frame_type, payload in parser_frames.feed(data):
                    if frame_type == FRAME_HELLO:
                        if len(payload) >= 6:
                            sys.stderr.write(f"[bridge] firmware: {payload[:6].decode('ascii', 'replace')}\r\n")
                    elif frame_type == FRAME_LOG:
                        sys.stderr.write("[doom] " + payload.decode("utf-8", "replace") + "\r\n")
                    elif frame_type == FRAME_PALETTE:
                        palette[:] = payload[:768]
                        terminal.set_palette(bytes(palette))
                    elif frame_type == FRAME_ANSI:
                        if not raw_mode:
                            sys.stdout.buffer.write(payload)
                            sys.stdout.buffer.flush()
                    elif frame_type == FRAME_RAW:
                        if raw_mode:
                            if args.raw_out:
                                write_ppm(args.raw_out, payload, bytes(palette))
                            if not args.no_display:
                                terminal.draw(payload)
            # Runs even on empty reads, so a frame left hanging mid-payload is
            # abandoned even when the link goes completely quiet.
            parser_frames.reset_if_stalled()

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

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
        sys.stdout.write("\x1b[?25h\x1b[0m\x1b[2J\x1b[H")
        sys.stdout.flush()
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
