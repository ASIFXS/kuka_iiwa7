"""Plain-Python TCP client for the IiwaRos2Server Sunrise application.

No ROS dependency: usable from any Python 3 script, e.g.

    from iiwa_ros2_driver.sunrise_client import SunriseClient
    c = SunriseClient("172.31.1.147")
    c.connect()
    print(c.command("PING"))
    c.command("MOVE_JOINT 0 0.5 0 -1.2 0 0.8 0")
"""

import math
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Tuple


@dataclass
class RobotState:
    stamp_ms: int = 0
    q: List[float] = field(default_factory=lambda: [0.0] * 7)              # rad
    tau_measured: List[float] = field(default_factory=lambda: [0.0] * 7)   # Nm
    tau_external: List[float] = field(default_factory=lambda: [0.0] * 7)   # Nm
    pose_mm_abc: List[float] = field(default_factory=lambda: [0.0] * 6)    # x y z (mm) a b c (rad)
    wrench: List[float] = field(default_factory=lambda: [0.0] * 6)         # fx fy fz (N) mx my mz (Nm)
    mode: str = "unknown"
    ready: bool = False
    motion_active: bool = False
    override: float = 1.0
    last_error: str = "none"


def parse_state(line: str) -> Optional[RobotState]:
    t = line.split()
    # S t + 7*3 + 6 + 6 + mode ready active override error = 1+1+21+12+5 = 40 tokens
    if len(t) < 40 or t[0] != "S":
        return None
    v = [float(x) for x in t[1:35]]
    s = RobotState()
    s.stamp_ms = int(v[0])
    s.q = v[1:8]
    s.tau_measured = v[8:15]
    s.tau_external = v[15:22]
    s.pose_mm_abc = v[22:28]
    s.wrench = v[28:34]
    s.mode = t[35]
    s.ready = t[36] == "1"
    s.motion_active = t[37] == "1"
    s.override = float(t[38])
    s.last_error = t[39]
    return s


# ----------------------------------------------------------------------
# KUKA A,B,C (rotation Z, Y', X'') <-> quaternion (x, y, z, w)
# ----------------------------------------------------------------------

def abc_to_quat(a: float, b: float, c: float) -> Tuple[float, float, float, float]:
    cy, sy = math.cos(a / 2), math.sin(a / 2)
    cp, sp = math.cos(b / 2), math.sin(b / 2)
    cr, sr = math.cos(c / 2), math.sin(c / 2)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


def quat_to_abc(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    c = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    b = math.asin(sinp)
    a = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return a, b, c


class SunriseError(RuntimeError):
    pass


# commands that may be re-sent after a lost connection (no motion, no state change that adds up)
IDEMPOTENT = {"PING", "LIST", "GET", "GET_CONFIG", "GET_STATE", "PROG_STATUS", "STOP", "SERVO_STOP",
              "FREEDRIVE_STOP", "PROG_STOP", "CLEAR_ERROR", "SET_OVERRIDE", "DEV_LOGOUT"}


class SunriseClient:
    """Two TCP connections: commands (request/reply) and state (stream)."""

    def __init__(self, host: str, command_port: int = 30001, state_port: int = 30002,
                 timeout: float = 3.0):
        self.host = host
        self.command_port = command_port
        self.state_port = state_port
        self.timeout = timeout
        self._cmd_sock: Optional[socket.socket] = None
        self._cmd_file = None
        self._cmd_lock = threading.Lock()
        self._state_thread: Optional[threading.Thread] = None
        self._state_cb: Optional[Callable[[RobotState], None]] = None
        self._running = False
        self.latest_state: Optional[RobotState] = None
        self.state_connected = False
        # lines sent automatically after every (re)connect of the command socket,
        # e.g. ["DEV_LOGIN <password>"] - developer mode belongs to one TCP connection
        self.on_connect_lines: List[str] = []
        self.on_connect_replies: List[str] = []
        self._closed = False

    # ------------------------------------------------------------------
    def connect(self, state_callback: Optional[Callable[[RobotState], None]] = None):
        self._state_cb = state_callback
        self._closed = False
        self._connect_command()
        self._running = True
        if self._state_thread is None or not self._state_thread.is_alive():
            self._state_thread = threading.Thread(target=self._state_loop, daemon=True)
            self._state_thread.start()

    def close(self):
        self._running = False
        with self._cmd_lock:
            self._closed = True
            self._close_command()

    # ------------------------------------------------------------------
    @staticmethod
    def _check_line(line: str) -> bytes:
        """One protocol line: printable ASCII only. Rejects newlines, so one call can never smuggle
        a second command (which would also shift every following reply)."""
        line = line.strip()
        if not line or any(not (32 <= ord(ch) < 127) for ch in line):
            raise SunriseError("invalid command text (only printable ASCII, one line)")
        return (line + "\n").encode("ascii")

    def command(self, line: str) -> str:
        """Send one command, return the reply text after 'OK'. Raises SunriseError on 'ERR'.

        A dropped connection is re-opened automatically, but a command is only sent a second
        time if it is harmless to repeat (otherwise a slow reply could run a motion twice)."""
        data = self._check_line(line)
        word = line.split()[0].upper()
        with self._cmd_lock:
            if self._closed:
                raise SunriseError("client closed")
            for attempt in range(2):
                sent = False
                try:
                    if self._cmd_sock is None:
                        self._connect_command()
                    self._cmd_sock.sendall(data)
                    sent = True
                    reply = self._cmd_file.readline()
                    if not reply:
                        raise ConnectionError("connection closed by robot")
                    reply = reply.strip()
                    break
                except (OSError, ConnectionError, UnicodeError) as e:
                    self._close_command()
                    if attempt == 1 or (sent and word not in IDEMPOTENT):
                        raise SunriseError(f"robot not reachable ({self.host}:{self.command_port}): {e}")
        if reply.startswith("OK"):
            return reply[2:].strip()
        raise SunriseError(reply[3:].strip() if reply.startswith("ERR") else reply)

    # ------------------------------------------------------------------
    def _connect_command(self):
        s = socket.create_connection((self.host, self.command_port), timeout=self.timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(self.timeout)
        self._cmd_sock = s
        self._cmd_file = s.makefile("r", encoding="ascii", errors="replace", newline="\n")
        self.on_connect_replies = []
        for line in self.on_connect_lines:
            s.sendall(self._check_line(line))
            self.on_connect_replies.append((self._cmd_file.readline() or "").strip())

    def _close_command(self):
        try:
            if self._cmd_file:
                self._cmd_file.close()
            if self._cmd_sock:
                self._cmd_sock.close()
        except OSError:
            pass
        self._cmd_sock = None
        self._cmd_file = None

    def _state_loop(self):
        while self._running:
            try:
                with socket.create_connection((self.host, self.state_port), timeout=self.timeout) as s:
                    s.settimeout(self.timeout)
                    f = s.makefile("r", encoding="ascii", errors="replace", newline="\n")
                    self.state_connected = True
                    while self._running:
                        line = f.readline()
                        if not line:
                            break
                        try:
                            st = parse_state(line)
                        except ValueError:
                            continue
                        if st is None:
                            continue
                        self.latest_state = st
                        if self._state_cb:
                            try:
                                self._state_cb(st)
                            except Exception:  # a bad callback must not kill the state stream
                                pass
            except Exception:
                pass
            self.state_connected = False
            if self._running:
                time.sleep(1.0)
