"""Web teach pendant for the KUKA LBR iiwa (simulation + real robot).

Runs WITHOUT ROS (plain Python 3 standard library). Start it on the PC that
is connected to the robot's KLI network:

    ros2 run iiwa_ros2_driver web_pendant                     # with ROS installed
    python3 web_pendant.py --robot 172.31.1.147               # or as a plain script

then open http://localhost:8080 in a browser.

* Simulation mode (light blue): everything runs in the browser, the robot never moves.
* Real mode (light red): commands go to the IiwaRos2Server app on the robot
  (ports 30001/30002, the same protocol the ROS 2 driver uses).

Safety notes
* By default the server only listens on 127.0.0.1 (this PC). Use --bind 0.0.0.0
  only on a closed lab network (e.g. to use a tablet): anyone who can open the
  page can then move the robot.
* The SmartPad E-STOP, enabling switch, safety configuration (KRF/CRR, collision
  detection, speed limits) are NOT changed by this tool and always win.
* The developer password is checked by the robot (only a SHA-256 hash is stored there).
"""

import argparse
import ipaddress
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    from .sunrise_client import SunriseClient, SunriseError
except ImportError:  # started as a plain script
    from sunrise_client import SunriseClient, SunriseError

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
DEV_TIMEOUT_S = 15 * 60  # same as the SmartPad developer mode
# commands the robot only accepts in developer mode (same list as IiwaRos2Server.java)
DEV_COMMANDS = {"SET_JOINT_SPEED", "SET_CART_SPEED", "SET_STATE_RATE", "SET_PAYLOAD", "SET_TCP",
                "SET_CONTROL_MODE", "SET_FORCE", "SET_FORCE_CAPS", "SET_FORCE_LIMITS", "SET_FORCE_STOP"}
MAX_BODY = 256 * 1024


def parse_kv(text):
    out = {}
    for tok in text.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


class Pendant:
    def __init__(self, host, cmd_port, state_port):
        self.host = host
        self.cmd_port = cmd_port
        self.state_port = state_port
        self.client = None
        self.conn_lock = threading.Lock()
        self.settings = {}
        self.prog = {}
        self.dev = False
        self.dev_owner = None   # browser window that unlocked developer mode
        self.dev_since = 0.0
        self.link_ok = False
        self.last_error = ""
        self.state_rx = 0.0
        threading.Thread(target=self._poll_loop, daemon=True).start()

    # ------------------------------------------------------------------
    def connect(self, host=None, cmd_port=None, state_port=None):
        with self.conn_lock:
            if self.client is not None:
                self.client.close()
                self.client = None
            self.host = host or self.host
            self.cmd_port = int(cmd_port or self.cmd_port)
            self.state_port = int(state_port or self.state_port)
            self.dev = False
            c = SunriseClient(self.host, self.cmd_port, self.state_port, timeout=2.0)
            try:
                c.connect(state_callback=self._on_state)
                version = c.command("PING")
            except (OSError, SunriseError) as e:
                c.close()
                self.link_ok = False
                self.last_error = f"cannot reach robot {self.host}:{self.cmd_port} ({e})"
                raise SunriseError(self.last_error)
            self.client = c
            self.link_ok = True
            self.last_error = ""
        self._refresh()
        return version

    def disconnect(self):
        with self.conn_lock:
            if self.client is not None:
                try:
                    if self.dev:
                        self.client.command("DEV_LOGOUT")
                except SunriseError:
                    pass
                self.client.close()
            self.client = None
            self.link_ok = False
            self.dev = False
            self.settings = {}
            self.prog = {}

    def _on_state(self, _st):
        self.state_rx = time.time()

    # ------------------------------------------------------------------
    def _protected(self, words):
        w = words[0].upper()
        if w in DEV_COMMANDS or w == "DEV_LOGOUT":
            return True
        return w == "SET" and (len(words) < 2 or words[1].lower() != "override")

    def command(self, line, client="server"):
        """client = id of the browser window. The robot connection is shared by all windows, so
        developer mode is bound to the window that logged in (others cannot use it)."""
        c = self.client
        if c is None:
            return False, "not connected to the robot"
        line = str(line).strip()
        if not line:
            return False, "empty command"
        words = line.split()
        word = words[0].upper()
        if self.dev and client != self.dev_owner and client != "server" and self._protected(words):
            return False, "developer mode is active in another browser window"
        try:
            reply = c.command(line)
            self.link_ok = True
        except SunriseError as e:
            msg = str(e)
            if "not reachable" in msg:
                self.link_ok = False
            if "developer mode required" in msg:
                self.dev = False
            return False, msg
        if word == "DEV_LOGIN":
            self.dev = True
            self.dev_owner = client
            self.dev_since = time.time()
        elif word == "DEV_LOGOUT":
            self.dev = False
            self.dev_owner = None
        if word in ("SET", "DEV_LOGIN", "DEV_LOGOUT", "SET_OVERRIDE"):
            threading.Thread(target=self._refresh, daemon=True).start()
        return True, reply

    def commands(self, lines, client="server"):
        """Run several lines, stop at the first error (used to upload programs)."""
        replies = []
        for ln in lines:
            ok, r = self.command(ln, client)
            replies.append(r)
            if not ok:
                return False, replies
        return True, replies

    # ------------------------------------------------------------------
    def _refresh(self):
        c = self.client
        if c is None:
            return
        try:
            kv = parse_kv(c.command("LIST"))
            self.settings = kv
            self.dev = kv.get("dev", "0") == "1"
            if not self.dev:
                self.dev_owner = None
            self.prog = parse_kv(c.command("PROG_STATUS"))
            self.link_ok = True
        except SunriseError as e:
            self.last_error = str(e)
            if "not reachable" in self.last_error:
                self.link_ok = False

    def _poll_loop(self):
        while True:
            time.sleep(0.5 if self.prog.get("running") == "1" else 1.0)
            try:
                if self.client is None:
                    continue
                self._refresh()
                if self.dev and time.time() - self.dev_since > DEV_TIMEOUT_S:
                    self.command("DEV_LOGOUT")
            except Exception as e:  # never let the poll thread (and the dev auto-logout) die
                self.last_error = f"internal: {e}"

    # ------------------------------------------------------------------
    def status(self, client=None):
        c = self.client
        st = c.latest_state if c is not None else None
        state = None
        if st is not None and c.state_connected:
            state = {
                "q": st.q, "tau_ext": st.tau_external, "pose": st.pose_mm_abc, "wrench": st.wrench,
                "mode": st.mode, "ready": st.ready, "motion_active": st.motion_active,
                "override": st.override, "last_error": st.last_error,
                "age": round(time.time() - self.state_rx, 3),
            }
        mine = self.dev and client is not None and client == self.dev_owner
        dev_left = max(0, int(DEV_TIMEOUT_S - (time.time() - self.dev_since))) if mine else 0
        return {
            "server": True, "connected": c is not None, "link_ok": self.link_ok,
            "host": self.host, "cmd_port": self.cmd_port, "state_port": self.state_port,
            "state": state, "settings": self.settings, "prog": self.prog,
            "dev": mine, "dev_other": self.dev and not mine, "dev_left": dev_left, "error": self.last_error,
        }


PENDANT = None


def _host_ok(host_header):
    """Only 'localhost' or a literal IP address may be used in the address bar.
    Blocks DNS rebinding (a foreign web site re-pointing its own name to this PC)."""
    h = (host_header or "").strip()
    if h.startswith("["):                      # [::1]:8080
        h = h[1:].split("]", 1)[0]
    elif h.count(":") == 1:
        h = h.split(":", 1)[0]
    if h.lower() == "localhost":
        return True
    try:
        ipaddress.ip_address(h)
        return True
    except ValueError:
        return False


def _port_ok(v, default):
    try:
        p = int(v if v not in (None, "") else default)
    except (TypeError, ValueError):
        return None
    return p if 30000 <= p <= 30010 else None


class Handler(BaseHTTPRequestHandler):
    server_version = "iiwa-web-pendant/1.0"
    timeout = 15   # seconds per request: slow / stuck clients are dropped

    def log_message(self, fmt, *args):  # keep the console quiet (and never log passwords)
        pass

    def _client(self):
        c = self.headers.get("X-Client", "")
        return c if 8 <= len(c) <= 64 and c.isalnum() else None

    def handle_one_request(self):
        try:
            super().handle_one_request()
        except Exception:  # a broken request must never stop the server
            self.close_connection = True

    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if not _host_ok(self.headers.get("Host")):
            self._send(403, {"ok": False, "reply": "use http://localhost:<port> or the PC's IP address"})
            return
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            with open(os.path.join(WEB_DIR, "index.html"), "rb") as f:
                self._send(200, f.read(), "text/html; charset=utf-8")
        elif path == "/api/status":
            self._send(200, PENDANT.status(self._client()))
        else:
            self._send(404, {"ok": False, "reply": "not found"})

    def do_POST(self):
        # 1. Host check -> no DNS rebinding.  2. Custom headers + JSON body: a foreign web page
        # cannot send this without a CORS preflight, which this server never allows (no CSRF).
        origin = self.headers.get("Origin")
        host = self.headers.get("Host", "")
        if (not _host_ok(host) or self.headers.get("X-Pendant") != "1"
                or "application/json" not in self.headers.get("Content-Type", "")
                or (origin and origin not in ("http://" + host, "https://" + host))):
            self._send(403, {"ok": False, "reply": "forbidden"})
            return
        client = self._client()
        if client is None:
            self._send(403, {"ok": False, "reply": "missing X-Client"})
            return
        try:
            n = int(self.headers.get("Content-Length", "0"))
            if n < 0 or n > MAX_BODY:
                raise ValueError("size")
            req = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            if not isinstance(req, dict):
                raise ValueError("not an object")
        except (ValueError, UnicodeDecodeError):
            self._send(400, {"ok": False, "reply": "bad request"})
            return
        path = self.path.split("?", 1)[0]
        if path == "/api/connect":
            host_ip = str(req.get("host") or PENDANT.host).strip()
            cp, sp = _port_ok(req.get("cmd_port"), PENDANT.cmd_port), _port_ok(req.get("state_port"), PENDANT.state_port)
            try:
                ipaddress.ip_address(host_ip)
            except ValueError:
                self._send(200, {"ok": False, "reply": "robot address must be an IP address, e.g. 172.31.1.147"})
                return
            if cp is None or sp is None:
                self._send(200, {"ok": False, "reply": "ports must be 30000..30010"})
                return
            try:
                v = PENDANT.connect(host_ip, cp, sp)
                self._send(200, {"ok": True, "reply": v})
            except SunriseError as e:
                self._send(200, {"ok": False, "reply": str(e)})
        elif path == "/api/disconnect":
            PENDANT.disconnect()
            self._send(200, {"ok": True, "reply": "disconnected"})
        elif path == "/api/cmd":
            line = req.get("line")
            if not isinstance(line, str):
                self._send(400, {"ok": False, "reply": "line must be a string"})
                return
            ok, r = PENDANT.command(line, client)
            self._send(200, {"ok": ok, "reply": r})
        elif path == "/api/cmds":
            lines = req.get("lines")
            if not isinstance(lines, list) or len(lines) > 600 or not all(isinstance(x, str) for x in lines):
                self._send(400, {"ok": False, "reply": "lines must be a list of strings (max 600)"})
                return
            ok, r = PENDANT.commands(lines, client)
            self._send(200, {"ok": ok, "reply": r})
        else:
            self._send(404, {"ok": False, "reply": "not found"})


def main(argv=None):
    global PENDANT
    p = argparse.ArgumentParser(description="iiwa web teach pendant (simulation + real robot)")
    p.add_argument("--robot", default="172.31.1.147", help="robot KLI IP address")
    p.add_argument("--cmd-port", type=int, default=30001)
    p.add_argument("--state-port", type=int, default=30002)
    p.add_argument("--port", type=int, default=8080, help="web server port")
    p.add_argument("--bind", default="127.0.0.1",
                   help="address to listen on (0.0.0.0 = whole network, only on a closed lab network)")
    p.add_argument("--no-connect", action="store_true", help="do not connect to the robot at start")
    a, _ = p.parse_known_args(argv)  # ignore --ros-args when started by ros2 run

    PENDANT = Pendant(a.robot, a.cmd_port, a.state_port)
    if not a.no_connect:
        try:
            print("robot:", PENDANT.connect())
        except SunriseError as e:
            print(f"{e}\n-> simulation still works; connect later from the page (Real robot button).")
    srv = ThreadingHTTPServer((a.bind, a.port), Handler)
    srv.daemon_threads = True
    host = "localhost" if a.bind in ("127.0.0.1", "0.0.0.0") else a.bind
    print(f"iiwa web pendant: open http://{host}:{a.port}   (Ctrl+C to quit)")
    if a.bind == "0.0.0.0":
        print("WARNING: listening on all networks - anyone who opens the page can move the robot.")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    PENDANT.disconnect()
    srv.server_close()


if __name__ == "__main__":
    main()
