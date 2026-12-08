"""Fake IiwaRos2Server for testing the ROS 2 side without the real robot.

    ros2 run iiwa_ros2_driver mock_robot
    ros2 launch iiwa_ros2_driver iiwa.launch.py robot_ip:=127.0.0.1

Speaks the same TCP protocol (ports 30001/30002). Joints move toward targets
with a simple speed limit; Cartesian pose is NOT computed (stays 0).
"""

import hashlib
import math
import socketserver
import threading
import time

MAX_VEL = [1.71, 1.71, 1.745, 2.269, 2.443, 3.142, 3.142]
LIMITS = [2.967, 2.094, 2.967, 2.094, 2.967, 2.094, 3.054]
# same developer password hash and protected commands as IiwaRos2Server.java
DEV_PASSWORD_SHA256 = "5ea9bba65a6051512021a669366acdf85b79253bec97948d47757ba4fa589b33"
DEV_COMMANDS = {"SET_JOINT_SPEED", "SET_CART_SPEED", "SET_STATE_RATE", "SET_PAYLOAD", "SET_TCP",
                "SET_CONTROL_MODE", "SET_FORCE", "SET_FORCE_CAPS", "SET_FORCE_LIMITS", "SET_FORCE_STOP"}
PROG_SIZES = {"PTP_J": 7, "PTP_C": 6, "LIN": 6, "LIN_REL": 6, "CIRC": 9}


class Mock:
    def __init__(self):
        self.lock = threading.Lock()
        self.q = [0.0, 0.3, 0.0, -1.2, 0.0, 0.8, 0.0]
        self.target = list(self.q)
        self.mode = "idle"
        self.config = {}
        self.program = []
        self.prog = {"running": 0, "step": -1, "loop": 0, "loops": 1, "result": "none", "gen": 0}
        # same keys / defaults as the r2_* process data on the real robot
        self.settings = {
            "joint_vel_rel": 0.2, "joint_acc_rel": 0.2, "cart_vel": 100.0, "cart_acc": 200.0,
            "cart_ori_vel": 0.5, "override": 1.0, "payload_mass": 0.0, "payload_cog_x": 0.0,
            "payload_cog_y": 0.0, "payload_cog_z": 0.0, "payload_jx": 0.0, "payload_jy": 0.0, "payload_jz": 0.0,
            "tcp_x": 0.0, "tcp_y": 0.0, "tcp_z": 0.0, "tcp_a": 0.0, "tcp_b": 0.0, "tcp_c": 0.0,
            "force_stop": 40.0, "force_stop_axis": "all", "force_cap": 150.0, "torque_cap": 40.0,
            "freedrive_type": "impedance", "freedrive_stiffness": 0.0, "freedrive_damping": 0.7,
            "servo_min_time": 0.02, "twist_max_lead": 20.0, "state_rate": 100, "cmd_port": 30001,
            "state_port": 30002,
        }

    @property
    def vel_rel(self):
        return float(self.settings["joint_vel_rel"])

    @property
    def override(self):
        return float(self.settings["override"])

    @property
    def rate(self):
        return int(self.settings["state_rate"])

    def set_setting(self, key, value):
        if key not in self.settings:
            return f"unknown setting '{key}'"
        old = self.settings[key]
        if isinstance(old, str):
            self.settings[key] = value
        elif (key.startswith("payload_") or key.startswith("tcp_")) and self.mode != "idle":
            return f"robot must be idle to change {key} (stop it first)"
        else:
            try:
                self.settings[key] = int(round(float(value))) if isinstance(old, int) else float(value)
            except ValueError:
                return f"invalid number '{value}' for {key}"
        return None

    def list_settings(self):
        return " ".join(f"{k}={v}" for k, v in self.settings.items()) + f" ros_lock=0 mode={self.mode}"

    def step(self, dt):
        with self.lock:
            done = True
            for i in range(7):
                vmax = MAX_VEL[i] * self.vel_rel * self.override
                e = self.target[i] - self.q[i]
                d = max(-vmax * dt, min(vmax * dt, e))
                self.q[i] += d
                if abs(e) > 1e-4:
                    done = False
            if done and self.mode == "motion":
                self.mode = "idle"

    def state(self):
        with self.lock:
            nums = [int(time.time() * 1000)] + self.q + [0.0] * 14 + [0.0] * 12
            return ("S " + " ".join(f"{v:.6f}" if isinstance(v, float) else str(v) for v in nums)
                    + f" {self.mode} 1 {1 if self.mode != 'idle' else 0} {self.override:.3f} none")

    # ---------------- program mode (PTP_J and WAIT are executed, Cartesian steps are skipped) -------------
    def _program_loop(self, steps, loops, gen):
        result = "done"
        loop = 0
        while (loops == 0 or loop < loops) and self.prog["gen"] == gen and self.prog["running"]:
            loop += 1
            self.prog["loop"] = loop
            for i, (typ, vals) in enumerate(steps):
                if self.prog["gen"] != gen or not self.prog["running"]:
                    break
                self.prog["step"] = i
                if typ == "WAIT":
                    end = time.time() + vals[0]
                    while time.time() < end and self.prog["running"] and self.prog["gen"] == gen:
                        time.sleep(0.01)
                elif typ == "PTP_J":
                    with self.lock:
                        self.target = vals[2:9]
                    while self.prog["running"] and self.prog["gen"] == gen and \
                            any(abs(a - b) > 1e-3 for a, b in zip(self.q, self.target)):
                        time.sleep(0.01)
                else:
                    print(f"mock: skipping {typ} step {i + 1} (no kinematics in the mock)")
        with self.lock:
            if self.prog["gen"] == gen:
                if self.prog["running"]:
                    self.prog["result"] = result
                self.prog["running"] = 0
                self.prog["step"] = -1
                if self.mode == "program":
                    self.mode = "idle"

    def _prog_add(self, t):
        if len(t) < 2:
            return "ERR usage: PROG_ADD PTP_J|PTP_C|LIN|LIN_REL|CIRC|WAIT ..."
        typ = t[1].upper()
        try:
            vals = [float(x) for x in t[2:]]
        except ValueError:
            return "ERR invalid number"
        need = 1 if typ == "WAIT" else 2 + PROG_SIZES.get(typ, -100)
        if need < 0:
            return f"ERR unknown step type '{t[1]}'"
        if len(vals) < need:
            return f"ERR expected {need} numbers"
        if typ == "PTP_J" and any(abs(v) > LIMITS[i] for i, v in enumerate(vals[2:9])):
            return "ERR joint out of limits"
        if self.prog["running"]:
            return "ERR program is running (PROG_STOP first)"
        if len(self.program) >= 500:
            return "ERR program too long (max 500 steps)"
        self.program.append((typ, vals[:need]))
        return f"OK {len(self.program)}"

    def handle(self, line, ctx):
        t = line.split()
        c = t[0].upper()
        f = [float(x) for x in t[1:] if _isnum(x)]
        if c in DEV_COMMANDS and not ctx.get("dev"):
            return "ERR developer mode required (DEV_LOGIN password)"
        if c == "DEV_LOGIN":
            if len(t) > 1 and hashlib.sha256(t[1].encode("utf-8")).hexdigest() == DEV_PASSWORD_SHA256:
                ctx["dev"] = True
                return "OK developer mode on"
            time.sleep(1.0)
            return "ERR wrong password"
        if c == "DEV_LOGOUT":
            ctx["dev"] = False
            return "OK developer mode off"
        with self.lock:
            if c == "PING":
                return "OK iiwa_ros2 mock"
            if c in ("STOP", "SERVO_STOP", "FREEDRIVE_STOP", "PROG_STOP"):
                self.target = list(self.q)
                self.mode = "idle"
                if self.prog["running"]:
                    self.prog["running"] = 0
                    self.prog["result"] = "stopped"
                return "OK"
            if c == "PROG_CLEAR":
                if self.prog["running"]:
                    return "ERR program is running (PROG_STOP first)"
                self.program = []
                return "OK"
            if c == "PROG_ADD":
                return self._prog_add(t)
            if c == "PROG_RUN":
                if not self.program:
                    return "ERR program is empty"
                if self.prog["running"]:
                    return "ERR program already running"
                loops = int(round(f[0])) if f else 1
                self.prog.update(running=1, step=0, loop=0, loops=max(0, loops), result="running")
                self.prog["gen"] += 1
                self.mode = "program"
                threading.Thread(target=self._program_loop, args=(list(self.program), max(0, loops), self.prog["gen"]),
                                 daemon=True).start()
                return f"OK {len(self.program)} steps"
            if c == "PROG_STATUS":
                p = self.prog
                return (f"OK running={p['running']} step={p['step'] + 1} steps={len(self.program)} "
                        f"loop={p['loop']} loops={p['loops']} result={p['result']}")
            if c in ("MOVE_JOINT", "SERVO_JOINT"):
                if len(f) != 7:
                    return "ERR expected 7 numbers"
                if any(abs(v) > LIMITS[i] for i, v in enumerate(f)):
                    return "ERR joint out of limits"
                self.target = f
                self.mode = "motion" if c == "MOVE_JOINT" else "servo_joint"
                return "OK"
            if c in ("LIST", "GET_CONFIG"):
                return "OK " + self.list_settings() + f" dev={1 if ctx.get('dev') else 0}"
            if c == "GET":
                k = t[1].lower() if len(t) > 1 else ""
                return f"OK {k}={self.settings[k]}" if k in self.settings else f"ERR unknown setting '{k}'"
            if c == "SET":
                if len(t) < 3:
                    return "ERR usage: SET key value"
                k = t[1].lower()
                if k != "override" and not ctx.get("dev"):
                    return "ERR developer mode required (DEV_LOGIN password)"
                err = self.set_setting(k, t[2])
                return f"ERR {err}" if err else f"OK {k}={self.settings[k]}"
            if c == "SET_JOINT_SPEED":
                self.settings["joint_vel_rel"] = max(0.01, min(1.0, f[0]))
                return "OK joint_vel_rel=%.3f" % self.vel_rel
            if c == "SET_OVERRIDE":
                self.settings["override"] = max(0.01, min(1.0, f[0]))
                return "OK"
            if c == "SET_STATE_RATE":
                self.settings["state_rate"] = int(f[0])
                return "OK"
            if c == "FREEDRIVE_START":
                self.mode = "freedrive"
                return "OK"
            if c == "HOLD":
                self.mode = "hold"
                return "OK"
            if c in ("SET_FORCE", "SET_FORCE_LIMITS"):
                if "cartesian_impedance" not in self.config.get("SET_CONTROL_MODE", ""):
                    return "ERR switch to cartesian_impedance first (SET_CONTROL_MODE cartesian_impedance ...)"
                if self.mode not in ("idle", "hold"):
                    return "ERR robot must be idle or in HOLD (send STOP first)"
                self.config[c] = line
                return "OK " + line
            if c in ("SET_CART_SPEED", "SET_PAYLOAD", "SET_TCP", "SET_CONTROL_MODE", "CLEAR_ERROR",
                     "SET_FORCE_STOP", "SET_FORCE_CAPS"):
                if c in ("SET_PAYLOAD", "SET_TCP", "SET_CONTROL_MODE") and self.mode != "idle":
                    return "ERR robot must be idle (send STOP first)"
                self.config[c] = line
                return "OK " + line
            if c in ("MOVE_CART_PTP", "MOVE_LIN", "MOVE_LIN_REL", "SERVO_TWIST"):
                return "ERR mock robot has no kinematics"
            return f"ERR unknown command '{t[0]}'"


def _isnum(x):
    try:
        return math.isfinite(float(x))   # NaN / inf are not numbers for the robot either
    except ValueError:
        return False


MOCK = Mock()


class CmdHandler(socketserver.StreamRequestHandler):
    def handle(self):
        ctx = {"dev": False}   # developer mode belongs to this connection
        for raw in self.rfile:
            line = raw.decode("ascii", "replace").strip()
            if line:
                try:
                    reply = MOCK.handle(line, ctx)
                except Exception as e:  # like the real robot: answer ERR, keep the connection
                    reply = f"ERR {type(e).__name__}: {e}"
                self.wfile.write((reply + "\n").encode("ascii", "replace"))


class StateHandler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            while True:
                self.wfile.write((MOCK.state() + "\n").encode("ascii"))
                time.sleep(1.0 / max(1, MOCK.rate))
        except OSError:
            pass


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    cmd = Server(("127.0.0.1", 30001), CmdHandler)
    st = Server(("127.0.0.1", 30002), StateHandler)
    for s in (cmd, st):
        threading.Thread(target=s.serve_forever, daemon=True).start()
    print("mock iiwa listening on 30001 (commands) / 30002 (state). Ctrl+C to quit.")
    try:
        while True:
            MOCK.step(0.01)
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    cmd.shutdown()
    st.shutdown()


if __name__ == "__main__":
    main()
