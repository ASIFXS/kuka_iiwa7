"""iiwa Teach Pendant - desktop application (no browser, no web server).

Works like a teach pendant: one window, talks directly to the IiwaRos2Server app on the robot
(TCP 30001/30002 on the KLI network, the same protocol as the ROS 2 driver). Nothing is opened
on this PC for other programs or the internet to connect to.

    python3 pendant_app.py                    # Windows / Ubuntu, Python 3.8+, only the standard library
    ros2 run iiwa_ros2_driver pendant_app     # when installed with colcon

Pages:  3D VIEW (big robot)  |  CONTROLLER (controls + small zoomable 3D preview)  |  BOTH
Modes:  SIMULATION (light blue, blue lamp)  |  REAL ROBOT (light green, green lamp)

The SmartPad E-STOP, enabling switch and KUKA safety configuration (KRF/CRR, collision
detection, T1 250 mm/s) are not changed by this program and always win.
"""

import argparse
import hashlib
import json
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    from . import iiwa_kinematics as K
    from .sunrise_client import SunriseClient, SunriseError
except ImportError:  # started as a plain script
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import iiwa_kinematics as K
    from sunrise_client import SunriseClient, SunriseError

DEV_HASH = "5ea9bba65a6051512021a669366acdf85b79253bec97948d47757ba4fa589b33"
DEV_TIMEOUT_S = 15 * 60

THEMES = {
    "sim": dict(bg="#e7f2fd", panel="#ffffff", accent="#2a86da", accent_d="#1b5fa0", soft="#d6eafc", line="#bcd8f1",
                lamp="#45aaff", text="#16324a", muted="#5a7690", view="#f3f9fe", grid="#d3e5f5", gridc="#9cc4ea",
                banner="SIMULATION  ·  the real robot will NOT move  ·  try everything here first"),
    "real": dict(bg="#f1faf2", panel="#ffffff", accent="#4caf50", accent_d="#2e7d32", soft="#dcf1de", line="#c3e5c6",
                 lamp="#5fd36f", text="#1f3d23", muted="#5f7f63", view="#f7fcf7", grid="#d5ecd7", gridc="#93cf98",
                 banner="REAL ROBOT  ·  motions move the real iiwa  ·  keep the E-STOP in reach"),
}
TYPE_COL = {"PTP_J": "#8e5bd0", "PTP_C": "#8e5bd0", "LIN": "#2e9d48", "CIRC": "#e08a00", "LIN_REL": "#148f8f", "WAIT": "#7d8590"}
ERR = "#c62828"

SETTINGS = [
    ("Speeds", [("joint_vel_rel", "Joint velocity", "0..1", 0.2), ("joint_acc_rel", "Joint acceleration", "0..1", 0.2),
                ("cart_vel", "Cartesian velocity", "mm/s", 100.0), ("cart_acc", "Cartesian acceleration", "mm/s2", 200.0),
                ("cart_ori_vel", "Rotation velocity", "rad/s", 0.5)]),
    ("Force control", [("force_stop", "Force stop threshold (0 = off)", "N", 40.0), ("force_stop_axis", "Force stop axis", "all|x|y|z", "all"),
                       ("force_cap", "Max extra force", "N", 150.0), ("torque_cap", "Max extra torque", "Nm", 40.0)]),
    ("Payload", [("payload_mass", "Mass", "kg", 0.0), ("payload_cog_x", "Centre of mass X", "mm", 0.0),
                 ("payload_cog_y", "Centre of mass Y", "mm", 0.0), ("payload_cog_z", "Centre of mass Z", "mm", 0.0),
                 ("payload_jx", "Inertia Jx", "kgm2", 0.0), ("payload_jy", "Inertia Jy", "kgm2", 0.0), ("payload_jz", "Inertia Jz", "kgm2", 0.0)]),
    ("Tool (TCP from flange)", [("tcp_x", "X", "mm", 0.0), ("tcp_y", "Y", "mm", 0.0), ("tcp_z", "Z", "mm", 0.0),
                                ("tcp_a", "A (rot Z)", "deg", 0.0), ("tcp_b", "B (rot Y)", "deg", 0.0), ("tcp_c", "C (rot X)", "deg", 0.0)]),
    ("Free drive", [("freedrive_type", "Type", "impedance|handguiding", "impedance"), ("freedrive_stiffness", "Stiffness", "Nm/rad", 0.0),
                    ("freedrive_damping", "Damping", "0.1..1", 0.7)]),
    ("Streaming & network", [("servo_min_time", "Servo min trajectory time", "s", 0.02), ("twist_max_lead", "Twist max lead", "mm", 20.0),
                             ("state_rate", "State rate", "Hz", 100), ("cmd_port", "Command port (restart app)", "", 30001),
                             ("state_port", "State port (restart app)", "", 30002)]),
]

HELP = {
    "PTP_J": "PTP (joint angles): every axis moves to the given angle; all axes start and stop together. Fastest, always "
             "possible inside the joint limits - but the tool path is a curve. Use it in free space and as the first step.",
    "PTP_C": "PTP to a pose: the robot calculates joint angles for this tool pose and moves there joint-wise (curved path).",
    "LIN": "LIN: straight line to this pose with constant speed (Cartesian velocity x speed %). Use it near parts. "
           "Fails if the line leaves the workspace or passes a singularity.",
    "CIRC": "CIRC: arc from the current position THROUGH the auxiliary point to the end pose. The three points must not lie "
            "on one line. Orientation changes smoothly to the end orientation.",
    "LIN_REL": "LIN REL: straight line relative to the tool (TCP) frame. Z+ = along the tool axis (tool pointing down: "
               "downwards). Good for approach / retreat.",
    "WAIT": "WAIT: pause, e.g. while a gripper closes.",
}

LESSONS = [
    ("Welcome", "1. Blue = SIMULATION: nothing moves the robot. Try everything.\n"
                "2. Jog tab: move the virtual robot joint by joint or in straight lines.\n"
                "3. Program tab: add steps (PTP, LIN, CIRC ...); each new step stores the current position (teaching).\n"
                "4. Simulate and watch the path. Fix red steps.\n"
                "5. REAL ROBOT (the window turns green): lower the speed to 10-20 %, keep the E-STOP in reach, "
                "simulate again from the real pose, then Run on REAL robot.", None),
    ("Coordinates & TCP", "World frame in the robot base: X forward (red), Y left (green), Z up (blue). The TCP (tool centre "
                          "point) is the programmed point of the tool. Pose = X Y Z (mm) + A B C (deg, rotations about Z, Y, X). "
                          "The iiwa has 7 joints - one more than needed, so the elbow can move while the tool stays still.", None),
    ("PTP - point to point", "All joints move at once and arrive together. Fastest and almost always possible, but the tool "
                             "path is a curve. Use it in free space and as the FIRST step of every program (KUKA: BCO run).",
     "PTP vs LIN (compare the paths)"),
    ("LIN - straight line", "The tool moves on a straight line with constant speed. Use it close to parts. It fails if the "
                            "line leaves the workspace or passes a singularity.", "Square with LIN"),
    ("CIRC - circular arc", "From the current point through an auxiliary point to the end point. The three points must not "
                            "lie on one line. A full circle = two CIRC steps.", "Circle with two CIRC"),
    ("LIN REL - relative move", "Straight line relative to the tool: 'Z +100 mm' moves 100 mm along the tool axis. Perfect for "
                                "approach and retreat in pick & place.", "Pick and place"),
    ("Blending", "Blend 0 = exact stop at the point. Blend > 0 mm = the robot starts the next motion earlier and rounds the "
                 "corner: smoother and faster, but it does not touch the point.", "Square with blending (40 mm)"),
    ("Speed", "Real speed = step speed % x configured speed (Developer tab) x override (slider at the top). In T1 the KUKA "
              "safety limits the tool to 250 mm/s anyway. After Simulate the Program tab shows the cycle time.", None),
    ("Reach & singularities", "The arm reaches about 0.8 m from its shoulder. A singularity is a pose where the arm is "
                              "stretched or two axes line up; a LIN through it would need infinite joint speed, so the robot "
                              "stops with an error. PTP is not affected.", "Out of reach (error demo)"),
    ("Safety on the real robot", "The green window means: the real robot moves. Keep the E-STOP in reach, nobody inside the "
                                 "workspace, in T1 hold the enabling switch. Start with 10-20 % override. The force stop "
                                 "(default 40 N) stops a motion when the tool pushes harder. After a collision the KUKA safety "
                                 "may ask you to move the robot free (KRF / CRR on the SmartPad) - this program never changes "
                                 "those safety functions.", None),
    ("Exercises", "1. Draw a triangle with one PTP and three LIN.\n2. Build a pick & place with LIN REL and WAIT.\n"
                  "3. Draw a circle with two CIRC.\n4. Make the square faster: compare blend 0 and blend 40 mm.\n"
                  "5. Find a point that is too far. What does the simulation say?", None),
]


def mix(c1, c2, f):
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return "#%02x%02x%02x" % tuple(int(a[i] + (b[i] - a[i]) * f) for i in range(3))


def valid_line(line):
    return bool(line) and all(32 <= ord(ch) < 127 for ch in line)


# =====================================================================================================
# robot connection (runs in background threads, the window never freezes)
# =====================================================================================================
class RobotLink(object):
    def __init__(self):
        self.client = None
        self.stop_client = None       # second connection used only for STOP (never waits behind a slow command)
        self.host = "172.31.1.147"
        self.settings, self.prog = {}, {}
        self.dev, self.dev_since = False, 0.0
        self.link_ok, self.error = False, ""
        self.jobs, self.results = queue.Queue(), queue.Queue()
        threading.Thread(target=self._worker, daemon=True).start()
        threading.Thread(target=self._poller, daemon=True).start()

    # -- called from the UI thread
    def connect(self, host, cb):
        self.jobs.put(("connect", host, cb))

    def disconnect(self):
        self.jobs.put(("disconnect", None, None))

    def cmd(self, line, cb=None):
        self.jobs.put(("cmd", line, cb))

    def cmds(self, lines, cb=None):
        self.jobs.put(("cmds", lines, cb))

    def stop(self, cb=None):
        def run():
            ok, msg = False, "not connected"
            for c in (self.stop_client, self.client):
                if c is None:
                    continue
                try:
                    c.command("STOP")
                    ok, msg = True, "STOP sent"
                    break
                except SunriseError as e:
                    msg = str(e)
            self.results.put((cb, ok, msg))
        threading.Thread(target=run, daemon=True).start()

    def state(self):
        c = self.client
        return c.latest_state if (c is not None and c.state_connected) else None

    # -- background
    def _send(self, line):
        c = self.client
        if c is None:
            return False, "not connected to the robot"
        try:
            r = c.command(line)
            self.link_ok = True
        except SunriseError as e:
            if "not reachable" in str(e):
                self.link_ok = False
            if "developer mode required" in str(e):
                self.dev = False
            return False, str(e)
        w = line.split()[0].upper()
        if w == "DEV_LOGIN":
            self.dev, self.dev_since = True, time.time()
        elif w == "DEV_LOGOUT":
            self.dev = False
        return True, r

    def _worker(self):
        while True:
            kind, arg, cb = self.jobs.get()
            try:
                if kind == "connect":
                    self._close()
                    self.host = arg
                    c = SunriseClient(arg, 30001, 30002, timeout=2.0)
                    try:
                        c.connect()
                        v = c.command("PING")
                        self.client, self.stop_client = c, SunriseClient(arg, 30001, 30002, timeout=1.0)
                        self.link_ok, self.error = True, ""
                        self._refresh()
                        self.results.put((cb, True, v))
                    except (OSError, SunriseError) as e:
                        c.close()
                        self.link_ok, self.error = False, "cannot reach robot %s (%s)" % (arg, e)
                        self.results.put((cb, False, self.error))
                elif kind == "disconnect":
                    self._close()
                elif kind == "cmd":
                    ok, r = self._send(arg)
                    self.results.put((cb, ok, r))
                elif kind == "cmds":
                    rep = []
                    ok = True
                    for ln in arg:
                        ok, r = self._send(ln)
                        rep.append(r)
                        if not ok:
                            break
                    self.results.put((cb, ok, rep))
            except Exception as e:  # never let the worker die
                self.results.put((cb, False, "internal error: %s" % e))

    def _close(self):
        for c in (self.client, self.stop_client):
            if c is not None:
                try:
                    if self.dev and c is self.client:
                        c.command("DEV_LOGOUT")
                except SunriseError:
                    pass
                c.close()
        self.client = self.stop_client = None
        self.link_ok, self.dev, self.settings, self.prog = False, False, {}, {}

    def _refresh(self):
        c = self.client
        if c is None:
            return
        try:
            kv = dict(t.split("=", 1) for t in c.command("LIST").split() if "=" in t)
            self.settings = kv
            self.dev = kv.get("dev") == "1"
            self.prog = dict(t.split("=", 1) for t in c.command("PROG_STATUS").split() if "=" in t)
            self.link_ok = True
        except SunriseError as e:
            self.error = str(e)
            if "not reachable" in self.error:
                self.link_ok = False

    def _poller(self):
        while True:
            time.sleep(0.4 if self.prog.get("running") == "1" else 1.0)
            try:
                self._refresh()
                if self.dev and time.time() - self.dev_since > DEV_TIMEOUT_S:
                    self.jobs.put(("cmd", "DEV_LOGOUT", None))
            except Exception:
                pass


class ScrollFrame(ttk.Frame):
    """A frame with a vertical scrollbar (for long tabs)."""

    def __init__(self, master, style_bg):
        ttk.Frame.__init__(self, master)
        self.canvas = tk.Canvas(self, highlightthickness=0, bd=0, bg=style_bg)
        self.vsb = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas, padding=(10, 6))
        self.win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.vsb.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.vsb.pack(side="right", fill="y")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(self.win, width=e.width))
        for w in (self.canvas, self.inner):
            w.bind("<Enter>", lambda e: self._wheel(True))
            w.bind("<Leave>", lambda e: self._wheel(False))

    def _wheel(self, on):
        if on:
            self.canvas.bind_all("<MouseWheel>", lambda e: self.canvas.yview_scroll(int(-e.delta / 120), "units"))
            self.canvas.bind_all("<Button-4>", lambda e: self.canvas.yview_scroll(-2, "units"))
            self.canvas.bind_all("<Button-5>", lambda e: self.canvas.yview_scroll(2, "units"))
        else:
            for s in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                self.canvas.unbind_all(s)


# =====================================================================================================
# the application
# =====================================================================================================
class App(object):
    def __init__(self, root, args):
        self.root, self.args = root, args
        self.link = RobotLink()
        self.mode, self.page = "sim", args.page
        self.sim_q = K.rad(K.HOME_DEG)
        self.sim_set = {k: v for _, items in SETTINGS for k, _, _, v in items}
        self.override = 1.0
        self.prog = K.clean_prog({"name": "Square with LIN", "steps": K.EXAMPLES["Square with LIN"]})
        self.sel, self.version, self.sim_ok = -1, 0, None
        self.plan, self.plan_pts, self.plan_token = None, [], 0
        self.cur_step, self.trail, self.show_trail = -1, [], True
        self.ghost_q, self.ghost_until = None, 0.0
        self.dev_local, self.dev_until = False, 0.0
        self.run = None
        self.cam = dict(yaw=-0.75, pitch=0.38, dist=2900.0, tgt=(250.0, 0.0, 520.0))
        self.drag = None
        self.last_t = time.time()
        self.slow = 0.0
        self.lamp_phase = 0.0
        self.last_prog_result = ""
        self.last_tcp, self.tcp_speed = None, 0.0
        self.th = THEMES["sim"]
        self._load_saved()
        self._build()
        self.apply_theme()
        self.set_page(self.page)
        self.changed()
        self.log("SIMULATION mode - the real robot will not move. Use REAL ROBOT to connect.", "ok")
        root.bind("<Escape>", lambda e: self.stop_all())
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(30, self.tick)

    # ------------------------------------------------------------------ persistence
    def _cfg_path(self):
        return os.path.join(os.path.expanduser("~"), ".iiwa_pendant.json")

    def _load_saved(self):
        try:
            with open(self._cfg_path(), "r") as f:
                d = json.load(f)
            self.prog = K.clean_prog(d.get("prog"))
            if not self.args.page_given:
                self.page = d.get("page", self.page) if d.get("page") in ("view", "ctrl", "both") else self.page
        except Exception:
            pass

    def _save(self):
        try:
            with open(self._cfg_path(), "w") as f:
                json.dump({"prog": self.prog, "page": self.page}, f)
        except Exception:
            pass

    def on_close(self):
        self._save()
        if self.link.client is not None:
            self.link.disconnect()
            time.sleep(0.2)
        self.root.destroy()

    # ------------------------------------------------------------------ helpers
    def robot_state(self):
        return self.link.state() if self.link.client is not None else None

    def connected(self):
        return self.link.client is not None and self.link.link_ok

    def cfg_raw(self):
        s = self.link.settings
        return s if (self.mode == "real" and "cart_vel" in s) else self.sim_set

    def cfg(self):
        raw = self.cfg_raw()
        d = {}
        for k, v in self.sim_set.items():
            try:
                d[k] = float(raw.get(k, v))
            except (TypeError, ValueError):
                d[k] = v
        return K.Cfg(d)

    def cur_q(self):
        if self.mode == "real":
            st = self.robot_state()
            return list(st.q) if st else None
        return list(self.sim_q)

    def start_q(self):
        return self.cur_q() or list(self.sim_q)

    def is_dev(self):
        return self.link.dev if self.mode == "real" else (self.dev_local and time.time() < self.dev_until)

    def settings_sig(self):
        s = self.cfg_raw()
        return ",".join("%.4f" % float(s.get(k, 0)) for k in ("joint_vel_rel", "joint_acc_rel", "cart_vel", "cart_acc",
                                                              "cart_ori_vel", "tcp_x", "tcp_y", "tcp_z", "tcp_a", "tcp_b", "tcp_c"))

    def sim_ok_now(self):
        o, q = self.sim_ok, self.cur_q()
        return bool(o and self.mode == "real" and o["mode"] == "real" and o["version"] == self.version
                    and o["sig"] == self.settings_sig() and q and all(abs(a - b) < 0.02 for a, b in zip(o["q"], q)))

    def log(self, msg, kind=""):
        self.logw.configure(state="normal")
        self.logw.insert("1.0", time.strftime("%H:%M:%S  ") + msg + "\n", kind)
        if int(self.logw.index("end-1c").split(".")[0]) > 200:
            self.logw.delete("200.0", "end")
        self.logw.configure(state="disabled")

    def cmd(self, line, cb=None, quiet=False):
        if not valid_line(line):
            self.log("invalid command text", "err")
            return
        shown = "DEV_LOGIN ******" if line.strip().upper().startswith("DEV_LOGIN") else line

        def done(ok, r):
            if not ok:
                self.log("%s  ->  %s" % (shown, r), "err")
            elif not quiet:
                self.log("%s  ->  OK %s" % (shown, r), "ok")
            if cb:
                cb(ok, r)
        if self.link.client is None:
            self.log("Not connected to the robot", "err")
            return
        self.link.cmd(line, done)

    # ================================================================== UI construction
    def _build(self):
        r = self.root
        r.title("iiwa Teach Pendant")
        r.geometry(self.args.geometry)
        r.minsize(760, 520)
        self.style = ttk.Style(r)
        try:
            self.style.theme_use("clam")
        except tk.TclError:
            pass
        self.f_title = ("Segoe UI", 13, "bold") if sys.platform.startswith("win") else ("DejaVu Sans", 12, "bold")
        self.f_small = ("Segoe UI", 9) if sys.platform.startswith("win") else ("DejaVu Sans", 9)
        self.f_bold = ("Segoe UI", 10, "bold") if sys.platform.startswith("win") else ("DejaVu Sans", 10, "bold")

        # ---------------- header
        self.header = tk.Frame(r, bd=0, highlightthickness=0)
        self.header.pack(side="top", fill="x")
        self.lamp = tk.Canvas(self.header, width=22, height=22, highlightthickness=0, bd=0)
        self.lamp.pack(side="left", padx=(12, 6), pady=8)
        self.lamp_item = self.lamp.create_oval(3, 3, 19, 19, outline="")
        self.title = tk.Label(self.header, text="iiwa Teach Pendant", font=self.f_title)
        self.title.pack(side="left", padx=(0, 14))
        segs = tk.Frame(self.header)
        segs.pack(side="left", padx=4)
        self.b_sim = tk.Button(segs, text="SIMULATION", font=self.f_bold, relief="flat", padx=12, pady=5, command=lambda: self.set_mode("sim"))
        self.b_real = tk.Button(segs, text="REAL ROBOT", font=self.f_bold, relief="flat", padx=12, pady=5, command=self.real_dialog)
        self.b_sim.pack(side="left")
        self.b_real.pack(side="left")
        pages = tk.Frame(self.header)
        pages.pack(side="left", padx=12)
        self.page_btns = {}
        for key, txt in (("view", "3D VIEW"), ("ctrl", "CONTROLLER"), ("both", "BOTH")):
            b = tk.Button(pages, text=txt, font=self.f_small, relief="flat", padx=8, pady=4, command=lambda k=key: self.set_page(k))
            b.pack(side="left")
            self.page_btns[key] = b
        self.conn = tk.Label(self.header, text="robot not connected", font=self.f_small, padx=8, pady=3, cursor="hand2")
        self.conn.pack(side="left", padx=6)
        self.conn.bind("<Button-1>", lambda e: self.real_dialog(only_connect=True))
        self.b_stop = tk.Button(self.header, text="■  STOP", font=("Segoe UI", 12, "bold"), bg="#c62828", fg="white",
                                activebackground="#a31515", activeforeground="white", relief="raised", bd=2, padx=16, pady=6,
                                command=self.stop_all)
        self.b_stop.pack(side="right", padx=10, pady=6)
        ovf = tk.Frame(self.header)
        ovf.pack(side="right", padx=6)
        self.ovr_lbl = tk.Label(ovf, text="Speed override 100%", font=self.f_small)
        self.ovr_lbl.pack(anchor="w")
        self.ovr = ttk.Scale(ovf, from_=5, to=100, length=150, command=self._ovr_move)
        self.ovr.set(100)
        self.ovr.pack()
        self.ovr.bind("<ButtonRelease-1>", lambda e: self._ovr_commit())
        self.header_widgets = [self.header, segs, pages, ovf, self.title, self.ovr_lbl, self.lamp]

        self.banner = tk.Label(r, font=self.f_bold, pady=3)
        self.banner.pack(side="top", fill="x")

        # ---------------- log (bottom)
        self.logw = tk.Text(r, height=5, font=("Consolas", 9), bd=0, highlightthickness=0, state="disabled", wrap="word")
        self.logw.pack(side="bottom", fill="x")
        self.logw.tag_configure("err", foreground=ERR)
        self.logw.tag_configure("warn", foreground="#b26a00")
        self.logw.tag_configure("ok", foreground="#2e7d32")

        # ---------------- body
        self.body = tk.Frame(r)
        self.body.pack(side="top", fill="both", expand=True)
        self.view_frame = tk.Frame(self.body, bd=1, relief="solid")
        tb = tk.Frame(self.view_frame)
        tb.pack(side="top", fill="x")
        self.view_tb = tb
        self.tb_btns = []
        for txt, cmd in (("3D", lambda: self.set_cam("iso")), ("Front", lambda: self.set_cam("front")),
                         ("Side", lambda: self.set_cam("side")), ("Top", lambda: self.set_cam("top")),
                         ("Trail", self.toggle_trail), ("Clear trail", lambda: self.trail.clear()),
                         ("▶ Simulate", self.sim_program)):
            b = tk.Button(tb, text=txt, font=self.f_small, relief="flat", padx=6, pady=1, command=cmd)
            b.pack(side="left", padx=1, pady=2)
            self.tb_btns.append(b)
        self.canvas = tk.Canvas(self.view_frame, highlightthickness=0, bd=0, width=700, height=500, cursor="fleur")
        self.canvas.pack(side="top", fill="both", expand=True)
        self.canvas.bind("<ButtonPress-1>", lambda e: self._press(e, pan=bool(e.state & 0x0001)))
        self.canvas.bind("<ButtonPress-3>", lambda e: self._press(e, pan=True))
        self.canvas.bind("<B1-Motion>", self._motion)
        self.canvas.bind("<B3-Motion>", self._motion)
        self.canvas.bind("<MouseWheel>", lambda e: self._zoom(-e.delta))
        self.canvas.bind("<Button-4>", lambda e: self._zoom(-120))
        self.canvas.bind("<Button-5>", lambda e: self._zoom(120))

        self.ctrl_frame = tk.Frame(self.body)
        self.nb = ttk.Notebook(self.ctrl_frame)
        self.nb.pack(fill="both", expand=True)
        self.tab_jog = ScrollFrame(self.nb, "#ffffff")
        self.tab_prog = ScrollFrame(self.nb, "#ffffff")
        self.tab_learn = ScrollFrame(self.nb, "#ffffff")
        self.tab_dev = ScrollFrame(self.nb, "#ffffff")
        for t, n in ((self.tab_jog, "  Jog  "), (self.tab_prog, "  Program  "), (self.tab_learn, "  Learn  "), (self.tab_dev, "  Developer  ")):
            self.nb.add(t, text=n)
        self._build_jog(self.tab_jog.inner)
        self._build_prog(self.tab_prog.inner)
        self._build_learn(self.tab_learn.inner)
        self._build_dev(self.tab_dev.inner)

    # ------------------------------------------------------------------ jog tab
    def _build_jog(self, f):
        ttk.Label(f, text="WHERE IS THE TOOL?  (TCP in the world frame)", style="H.TLabel").grid(row=0, column=0, columnspan=6, sticky="w", pady=(4, 2))
        self.pose_lbls = []
        for i, n in enumerate(("X mm", "Y mm", "Z mm", "A °", "B °", "C °")):
            box = ttk.Frame(f, style="Soft.TFrame", padding=3)
            box.grid(row=1, column=i, sticky="ew", padx=2)
            ttk.Label(box, text=n, style="SoftSmall.TLabel").pack()
            l = ttk.Label(box, text="-", style="Soft.TLabel")
            l.pack()
            self.pose_lbls.append(l)
        for i in range(6):
            f.columnconfigure(i, weight=1)
        self.info_lbl = ttk.Label(f, text="", style="Muted.TLabel", wraplength=520)
        self.info_lbl.grid(row=2, column=0, columnspan=6, sticky="w", pady=2)

        ttk.Label(f, text="JOINT JOG  (A1...A7, degrees)", style="H.TLabel").grid(row=3, column=0, columnspan=6, sticky="w", pady=(8, 2))
        sf = ttk.Frame(f)
        sf.grid(row=4, column=0, columnspan=6, sticky="w")
        ttk.Label(sf, text="Step").pack(side="left")
        self.jstep = ttk.Combobox(sf, values=("1", "5", "10", "30"), width=4, state="readonly")
        self.jstep.set("5")
        self.jstep.pack(side="left", padx=4)
        ttk.Label(sf, text="° per click · drag a slider for big moves", style="Muted.TLabel").pack(side="left")
        jf = ttk.Frame(f)
        jf.grid(row=5, column=0, columnspan=6, sticky="ew")
        jf.columnconfigure(2, weight=1)
        self.jrows = []
        for i in range(7):
            lbl = ttk.Label(jf, text="A%d" % (i + 1), style="Bold.TLabel", width=4)
            lbl.grid(row=i, column=0, sticky="w")
            ttk.Button(jf, text="−", width=3, command=lambda i=i: self.jog_joint(i, -1)).grid(row=i, column=1, padx=2, pady=1)
            sc = ttk.Scale(jf, from_=-K.LIM_DEG[i], to=K.LIM_DEG[i], command=lambda v, i=i: self._slider_move(i, v))
            sc.grid(row=i, column=2, sticky="ew", padx=2)
            sc.bind("<ButtonPress-1>", lambda e, i=i: self.jrows[i].__setitem__("drag", True))
            sc.bind("<ButtonRelease-1>", lambda e, i=i: self._slider_release(i))
            ttk.Button(jf, text="+", width=3, command=lambda i=i: self.jog_joint(i, 1)).grid(row=i, column=3, padx=2)
            ent = ttk.Entry(jf, width=7)
            ent.grid(row=i, column=4, padx=2)
            ent.bind("<Return>", lambda e, i=i: self._entry_commit(i))
            self.jrows.append({"lbl": lbl, "sc": sc, "ent": ent, "drag": False, "setting": False})

        ttk.Label(f, text="CARTESIAN JOG  (straight line)", style="H.TLabel").grid(row=6, column=0, columnspan=6, sticky="w", pady=(10, 2))
        cf = ttk.Frame(f)
        cf.grid(row=7, column=0, columnspan=6, sticky="w")
        self.cframe = ttk.Combobox(cf, values=("World frame (robot base)", "Tool frame (TCP)"), width=24, state="readonly")
        self.cframe.set("World frame (robot base)")
        self.cframe.pack(side="left")
        self.cstep = ttk.Combobox(cf, values=("1", "10", "50", "100"), width=4, state="readonly")
        self.cstep.set("10")
        self.cstep.pack(side="left", padx=(6, 2))
        ttk.Label(cf, text="mm").pack(side="left")
        self.rstep = ttk.Combobox(cf, values=("1", "5", "15", "45"), width=4, state="readonly")
        self.rstep.set("5")
        self.rstep.pack(side="left", padx=(6, 2))
        ttk.Label(cf, text="°").pack(side="left")
        pad = ttk.Frame(f)
        pad.grid(row=8, column=0, columnspan=6, sticky="ew", pady=4)
        for k, ax in enumerate("XYZABC"):
            for s, sg in enumerate(("−", "+")):
                ttk.Button(pad, text=ax + sg, command=lambda k=k, s=s: self.jog_cart(k, 1 if s else -1)).grid(row=k // 3, column=(k % 3) * 2 + s, sticky="ew", padx=1, pady=1)
        for c in range(6):
            pad.columnconfigure(c, weight=1)
        bf = ttk.Frame(f)
        bf.grid(row=9, column=0, columnspan=6, sticky="w", pady=4)
        ttk.Button(bf, text="Go to home pose", command=self.go_home).pack(side="left", padx=2)
        ttk.Button(bf, text="+ add as PTP", command=lambda: self.add_step("PTP_C")).pack(side="left", padx=2)
        ttk.Button(bf, text="+ add as LIN", command=lambda: self.add_step("LIN")).pack(side="left", padx=2)
        self.real_jog = ttk.Frame(f)
        self.real_jog.grid(row=10, column=0, columnspan=6, sticky="w", pady=(8, 0))
        ttk.Label(self.real_jog, text="REAL ROBOT", style="H.TLabel").pack(anchor="w")
        rb = ttk.Frame(self.real_jog)
        rb.pack(anchor="w")
        self.b_free = ttk.Button(rb, text="Start free drive", command=self.toggle_free)
        self.b_free.pack(side="left", padx=2)
        ttk.Button(rb, text="Hold position", command=lambda: self.cmd("HOLD")).pack(side="left", padx=2)
        ttk.Button(rb, text="Clear error", command=lambda: self.cmd("CLEAR_ERROR")).pack(side="left", padx=2)
        ttk.Label(self.real_jog, text="Free drive: push the robot by hand (needs a correct payload). In T1 keep the enabling switch pressed.",
                  style="Muted.TLabel", wraplength=520).pack(anchor="w")

    # ------------------------------------------------------------------ program tab
    def _build_prog(self, f):
        top = ttk.Frame(f)
        top.pack(fill="x", pady=(4, 2))
        self.pname = ttk.Entry(top)
        self.pname.pack(side="left", fill="x", expand=True)
        self.pname.bind("<FocusOut>", lambda e: self._rename())
        self.pname.bind("<Return>", lambda e: self._rename())
        self.ex = ttk.Combobox(top, values=list(K.EXAMPLES), width=28, state="readonly")
        self.ex.set("Examples...")
        self.ex.pack(side="left", padx=4)
        self.ex.bind("<<ComboboxSelected>>", lambda e: self.load_example(self.ex.get()))
        r2 = ttk.Frame(f)
        r2.pack(fill="x")
        ttk.Button(r2, text="New", command=self.new_prog).pack(side="left", padx=1)
        ttk.Button(r2, text="Open file", command=self.open_prog).pack(side="left", padx=1)
        ttk.Button(r2, text="Save file", command=self.save_prog).pack(side="left", padx=1)
        r3 = ttk.Frame(f)
        r3.pack(fill="x", pady=4)
        ttk.Label(r3, text="Add step:", style="Muted.TLabel").pack(side="left")
        for t, n in (("PTP_J", "PTP joints"), ("PTP_C", "PTP"), ("LIN", "LIN"), ("CIRC", "CIRC"), ("LIN_REL", "LIN REL"), ("WAIT", "WAIT")):
            ttk.Button(r3, text=n, width=len(n) + 1, command=lambda t=t: self.add_step(t)).pack(side="left", padx=1)
        tf = ttk.Frame(f)
        tf.pack(fill="x")
        self.tree = ttk.Treeview(tf, columns=("n", "type", "target", "sp"), show="headings", height=9, selectmode="browse")
        for c, t, w in (("n", "#", 34), ("type", "Type", 70), ("target", "Target / value", 300), ("sp", "Speed · blend", 100)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=w, anchor="w", stretch=(c == "target"))
        ysb = ttk.Scrollbar(tf, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=ysb.set)
        self.tree.pack(side="left", fill="x", expand=True)
        ysb.pack(side="right", fill="y")
        self.tree.bind("<<TreeviewSelect>>", lambda e: self._tree_select())
        self.tree.tag_configure("err", foreground=ERR)
        self.tree.tag_configure("warn", foreground="#b26a00")
        r4 = ttk.Frame(f)
        r4.pack(fill="x", pady=3)
        ttk.Button(r4, text="Teach (touch up)", command=lambda: self.touch_up("main")).pack(side="left", padx=1)
        ttk.Button(r4, text="↑", width=3, command=lambda: self.move_step(-1)).pack(side="left", padx=1)
        ttk.Button(r4, text="↓", width=3, command=lambda: self.move_step(1)).pack(side="left", padx=1)
        ttk.Button(r4, text="Delete", command=self.del_step).pack(side="left", padx=1)
        self.err_lbl = ttk.Label(f, text="", foreground=ERR, wraplength=540)
        self.err_lbl.pack(fill="x")
        self.editor = ttk.LabelFrame(f, text="Step", padding=6)
        self.editor.pack(fill="x", pady=4)
        rb = ttk.Frame(f)
        rb.pack(fill="x", pady=4)
        ttk.Label(rb, text="Loops").pack(side="left")
        self.loops = ttk.Spinbox(rb, from_=0, to=999, width=5)
        self.loops.set("1")
        self.loops.pack(side="left", padx=3)
        self.step_mode = tk.BooleanVar(value=False)
        ttk.Checkbutton(rb, text="step by step", variable=self.step_mode).pack(side="left", padx=4)
        self.b_simrun = ttk.Button(rb, text="▶ Simulate", style="Accent.TButton", command=self.sim_program)
        self.b_simrun.pack(side="left", padx=2)
        self.b_cont = ttk.Button(rb, text="Continue ▸", command=self.continue_sim)
        self.b_realrun = ttk.Button(rb, text="▶ Run on REAL robot", style="Real.TButton", command=self.run_real)
        self.pmsg = ttk.Label(f, text="", wraplength=540)
        self.pmsg.pack(fill="x")

    # ------------------------------------------------------------------ learn tab
    def _build_learn(self, f):
        for title, text, demo in LESSONS:
            lf = ttk.LabelFrame(f, text=title, padding=6)
            lf.pack(fill="x", pady=4)
            ttk.Label(lf, text=text, wraplength=540, justify="left").pack(anchor="w")
            if demo:
                ttk.Button(lf, text="Try it: " + demo, command=lambda d=demo: self.demo(d)).pack(anchor="w", pady=(4, 0))

    # ------------------------------------------------------------------ developer tab
    def _build_dev(self, f):
        self.dev_locked = ttk.LabelFrame(f, text="Developer mode is locked", padding=6)
        self.dev_locked.pack(fill="x", pady=4)
        ttk.Label(self.dev_locked, text="Speeds, accelerations, force control and limits, payload, TCP, free-drive parameters and "
                                        "ports need the developer password. Students can use everything else.",
                  wraplength=540, style="Muted.TLabel").pack(anchor="w")
        pr = ttk.Frame(self.dev_locked)
        pr.pack(anchor="w", pady=4)
        self.pw = ttk.Entry(pr, show="*", width=24)
        self.pw.pack(side="left")
        self.pw.bind("<Return>", lambda e: self.unlock())
        ttk.Button(pr, text="Unlock", style="Accent.TButton", command=self.unlock).pack(side="left", padx=4)
        self.dev_open = ttk.LabelFrame(f, text="Developer mode ON", padding=6)
        self.dev_info = ttk.Label(self.dev_open, text="", wraplength=540, style="Muted.TLabel")
        self.dev_info.pack(anchor="w")
        ttk.Button(self.dev_open, text="Lock", command=self.lock).pack(anchor="w", pady=2)
        self.set_note = ttk.Label(f, text="", style="Muted.TLabel", wraplength=540)
        self.set_note.pack(fill="x")
        self.set_widgets = {}
        for title, items in SETTINGS:
            g = ttk.LabelFrame(f, text=title, padding=6)
            g.pack(fill="x", pady=3)
            g.columnconfigure(0, weight=1)
            for row, (key, label, unit, _) in enumerate(items):
                ttk.Label(g, text=label).grid(row=row, column=0, sticky="w")
                if "|" in unit:
                    w = ttk.Combobox(g, values=unit.split("|"), width=12, state="readonly")
                else:
                    w = ttk.Entry(g, width=12)
                w.grid(row=row, column=1, padx=4, pady=1)
                ttk.Label(g, text="" if "|" in unit else unit, style="Muted.TLabel", width=7).grid(row=row, column=2, sticky="w")
                b = ttk.Button(g, text="Apply", width=7, command=lambda k=key: self.apply_setting(k))
                b.grid(row=row, column=3)
                self.set_widgets[key] = (w, b)
        self.console = ttk.LabelFrame(f, text="Command console (raw protocol, developer + real robot)", padding=6)
        self.con_out = tk.Text(self.console, height=6, font=("Consolas", 9), bg="#1e2430", fg="#cfe3ff", bd=0, state="disabled")
        self.con_out.pack(fill="x")
        cr = ttk.Frame(self.console)
        cr.pack(fill="x", pady=2)
        self.con_in = ttk.Entry(cr)
        self.con_in.pack(side="left", fill="x", expand=True)
        self.con_in.bind("<Return>", lambda e: self.console_send())
        ttk.Button(cr, text="Send", command=self.console_send).pack(side="left", padx=2)
        ttk.Label(f, text="The same settings are on the SmartPad (process data r2_*, password field 'ROS2 dev: Password') and in "
                          "ROS 2 (IIWA_DEV_PASSWORD). KUKA safety (KRF/CRR, collision detection, T1 limits) is never touched.",
                  wraplength=540, style="Muted.TLabel").pack(fill="x", pady=6)

    # ================================================================== theme / pages / mode
    def apply_theme(self):
        th = self.th = THEMES[self.mode]
        s = self.style
        s.configure(".", background=th["panel"], foreground=th["text"])
        s.configure("TFrame", background=th["panel"])
        s.configure("TLabel", background=th["panel"], foreground=th["text"])
        s.configure("H.TLabel", background=th["panel"], foreground=th["accent_d"], font=self.f_bold)
        s.configure("Bold.TLabel", background=th["panel"], foreground=th["text"], font=self.f_bold)
        s.configure("Muted.TLabel", background=th["panel"], foreground=th["muted"], font=self.f_small)
        s.configure("Soft.TFrame", background=th["soft"])
        s.configure("Soft.TLabel", background=th["soft"], foreground=th["text"], font=self.f_bold)
        s.configure("SoftSmall.TLabel", background=th["soft"], foreground=th["muted"], font=self.f_small)
        s.configure("TLabelframe", background=th["panel"], bordercolor=th["line"])
        s.configure("TLabelframe.Label", background=th["panel"], foreground=th["accent_d"], font=self.f_bold)
        s.configure("TButton", background=th["soft"], foreground=th["text"], bordercolor=th["line"], focuscolor=th["soft"])
        s.map("TButton", background=[("active", th["line"])])
        s.configure("Accent.TButton", background=th["accent"], foreground="white", font=self.f_bold)
        s.map("Accent.TButton", background=[("active", th["accent_d"])])
        s.configure("Real.TButton", background="#2e7d32", foreground="white", font=self.f_bold)
        s.map("Real.TButton", background=[("active", "#1b5e20"), ("disabled", "#b9d8bb")], foreground=[("disabled", "#f4fff4")])
        s.configure("TCheckbutton", background=th["panel"], foreground=th["text"])
        s.configure("TNotebook", background=th["bg"], bordercolor=th["line"])
        s.configure("TNotebook.Tab", background=th["soft"], foreground=th["muted"], padding=(10, 4), font=self.f_bold)
        s.map("TNotebook.Tab", background=[("selected", th["panel"])], foreground=[("selected", th["accent_d"])])
        s.configure("Treeview", background="white", fieldbackground="white", foreground=th["text"], rowheight=22)
        s.configure("Treeview.Heading", background=th["soft"], foreground=th["accent_d"], font=self.f_bold)
        s.map("Treeview", background=[("selected", th["accent"])], foreground=[("selected", "white")])
        s.configure("Horizontal.TScale", background=th["panel"], troughcolor=th["soft"])
        for w in self.header_widgets:
            if isinstance(w, tk.Canvas):
                w.configure(bg=th["panel"])
            else:
                w.configure(bg=th["panel"])
                if isinstance(w, tk.Label):
                    w.configure(fg=th["text"])
        self.header.configure(highlightbackground=th["accent"], highlightthickness=2)
        on, off = (th["accent"], "white"), (th["soft"], th["text"])
        for b, active in ((self.b_sim, self.mode == "sim"), (self.b_real, self.mode == "real")):
            b.configure(bg=on[0] if active else off[0], fg=on[1] if active else off[1], activebackground=th["accent_d"], activeforeground="white")
        self.banner.configure(bg=th["soft"], fg=th["accent_d"])
        self.root.configure(bg=th["bg"])
        self.body.configure(bg=th["bg"])
        self.view_frame.configure(bg=th["view"], highlightbackground=th["line"])
        self.view_tb.configure(bg=th["view"])
        for b in self.tb_btns:
            b.configure(bg="white", fg=th["text"], activebackground=th["soft"])
        self.tb_btns[-1].configure(bg=th["accent"], fg="white")
        self.ctrl_frame.configure(bg=th["bg"])
        self.logw.configure(bg="white", fg=th["text"])
        for t in (self.tab_jog, self.tab_prog, self.tab_learn, self.tab_dev):
            t.canvas.configure(bg=th["panel"])
        self.conn.configure(bg=th["soft"], fg=th["text"])
        self._page_buttons()
        self._mode_widgets()

    def _page_buttons(self):
        th = self.th
        for k, b in self.page_btns.items():
            b.configure(bg=th["soft"] if k == self.page else th["panel"], fg=th["accent_d"] if k == self.page else th["muted"],
                        activebackground=th["soft"])

    def set_page(self, p):
        self.page = p
        self.view_frame.pack_forget()
        self.ctrl_frame.pack_forget()
        if p == "view":
            self.canvas.configure(width=700, height=500)
            self.view_frame.pack(side="left", fill="both", expand=True, padx=8, pady=8)
        elif p == "ctrl":
            self.canvas.configure(width=self.args.preview_w, height=self.args.preview_h)
            self.view_frame.pack(side="left", anchor="n", padx=8, pady=8)
            self.ctrl_frame.pack(side="left", fill="both", expand=True, padx=(0, 8), pady=8)
        else:
            self.canvas.configure(width=560, height=500)
            self.ctrl_frame.pack(side="right", fill="y", padx=(0, 8), pady=8)
            self.ctrl_frame.configure(width=560)
            self.view_frame.pack(side="left", fill="both", expand=True, padx=8, pady=8)
        self._page_buttons()
        self._save()

    def _mode_widgets(self):
        real = self.mode == "real"
        if real:
            self.real_jog.grid()
            self.b_realrun.pack(side="left", padx=2)
        else:
            self.real_jog.grid_remove()
            self.b_realrun.pack_forget()

    def set_mode(self, m):
        if m == self.mode:
            return
        st = self.robot_state()
        if m == "sim" and ((self.link.prog.get("running") == "1") or (st is not None and st.mode != "idle")):
            self.log("The real robot is still moving / in %s mode - press STOP first" % (st.mode if st else "program"), "err")
            return
        self.stop_sim(True)
        self.mode = m
        self.sim_ok = None
        if m == "real":
            q = self.cur_q()
            if q:
                self.sim_q = q
            self.log("REAL ROBOT mode - motions now move the real robot", "warn")
        else:
            self.log("SIMULATION mode - the real robot will not move", "ok")
        self.trail = []
        self.apply_theme()
        self.schedule_plan()

    def real_dialog(self, only_connect=False):
        if self.mode == "real" and not only_connect:
            return
        d = tk.Toplevel(self.root)
        d.title("Connect to the robot" if only_connect else "Switch to REAL ROBOT?")
        d.transient(self.root)
        d.grab_set()
        d.configure(bg="white")
        fr = ttk.Frame(d, padding=14)
        fr.pack(fill="both", expand=True)
        ttk.Label(fr, text=d.title(), style="H.TLabel").pack(anchor="w")
        row = ttk.Frame(fr)
        row.pack(anchor="w", pady=6)
        ttk.Label(row, text="Robot IP").pack(side="left")
        host = ttk.Entry(row, width=16)
        host.insert(0, self.link.host)
        host.pack(side="left", padx=4)
        stat = ttk.Label(row, text="", style="Muted.TLabel")
        checks = []

        def upd():
            if not d.winfo_exists():
                return
            ok = self.connected()
            stat.configure(text="connected ✓" if ok else (self.link.error or "not connected"))
            if go is not None:
                go.configure(state="normal" if ok and all(v.get() for v in checks) else "disabled")
            d.after(300, upd)

        def do_connect():
            stat.configure(text="connecting...")
            h = host.get().strip()
            self.link.connect(h, lambda ok, r: self.log(("Connected: " if ok else "") + str(r), "ok" if ok else "err"))

        ttk.Button(row, text="Connect", command=do_connect).pack(side="left")
        stat.pack(side="left", padx=6)
        go = None
        if not only_connect:
            ttk.Label(fr, text="Before the robot moves, confirm:").pack(anchor="w", pady=(6, 2))
            for t in ("The IiwaRos2Server application is running on the SmartPad.", "Nobody is inside the robot workspace.",
                      "I can reach the E-STOP (and hold the enabling switch in T1).",
                      "I tested my program in simulation and will start with a low speed."):
                v = tk.BooleanVar(value=False)
                ttk.Checkbutton(fr, text=t, variable=v).pack(anchor="w")
                checks.append(v)
        bt = ttk.Frame(fr)
        bt.pack(anchor="e", pady=(10, 0))
        ttk.Button(bt, text="Close" if only_connect else "Cancel", command=d.destroy).pack(side="left", padx=4)
        if not only_connect:
            go = ttk.Button(bt, text="Switch to REAL ROBOT", style="Real.TButton", state="disabled",
                            command=lambda: (d.destroy(), self.set_mode("real")))
            go.pack(side="left")
        upd()

    # ================================================================== override / stop
    def _ovr_move(self, v):
        self.override = round(float(v) / 5.0) * 0.05
        self.ovr_lbl.configure(text="Speed override %d%%" % round(self.override * 100))

    def _ovr_commit(self):
        if self.mode == "real" and self.connected():
            self.cmd("SET_OVERRIDE %.2f" % self.override, quiet=True)

    def stop_all(self):
        self.stop_sim()
        self.ghost_q = None
        # always stop the real robot when connected, whatever mode the window is in
        if self.link.client is not None:
            self.link.stop(lambda ok, r: self.log("STOP sent to the robot" if ok else "STOP failed: " + str(r), "warn" if ok else "err"))

    # ================================================================== jog
    def jog_joint(self, i, sgn):
        q = self.cur_q()
        if not q:
            self.log("No robot position available", "err")
            return
        self.set_joint_target(i, q[i] * K.R2D + sgn * float(self.jstep.get()), True)

    def _slider_move(self, i, v):
        r = self.jrows[i]
        if r["setting"] or not r["drag"]:
            return
        self.set_joint_target(i, float(v), False)

    def _slider_release(self, i):
        r = self.jrows[i]
        if not r["drag"]:
            return
        r["drag"] = False
        self.set_joint_target(i, float(r["sc"].get()), True, from_slider=True)

    def _entry_commit(self, i):
        t = self.jrows[i]["ent"].get().strip()
        try:
            v = float(t)
            if not math.isfinite(v):
                raise ValueError
        except ValueError:
            self.log("A%d: enter a number in degrees" % (i + 1), "warn")   # empty never means 0°
            return
        self.set_joint_target(i, v, True)

    def set_joint_target(self, i, vdeg, commit, from_slider=False):
        q = self.cur_q()
        if not q:
            self.log("No robot position available", "err")
            return
        vdeg = K.clamp(vdeg, -K.LIM_DEG[i], K.LIM_DEG[i])
        q[i] = vdeg * K.D2R
        if self.mode == "sim":
            if not commit or from_slider:
                self.stop_sim(True)
                self.sim_q = q
                self.schedule_plan()
                return
            self.start_sim([{"type": "PTP_J", "q": K.deg(q), "speed": 100, "blend": 0}])
            return
        self.ghost_q = q
        if commit:
            self.cmd("MOVE_JOINT " + " ".join("%.5f" % v for v in q))
            self.ghost_q, self.sim_q, self.ghost_until = None, q, time.time() + 1.5

    def jog_cart(self, k, sgn):
        q = self.cur_q()
        if not q:
            self.log("No robot position available", "err")
            return
        tool = self.cframe.get().startswith("Tool")
        d = [0.0] * 6
        d[k] = sgn * (float(self.cstep.get()) if k < 3 else float(self.rstep.get()))
        if self.mode == "real":
            if tool:
                self.cmd("MOVE_LIN_REL " + " ".join("%.5f" % (v if j < 3 else v * K.D2R) for j, v in enumerate(d)))
                return
            st = self.robot_state()
            cur = (tuple(st.pose_mm_abc[:3]), K.abcR(*st.pose_mm_abc[3:6]))
            T = self._world_delta(cur, d)
            self.cmd("MOVE_LIN " + " ".join("%.5f" % v for v in list(T[0]) + list(K.rAbc(T[1]))))
            return
        cur = K.fk(q, self.cfg().tcp)[2]
        T = K.pmul(cur, K.pose_from_arr(d)) if tool else self._world_delta(cur, d)
        self.start_sim([{"type": "LIN", "p": K.pose_to_arr(T), "speed": 100, "blend": 0}],
                       fail_msg="Cannot move there in a straight line (out of reach, joint limit or singularity)")

    @staticmethod
    def _world_delta(cur, d):
        R = cur[1]
        if d[3]:
            R = K.mm(K.Rz(d[3] * K.D2R), R)
        if d[4]:
            R = K.mm(K.Ry(d[4] * K.D2R), R)
        if d[5]:
            R = K.mm(K.Rx(d[5] * K.D2R), R)
        return (K.v_add(cur[0], tuple(d[:3])), R)

    def go_home(self):
        if self.mode == "sim":
            self.start_sim([{"type": "PTP_J", "q": list(K.HOME_DEG), "speed": 50, "blend": 0}])
        else:
            self.cmd("MOVE_JOINT " + " ".join("%.5f" % v for v in K.rad(K.HOME_DEG)))

    def toggle_free(self):
        st = self.robot_state()
        self.cmd("FREEDRIVE_STOP" if (st and st.mode == "freedrive") else "FREEDRIVE_START")

    # ================================================================== program editing
    def changed(self):
        self.version += 1
        self._save()
        self.render_steps()
        self.schedule_plan()

    def _rename(self):
        n = self.pname.get().strip()[:60]
        if n and n != self.prog["name"]:
            self.prog["name"] = n
            self.changed()

    def load_example(self, name):
        if name in K.EXAMPLES:
            self.load_prog({"name": name, "steps": K.EXAMPLES[name]})
            self.log("Example loaded: " + name)
        self.ex.set("Examples...")

    def load_prog(self, p):
        self.prog = K.clean_prog(json.loads(json.dumps(p)))
        self.sel = -1
        self.changed()

    def new_prog(self):
        if self.prog["steps"] and not messagebox.askyesno("New program", "Start a new empty program?"):
            return
        self.load_prog({"name": "my_program", "steps": []})

    def open_prog(self):
        fn = filedialog.askopenfilename(filetypes=[("Program", "*.json")])
        if not fn:
            return
        try:
            with open(fn, "r") as f:
                self.load_prog(json.load(f))
            self.log("Program loaded: " + os.path.basename(fn), "ok")
        except Exception as e:
            self.log("Not a valid program file: %s" % e, "err")

    def save_prog(self):
        fn = filedialog.asksaveasfilename(defaultextension=".json", initialfile=self.prog["name"].replace(" ", "_") + ".json",
                                          filetypes=[("Program", "*.json")])
        if fn:
            with open(fn, "w") as f:
                json.dump(self.prog, f, indent=1)
            self.log("Saved: " + fn, "ok")

    def teach_values(self, typ):
        q = self.cur_q()
        if not q:
            return None
        if typ == "PTP_J":
            return {"q": [round(v, 1) for v in K.deg(q)]}
        return {"p": [round(v, 1) for v in K.pose_to_arr(K.fk(q, self.cfg().tcp)[2])]}

    def add_step(self, typ):
        if typ == "WAIT":
            st = {"type": "WAIT", "t": 1.0}
        elif typ == "LIN_REL":
            st = {"type": "LIN_REL", "p": [0, 0, 50, 0, 0, 0], "speed": 50, "blend": 0}
        else:
            tv = self.teach_values(typ)
            if not tv:
                self.log("No robot position available", "err")
                return
            if typ == "PTP_J":
                st = {"type": "PTP_J", "q": tv["q"], "speed": 50, "blend": 0}
            elif typ == "CIRC":
                st = {"type": "CIRC", "aux": tv["p"][:3], "p": tv["p"], "speed": 100, "blend": 0}
                self.log("CIRC added: jog to the auxiliary point and the end point and press 'Teach aux' / 'Teach end'.", "warn")
            else:
                st = {"type": typ, "p": tv["p"], "speed": 50 if typ == "PTP_C" else 100, "blend": 0}
        at = self.sel + 1 if self.sel >= 0 else len(self.prog["steps"])
        self.prog["steps"].insert(at, st)
        self.sel = at
        self.changed()
        self.nb.select(self.tab_prog)

    def move_step(self, d):
        i, s = self.sel, self.prog["steps"]
        if 0 <= i < len(s) and 0 <= i + d < len(s):
            s[i], s[i + d] = s[i + d], s[i]
            self.sel = i + d
            self.changed()

    def del_step(self):
        if 0 <= self.sel < len(self.prog["steps"]):
            del self.prog["steps"][self.sel]
            self.sel = min(self.sel, len(self.prog["steps"]) - 1)
            self.changed()

    def touch_up(self, which):
        i = self.sel
        if not 0 <= i < len(self.prog["steps"]):
            self.log("Select a step first", "warn")
            return
        st = self.prog["steps"][i]
        if st["type"] in ("WAIT", "LIN_REL"):
            self.log("WAIT / LIN REL have no position to teach", "warn")
            return
        tv = self.teach_values("PTP_J" if st["type"] == "PTP_J" else "PTP_C")
        if not tv:
            self.log("No robot position available", "err")
            return
        if st["type"] == "PTP_J":
            st["q"] = tv["q"]
        elif st["type"] == "CIRC" and which == "aux":
            st["aux"] = tv["p"][:3]
        else:
            st["p"] = tv["p"]
        self.log("Step %d: %s taught" % (i + 1, "auxiliary point" if which == "aux" else "position"), "ok")
        self.changed()

    @staticmethod
    def summary(st):
        f1 = lambda v: ("%.1f" % v).rstrip("0").rstrip(".")  # noqa: E731
        t = st["type"]
        if t == "PTP_J":
            return " / ".join(f1(v) for v in st["q"]) + " °"
        if t in ("PTP_C", "LIN"):
            return "X %s  Y %s  Z %s   A %s B %s C %s" % tuple(f1(v) for v in st["p"])
        if t == "CIRC":
            return "via %s %s %s  ->  X %s Y %s Z %s" % tuple(f1(v) for v in st["aux"] + st["p"][:3])
        if t == "LIN_REL":
            parts = ["%s%+g" % (a, st["p"][i]) for i, a in enumerate("XYZABC") if st["p"][i]]
            return " ".join(parts) + " (tool)"
        return "%g s" % st["t"]

    def render_steps(self):
        self.pname.delete(0, "end")
        self.pname.insert(0, self.prog["name"])
        self.tree.delete(*self.tree.get_children())
        err = (self.plan or {}).get("errors", {})
        warn = (self.plan or {}).get("warn", {})
        real_step = int(self.link.prog.get("step", "0")) - 1 if (self.mode == "real" and self.link.prog.get("running") == "1") else -1
        running = self.cur_step if (self.run and self.run["prog"]) else real_step
        self.tree.tag_configure("run", background=self.th["accent"], foreground="white")
        for i, st in enumerate(self.prog["steps"]):
            sp = "" if st["type"] == "WAIT" else ("%g%%" % st["speed"] + (" · %g mm" % st["blend"] if st.get("blend") else ""))
            tags = ("run",) if i == running else (("err",) if i in err else (("warn",) if i in warn else ()))
            self.tree.insert("", "end", iid=str(i), values=(i + 1, K.TYPE_NAME[st["type"]], self.summary(st), sp), tags=tags)
        if 0 <= self.sel < len(self.prog["steps"]):
            self.tree.selection_set(str(self.sel))
            self.tree.see(str(self.sel))
        msg = ""
        if err:
            i = sorted(err)[0]
            msg = "Step %d: %s" % (i + 1, err[i])
        elif 0 <= self.sel < len(self.prog["steps"]) and self.sel in warn:
            msg = warn[self.sel]
        self.err_lbl.configure(text=msg, foreground=ERR if err else "#b26a00")
        self.render_editor()
        self.update_prog_msg()

    def update_prog_msg(self):
        err = (self.plan or {}).get("errors", {})
        if not self.plan or not self.prog["steps"]:
            t = ""
        elif err:
            t = "✗ Step %d has a problem (red line)." % (sorted(err)[0] + 1)
        else:
            t = "✓ Path OK · %d steps · cycle time ≈ %.1f s at 100%% override" % (len(self.prog["steps"]), self.plan["time"])
            if self.mode == "real":
                t += " · simulated ✓" if self.sim_ok_now() else " · simulate it (in REAL mode) before running on the robot"
        self.pmsg.configure(text=t, foreground=ERR if err else self.th["text"])
        real_running = self.link.prog.get("running") == "1"
        self.b_realrun.configure(text="■ Stop REAL program" if real_running else "▶ Run on REAL robot",
                                 state="normal" if real_running or (self.connected() and self.sim_ok_now() and self.prog["steps"] and not self.run) else "disabled")
        self.b_simrun.configure(text="■ Stop simulation" if (self.run and self.run["prog"]) else "▶ Simulate")
        if self.run and self.run["paused"]:
            self.b_cont.pack(side="left", padx=2, before=self.b_realrun if self.mode == "real" else None)
        else:
            self.b_cont.pack_forget()

    def _tree_select(self):
        s = self.tree.selection()
        if s and int(s[0]) != self.sel:
            self.sel = int(s[0])
            self.render_editor()
            warn = (self.plan or {}).get("warn", {})
            if not (self.plan or {}).get("errors"):
                self.err_lbl.configure(text=warn.get(self.sel, ""), foreground="#b26a00")

    def render_editor(self):
        for w in self.editor.winfo_children():
            w.destroy()
        i = self.sel
        if not 0 <= i < len(self.prog["steps"]):
            self.editor.configure(text="Step")
            ttk.Label(self.editor, text="Select a step to edit it. Units: mm and degrees. Speed % = fraction of the configured speed. "
                                        "Blend = corner rounding in mm (0 = exact stop).", wraplength=520, style="Muted.TLabel").pack(anchor="w")
            return
        st = self.prog["steps"][i]
        self.editor.configure(text="Step %d" % (i + 1))
        top = ttk.Frame(self.editor)
        top.pack(fill="x")
        typ = ttk.Combobox(top, values=list(K.TYPE_NAME.values()), width=9, state="readonly")
        typ.set(K.TYPE_NAME[st["type"]])
        typ.pack(side="left")
        typ.bind("<<ComboboxSelected>>", lambda e: self.convert_step(i, [k for k, v in K.TYPE_NAME.items() if v == typ.get()][0]))
        fields = []

        def field(parent, label, key, idx, val, r, c):
            ttk.Label(parent, text=label, style="Muted.TLabel").grid(row=r, column=c * 2, sticky="e", padx=(6, 2))
            e = ttk.Entry(parent, width=9)
            e.insert(0, ("%.2f" % val).rstrip("0").rstrip("."))
            e.grid(row=r, column=c * 2 + 1, sticky="w", pady=1)
            fields.append((e, key, idx))
            e.bind("<Return>", lambda ev: commit())
            e.bind("<FocusOut>", lambda ev: commit())

        if st["type"] != "WAIT":
            sf = ttk.Frame(top)
            sf.pack(side="left", padx=8)
            field(sf, "Speed %", "speed", None, st["speed"], 0, 0)
            field(sf, "Blend mm", "blend", None, st["blend"], 0, 1)
        g = ttk.Frame(self.editor)
        g.pack(fill="x", pady=4)
        if st["type"] == "PTP_J":
            for j in range(7):
                field(g, "A%d °" % (j + 1), "q", j, st["q"][j], j // 4, j % 4)
        elif st["type"] == "WAIT":
            field(g, "Time s", "t", None, st["t"], 0, 0)
        else:
            r0 = 0
            if st["type"] == "CIRC":
                for j, a in enumerate("XYZ"):
                    field(g, "aux %s" % a, "aux", j, st["aux"][j], 0, j)
                r0 = 1
            for j, a in enumerate(("X", "Y", "Z", "A", "B", "C")):
                lab = ("Δ" if st["type"] == "LIN_REL" else "") + a + (" mm" if j < 3 else " °")
                field(g, lab, "p", j, st["p"][j], r0 + j // 3, j % 3)

        def commit():
            ch = False
            for e, key, idx in fields:
                try:
                    v = float(e.get())
                    if not math.isfinite(v):
                        raise ValueError
                except ValueError:
                    continue
                if key == "speed":
                    v = K.clamp(v, 1, 100)
                elif key == "blend":
                    v = K.clamp(v, 0, 200)
                elif key == "t":
                    v = K.clamp(v, 0, 3600)
                old = st[key][idx] if idx is not None else st[key]
                if abs(old - v) > 1e-9:
                    ch = True
                    if idx is None:
                        st[key] = v
                    else:
                        st[key][idx] = v
            if ch:
                self.changed()

        bf = ttk.Frame(self.editor)
        bf.pack(fill="x")
        if st["type"] == "CIRC":
            ttk.Button(bf, text="Teach aux", command=lambda: self.touch_up("aux")).pack(side="left", padx=1)
            ttk.Button(bf, text="Teach end", command=lambda: self.touch_up("end")).pack(side="left", padx=1)
        elif st["type"] in ("PTP_J", "PTP_C", "LIN"):
            ttk.Button(bf, text="Teach (touch up)", command=lambda: self.touch_up("main")).pack(side="left", padx=1)
        if st["type"] not in ("WAIT", "LIN_REL"):
            ttk.Button(bf, text="Show this point", command=lambda: self.show_point(st)).pack(side="left", padx=1)
        ttk.Label(self.editor, text=HELP[st["type"]], wraplength=520, justify="left").pack(anchor="w", pady=(6, 0))

    def convert_step(self, i, typ):
        old = self.prog["steps"][i]
        tv = self.teach_values("PTP_C") or {"p": [500, 0, 400, 180, 0, 180]}
        pose = list(old["p"]) if ("p" in old and old["type"] != "LIN_REL") else tv["p"]
        sp, bl = old.get("speed", 50), old.get("blend", 0)
        if typ == "WAIT":
            st = {"type": "WAIT", "t": 1.0}
        elif typ == "LIN_REL":
            st = {"type": "LIN_REL", "p": [0, 0, 50, 0, 0, 0], "speed": sp, "blend": bl}
        elif typ == "PTP_J":
            st = {"type": "PTP_J", "q": old.get("q") or (self.teach_values("PTP_J") or {"q": list(K.HOME_DEG)})["q"], "speed": sp, "blend": bl}
        elif typ == "CIRC":
            st = {"type": "CIRC", "aux": old.get("aux") or pose[:3], "p": pose, "speed": sp, "blend": bl}
        else:
            st = {"type": typ, "p": pose, "speed": sp, "blend": bl}
        self.prog["steps"][i] = st
        self.changed()

    def show_point(self, st):
        tgt = {"type": "PTP_J", "q": st["q"], "speed": 100, "blend": 0} if st["type"] == "PTP_J" else {"type": "PTP_C", "p": st["p"], "speed": 100, "blend": 0}
        if self.mode == "real":
            def done(pl):
                if pl["errors"]:
                    self.log(list(pl["errors"].values())[0], "err")
                else:
                    self.ghost_q, self.ghost_until = pl["end"], time.time() + 2.5
            self.plan_async([tgt], self.start_q(), done)
            return
        self.start_sim([tgt])

    def demo(self, name):
        self.load_example(name)
        self.nb.select(self.tab_prog)
        if self.mode == "real":
            self.log("Example loaded. Press Simulate to watch it as a ghost first.", "warn")
            return
        self.root.after(100, self.sim_program)

    # ================================================================== planning + simulation
    def plan_async(self, steps, q0, cb):
        steps = json.loads(json.dumps(steps))
        C = self.cfg()

        def work():
            try:
                pl = K.plan_program(steps, q0, C)
            except Exception as e:
                pl = {"frames": [], "errors": {0: "planner error: %s" % e}, "warn": {}, "targets": {}, "aux": {}, "end": q0, "time": 0}
            self.link.results.put((lambda ok, r: cb(r), True, pl))
        threading.Thread(target=work, daemon=True).start()

    def schedule_plan(self):
        self.plan_token += 1
        tok = self.plan_token
        self.root.after(250, lambda: self._plan_now(tok))

    def _plan_now(self, tok):
        if tok != self.plan_token or (self.run and self.run["prog"]):
            return
        ver = self.version

        def done(pl):
            if tok != self.plan_token or ver != self.version:
                return
            self.plan = pl
            self._plan_pts()
            self.render_steps()
        self.plan_async(self.prog["steps"], self.start_q(), done)

    def _plan_pts(self):
        C = self.cfg()
        F = (self.plan or {}).get("frames", [])
        pts = []
        for i in list(range(0, len(F), 3)) + ([len(F) - 1] if F else []):
            q, s = F[i]
            t = self.prog["steps"][s]["type"] if s < len(self.prog["steps"]) else "LIN"
            pts.append((K.fk(q, C.tcp)[2][0], t))
        self.plan_pts = pts

    def sim_program(self):
        if self.run and self.run["prog"]:
            self.stop_sim()
            return
        if not self.prog["steps"]:
            self.log("The program is empty", "warn")
            return
        try:
            loops = max(0, int(float(self.loops.get())))
        except ValueError:
            loops = 1
        self.start_sim(self.prog["steps"], loops=loops, prog=True)

    def start_sim(self, steps, loops=1, prog=False, fail_msg=None):
        self.stop_sim(True)
        q0 = self.start_q()
        ver = self.version

        def done(pl):
            if prog:
                self.plan = pl
                self._plan_pts()
            if pl["errors"]:
                i = sorted(pl["errors"])[0]
                self.log(fail_msg or (("Step %d: " % (i + 1) if prog else "") + pl["errors"][i]), "err" if not fail_msg else "warn")
                if prog:
                    self.sel = i
                    self.render_steps()
                return
            if not pl["frames"]:
                self.log("Nothing to do - the robot is already there", "warn")
                return
            self.sim_q = list(q0)
            self.run = {"steps": json.loads(json.dumps(steps)), "pl": pl, "t": 0.0, "loops": loops, "loop": 1, "prog": prog,
                        "paused": False, "last": -1, "q0": list(q0), "version": ver}
            if prog:
                self.trail = []
                self.log("Simulation started: %d steps, cycle time ≈ %.1f s" % (len(steps), pl["time"]), "ok")
            self.render_steps()
        self.plan_async(steps, q0, done)

    def stop_sim(self, silent=False):
        if not self.run:
            return
        was = self.run["prog"]
        self.run = None
        self.cur_step = -1
        if self.mode == "real":
            self.ghost_until = time.time() + 1.5
        if was and not silent:
            self.log("Simulation stopped", "warn")
        self.render_steps()
        self.schedule_plan()

    def continue_sim(self):
        if self.run:
            self.run["paused"] = False
            self.update_prog_msg()

    def tick_sim(self, dt):
        R = self.run
        if not R or R["paused"]:
            return
        R["t"] += dt * self.override
        F = R["pl"]["frames"]
        i = int(R["t"] / K.DT)
        if i >= len(F):
            self.sim_q = list(F[-1][0])
            if R["prog"] and (R["loops"] == 0 or R["loop"] < R["loops"]):
                R["loop"] += 1
                R["t"] = 0.0
                return   # same frames again (programs normally end where they start)
            self.run = None
            self.cur_step = -1
            if R["prog"]:
                self.sim_ok = {"version": R["version"], "mode": self.mode, "sig": self.settings_sig(), "q": R["q0"]}
                self.log("Simulation finished OK (cycle time %.1f s)." % R["pl"]["time"] +
                         (" You may now run it on the real robot." if self.mode == "real" else ""), "ok")
            if self.mode == "real":
                self.ghost_until = time.time() + 1.5
            self.render_steps()
            self.schedule_plan()
            return
        q, s = F[i]
        if R["prog"] and self.step_mode.get() and s != R["last"] and R["last"] >= 0:
            R["paused"], R["t"], R["last"], self.cur_step = True, i * K.DT, s, s
            self.log("Paused before step %d (%s) - press Continue" % (s + 1, K.TYPE_NAME[R["steps"][s]["type"]]))
            self.render_steps()
            return
        if R["prog"] and s != self.cur_step:
            self.cur_step = s
            self.render_steps()
        R["last"] = s
        self.sim_q = list(q)
        if self.show_trail and (R["prog"] or self.mode == "sim"):
            p = K.fk(self.sim_q, self.cfg().tcp)[2][0]
            if not self.trail or K.v_norm(K.v_sub(self.trail[-1], p)) > 1.5:
                self.trail.append(p)
                if len(self.trail) > 6000:
                    del self.trail[0]

    # ================================================================== real program run
    def run_real(self):
        if self.link.prog.get("running") == "1":
            self.cmd("PROG_STOP")
            return
        try:
            loops = max(0, int(float(self.loops.get())))
        except ValueError:
            loops = 1
        ov = round(self.override * 100)
        msg = ("Run '%s' on the REAL robot?\n\n%d steps, %s, speed override %d%%.\n\nThe robot first moves from where it "
               "stands to step 1. Keep the E-STOP in reach. STOP / Esc stops the program." %
               (self.prog["name"], len(self.prog["steps"]), "repeat until STOP" if loops == 0 else "%d loop(s)" % loops, ov))
        if ov > 30:
            msg += "\n\nOverride is above 30% - for a first run use 10-20%."
        if not messagebox.askokcancel("Run on the REAL robot", msg, icon="warning"):
            return
        lines = ["PROG_CLEAR"] + [K.prog_line(s) for s in self.prog["steps"]]

        def uploaded(ok, rep):
            if not ok:
                self.log("Upload failed: %s" % (rep[-1] if rep else rep), "err")
                return
            self.cmd("PROG_RUN %d" % loops, cb=lambda ok2, r: ok2 and self.log("Program running on the real robot", "warn"))
            self.last_prog_result = "running"
            self.trail = []
        self.cmd("SET_OVERRIDE %.2f" % self.override, quiet=True)
        self.link.cmds(lines, uploaded)

    # ================================================================== developer
    def unlock(self):
        pw = self.pw.get()
        self.pw.delete(0, "end")
        if not pw or not all(33 <= ord(c) < 127 for c in pw):
            self.log("Wrong developer password", "err")
            return
        if self.connected():
            # connected: the ROBOT checks the password (5 tries / 60 s lockout)
            def done(ok, r):
                if ok:
                    self.dev_local, self.dev_until = True, time.time() + DEV_TIMEOUT_S
                    self.log("Developer mode ON on the robot (15 min)", "ok")
            self.cmd("DEV_LOGIN " + pw, cb=done, quiet=True)
            return
        if hashlib.sha256(pw.encode("ascii")).hexdigest() != DEV_HASH:
            self.root.after(800, lambda: self.log("Wrong developer password", "err"))
            return
        self.dev_local, self.dev_until = True, time.time() + DEV_TIMEOUT_S
        self.log("Developer mode ON for the simulation (15 min)", "ok")

    def lock(self):
        self.dev_local = False
        if self.link.dev:
            self.cmd("DEV_LOGOUT", quiet=True)
        self.log("Developer mode locked")

    def apply_setting(self, key):
        if not self.is_dev():
            self.log("Developer mode required", "err")
            return
        w = self.set_widgets[key][0]
        val = w.get().strip()
        if not val or not all(33 <= ord(c) < 127 for c in val):
            self.log("Invalid value", "err")
            return
        if self.mode == "sim":
            try:
                if not isinstance(self.sim_set[key], str):
                    val = float(val)
                    if not math.isfinite(val):
                        raise ValueError
            except ValueError:
                self.log("Invalid number", "err")
                return
            self.sim_set[key] = val
            self.log("Simulation setting %s = %s" % (key, val), "ok")
            self.schedule_plan()
            return
        self.cmd("SET %s %s" % (key, val), cb=lambda ok, r: self.schedule_plan())

    def console_send(self):
        line = self.con_in.get().strip()
        if not line:
            return
        shown = "DEV_LOGIN ******" if line.upper().startswith("DEV_LOGIN") else line

        def done(ok, r):
            self.con_out.configure(state="normal")
            self.con_out.insert("end", "> %s\n%s %s\n" % (shown, "OK" if ok else "ERR", r))
            self.con_out.see("end")
            self.con_out.configure(state="disabled")
        self.cmd(line, cb=done, quiet=True)
        self.con_in.delete(0, "end")

    def update_dev(self):
        dev = self.is_dev()
        if dev:
            self.dev_locked.pack_forget()
            if not self.dev_open.winfo_ismapped():
                self.dev_open.pack(fill="x", pady=4, before=self.set_note)
            left = max(0, int(DEV_TIMEOUT_S - (time.time() - self.link.dev_since))) if self.mode == "real" else max(0, int(self.dev_until - time.time()))
            where = ("Changes are sent to the robot (SET key value)." if self.mode == "real"
                     else "SIMULATION mode: changes only affect the simulation. Switch to REAL ROBOT to change the robot.")
            self.dev_info.configure(text="Expires in %d:%02d. %s" % (left // 60, left % 60, where))
        else:
            self.dev_open.pack_forget()
            if not self.dev_locked.winfo_ismapped():
                self.dev_locked.pack(fill="x", pady=4, before=self.set_note)
            if self.dev_local and time.time() >= self.dev_until:
                self.dev_local = False
                self.log("Developer mode expired")
        self.set_note.configure(text=("Values read from the robot." if self.mode == "real" and self.connected() else
                                      "Simulation settings (in REAL mode the robot's settings are used)."))
        src = self.cfg_raw()
        foc = self.root.focus_get()
        for key, (w, b) in self.set_widgets.items():
            st = "normal" if dev else "disabled"
            if isinstance(w, ttk.Combobox):
                w.configure(state="readonly" if dev else "disabled")
            else:
                w.configure(state=st)
            b.configure(state=st)
            if w is not foc and key in src:
                v = str(src[key])
                if w.get() != v:
                    if isinstance(w, ttk.Combobox):
                        w.set(v)
                    else:
                        w.configure(state="normal")
                        w.delete(0, "end")
                        w.insert(0, v)
                        w.configure(state=st)
        if dev and self.mode == "real":
            if not self.console.winfo_ismapped():
                self.console.pack(fill="x", pady=4)
        else:
            self.console.pack_forget()

    # ================================================================== 3D view
    def set_cam(self, v):
        self.cam["yaw"], self.cam["pitch"] = {"iso": (-0.75, 0.38), "front": (0.0, 0.05), "side": (-math.pi / 2, 0.05),
                                              "top": (-math.pi / 2, 1.55)}[v]
        self.cam["dist"], self.cam["tgt"] = 2900.0, (250.0, 0.0, 520.0)

    def toggle_trail(self):
        self.show_trail = not self.show_trail
        self.tb_btns[4].configure(text="Trail" if self.show_trail else "Trail (off)")

    def _press(self, e, pan):
        self.drag = (e.x, e.y, pan)

    def _motion(self, e):
        if not self.drag:
            return
        x0, y0, pan = self.drag
        dx, dy = e.x - x0, e.y - y0
        self.drag = (e.x, e.y, pan)
        if pan:
            B = self._basis()
            s = self.cam["dist"] / B[4]
            self.cam["tgt"] = K.v_add(self.cam["tgt"], K.v_add(K.v_scl(B[2], -dx * s), K.v_scl(B[3], dy * s)))
        else:
            self.cam["yaw"] -= dx * 0.008
            self.cam["pitch"] = K.clamp(self.cam["pitch"] + dy * 0.008, -0.2, 1.55)

    def _zoom(self, d):
        self.cam["dist"] = K.clamp(self.cam["dist"] * math.exp(d * 0.001), 700, 9000)

    def _basis(self):
        c = self.cam
        cp = math.cos(c["pitch"])
        eye = K.v_add(c["tgt"], K.v_scl((cp * math.cos(c["yaw"]), cp * math.sin(c["yaw"]), math.sin(c["pitch"])), c["dist"]))
        f = K.v_unit(K.v_sub(c["tgt"], eye))
        r = K.v_unit(K.v_cross(f, (0, 0, 1)))
        u = K.v_cross(r, f)
        W, H = max(50, self.canvas.winfo_width()), max(50, self.canvas.winfo_height())
        return eye, f, r, u, min(W * 1.25, H * 1.45), W, H

    def draw(self):
        cv = self.canvas
        cv.delete("all")
        th = self.th
        B = self._basis()
        eye, f, r, u, fl, W, H = B

        def P(p):
            d = (p[0] - eye[0], p[1] - eye[1], p[2] - eye[2])
            z = d[0] * f[0] + d[1] * f[1] + d[2] * f[2]
            if z < 50:
                return None
            k = fl / z
            return (W / 2 + (d[0] * r[0] + d[1] * r[1] + d[2] * r[2]) * k, H / 2 - (d[0] * u[0] + d[1] * u[1] + d[2] * u[2]) * k, z, k)

        def line(a, b, **kw):
            A, C = P(a), P(b)
            if A and C:
                cv.create_line(A[0], A[1], C[0], C[1], **kw)

        def poly(pts, **kw):
            co = []
            for p in pts:
                A = P(p)
                if A:
                    co += [A[0], A[1]]
            if len(co) >= 4:
                cv.create_line(*co, **kw)

        cv.create_rectangle(0, 0, W, H, fill=th["view"], outline="")
        for x in range(-1000, 1001, 100):
            line((x, -1000, 0), (x, 1000, 0), fill=th["grid"])
            line((-1000, x, 0), (1000, x, 0), fill=th["grid"])
        poly([(820 * math.cos(a / 48.0 * 2 * math.pi), 820 * math.sin(a / 48.0 * 2 * math.pi), 0) for a in range(49)],
             fill=th["gridc"], dash=(5, 4))
        lp = P((580, -580, 0))
        if lp:
            cv.create_text(lp[0] + 4, lp[1], text="reach ≈ 0.8 m", fill=th["gridc"], anchor="w", font=self.f_small)
        for col, v, lab in (("#e53935", (250, 0, 0), "X"), ("#43a047", (0, 250, 0), "Y"), ("#1e88e5", (0, 0, 250), "Z")):
            line((0, 0, 1), v, fill=col, width=3)
            A = P(v)
            if A:
                cv.create_text(A[0] + 6, A[1] - 4, text=lab, fill=col, font=self.f_bold)
        tcp = self.cfg().tcp
        # planned path, coloured by motion type
        pts = self.plan_pts
        i0 = 0
        for i in range(1, len(pts) + 1):
            if i == len(pts) or pts[i][1] != pts[i0][1]:
                t = pts[i0][1]
                poly([p for p, _ in pts[max(0, i0 - 1):i]], fill=TYPE_COL.get(t, "#888"), width=2,
                     dash=(7, 5) if t.startswith("PTP") else None)
                i0 = i
        if self.show_trail and len(self.trail) > 1:
            poly(self.trail, fill=th["accent"], width=3)
        if self.plan:
            for i, p in self.plan.get("targets", {}).items():
                if i >= len(self.prog["steps"]) or self.prog["steps"][i]["type"] == "WAIT":
                    continue
                A = P(p)
                if A:
                    rr = 7 if i == self.sel else 5
                    cv.create_oval(A[0] - rr, A[1] - rr, A[0] + rr, A[1] + rr, fill=th["accent"] if i == self.sel else "#16324a", outline="")
                    cv.create_text(A[0] + 9, A[1] - 7, text="P%d" % (i + 1), anchor="w", font=self.f_small, fill="#16324a")
            for i, p in self.plan.get("aux", {}).items():
                A = P(p)
                if A:
                    cv.create_oval(A[0] - 5, A[1] - 5, A[0] + 5, A[1] + 5, fill="white", outline="#e08a00", width=2)
                    cv.create_text(A[0] + 9, A[1] + 9, text="aux%d" % (i + 1), anchor="w", font=self.f_small, fill="#e08a00")
        # robots
        if self.mode == "sim":
            self._robot(P, self.sim_q, tcp, 0.0)
        else:
            rq = self.cur_q()
            if rq:
                self._robot(P, rq, tcp, 0.0)
            ghost = self.sim_q if self.run else (self.ghost_q or (self.sim_q if time.time() < self.ghost_until else None))
            if ghost:
                self._robot(P, ghost, tcp, 0.62)
            if not rq:
                self._robot(P, self.sim_q, tcp, 0.75)
                cv.create_text(16, H - 40, text="No data from the real robot", anchor="w", fill="#a3241f", font=self.f_bold)
        # HUD + caption
        cv.create_text(10, 8, text=self.hud_text, anchor="nw", fill=th["text"], font=self.f_small)
        if self.caption:
            cid = cv.create_text(W / 2, H - 18, text=self.caption, fill="white", font=self.f_bold)
            bb = cv.bbox(cid)
            if bb:
                rid = cv.create_rectangle(bb[0] - 12, bb[1] - 4, bb[2] + 12, bb[3] + 4, fill=th["accent"], outline="")
                cv.tag_lower(rid, cid)
        if self.page != "ctrl":
            cv.create_text(W - 10, H - 6, anchor="se", fill=th["muted"], font=self.f_small,
                           text="PTP purple · LIN green · CIRC orange · LIN REL teal   drag = rotate · shift/right-drag = move · wheel = zoom")

    def _robot(self, P, q, tcp, fade):
        cv = self.canvas
        bg = self.th["view"]
        col = (lambda c: mix(c, bg, fade)) if fade else (lambda c: c)
        J, fl, t = K.fk(q, tcp)
        pts = [j[0] for j in J]
        prims = []

        def zof(p):
            A = P(p)
            return A[2] if A else 0

        def link(a, b, rad, c):
            prims.append(("c", a, b, rad, c, (zof(a) + zof(b)) / 2))

        def disc(p, rad, c):
            prims.append(("d", p, None, rad, c, zof(p) - 1))
        link((0, 0, 0), pts[0], 115, "#6b7380")
        for (a, b, rr) in ((0, 1, 78), (1, 2, 72), (2, 3, 70), (3, 4, 66), (4, 5, 64), (5, 6, 56)):
            link(pts[a], pts[b], rr, "#e6e9ed")
        link(pts[6], fl[0], 46, "#59606b")
        if K.v_norm(K.v_sub(t[0], fl[0])) > 2:
            link(fl[0], t[0], 14, "#3b4048")
        for i, rr in ((1, 82), (3, 74), (5, 66)):
            disc(pts[i], rr, "#f39c32")
        for i, rr in ((2, 72), (4, 66), (6, 58)):
            disc(pts[i], rr, "#9aa3ad")
        prims.sort(key=lambda x: -x[5])
        for kind, a, b, rr, c, _ in prims:
            if kind == "c":
                A, C = P(a), P(b)
                if not (A and C):
                    continue
                w = max(2.0, rr * (A[3] + C[3]))
                cv.create_line(A[0], A[1], C[0], C[1], width=w, fill=col(mix(c, "#000000", 0.35)), capstyle="round")
                cv.create_line(A[0], A[1], C[0], C[1], width=max(1.0, w * 0.78), fill=col(c), capstyle="round")
                nx, ny = -(C[1] - A[1]), C[0] - A[0]
                nl = math.hypot(nx, ny) or 1.0
                nx, ny = nx / nl, ny / nl
                if ny > 0:
                    nx, ny = -nx, -ny
                o = w * 0.2
                cv.create_line(A[0] + nx * o, A[1] + ny * o, C[0] + nx * o, C[1] + ny * o, width=max(1.0, w * 0.14),
                               fill=col("#ffffff"), capstyle="round")
            else:
                A = P(a)
                if not A:
                    continue
                R = rr * A[3]
                cv.create_oval(A[0] - R, A[1] - R, A[0] + R, A[1] + R, fill=col(mix(c, "#000000", 0.3)), outline="")
                R2 = R * 0.8
                cx, cy = A[0] - R * 0.08, A[1] - R * 0.08
                cv.create_oval(cx - R2, cy - R2, cx + R2, cy + R2, fill=col(c), outline="")
        Rm = t[1]
        for c, ax in (("#e53935", (Rm[0], Rm[3], Rm[6])), ("#43a047", (Rm[1], Rm[4], Rm[7])), ("#1e88e5", (Rm[2], Rm[5], Rm[8]))):
            A, C = P(t[0]), P(K.v_add(t[0], K.v_scl(ax, 90)))
            if A and C:
                cv.create_line(A[0], A[1], C[0], C[1], fill=col(c), width=3)

    # ================================================================== periodic update
    def update_status(self, dt):
        th = self.th
        st = self.robot_state()
        # connection pill (green / red / grey dot)
        if self.link.client is None:
            self.conn.configure(text="○ robot not connected", fg=th["muted"])
        elif not self.link.link_ok or st is None:
            self.conn.configure(text="● robot %s offline" % self.link.host, fg=ERR)
        else:
            self.conn.configure(text="● robot %s · %s" % (self.link.host, st.mode), fg="#2e7d32")
        if self.mode == "real" and not self.connected():
            self.banner.configure(text="REAL ROBOT  ·  NO CONNECTION to the robot  ·  check the IiwaRos2Server app and the network")
        else:
            self.banner.configure(text=th["banner"])
        # HUD text
        q = self.sim_q if (self.mode == "sim" or self.run) else self.cur_q()
        txt = "SIMULATION" if self.mode == "sim" else "REAL ROBOT"
        if self.mode == "real":
            txt += (" · %s%s" % (st.mode, "" if st.ready else " · not ready")) if st else " · no data"
        else:
            txt += (" · paused" if self.run["paused"] else " · moving") if self.run else " · idle"
        if self.run and self.run["prog"]:
            txt += " · loop %d%s" % (self.run["loop"], "/%d" % self.run["loops"] if self.run["loops"] else "")
        pr = self.link.prog
        if self.mode == "real" and pr.get("running") == "1":
            txt += " · program step %s/%s loop %s" % (pr.get("step"), pr.get("steps"), pr.get("loop"))
        if q:
            p = K.fk(q, self.cfg().tcp)[2][0]
            if self.last_tcp and dt > 0:
                self.tcp_speed = self.tcp_speed * 0.8 + 0.2 * K.v_norm(K.v_sub(p, self.last_tcp)) / dt
            self.last_tcp = p
            txt += "\nTCP %.0f / %.0f / %.0f mm · %.0f mm/s" % (p[0], p[1], p[2], self.tcp_speed)
        self.hud_text = txt
        real_step = int(pr.get("step", "0")) - 1 if (self.mode == "real" and pr.get("running") == "1") else -1
        ci = self.cur_step if (self.run and self.run["prog"]) else real_step
        self.caption = ""
        if 0 <= ci < len(self.prog["steps"]):
            s = self.prog["steps"][ci]
            v = round(self.cfg().cv * s.get("speed", 100) / 100.0 * self.override)
            what = {"PTP_J": "PTP - all joints move together, curved path", "PTP_C": "PTP - all joints move together, curved path",
                    "LIN": "LIN - straight line at %d mm/s" % v, "CIRC": "CIRC - arc through the auxiliary point at %d mm/s" % v,
                    "LIN_REL": "LIN REL - straight line relative to the tool at %d mm/s" % v, "WAIT": "WAIT %g s" % s.get("t", 0)}[s["type"]]
            self.caption = ("Ghost preview · " if (self.run and self.mode == "real") else "") + "Step %d/%d · %s" % (ci + 1, len(self.prog["steps"]), what)
        # jog readouts
        cq = self.cur_q()
        for i, rw in enumerate(self.jrows):
            if cq and not rw["drag"]:
                rw["setting"] = True
                rw["sc"].set(cq[i] * K.R2D)
                rw["setting"] = False
                if self.root.focus_get() is not rw["ent"]:
                    rw["ent"].delete(0, "end")
                    rw["ent"].insert(0, "%.1f" % (cq[i] * K.R2D))
            near = bool(cq) and abs(cq[i]) > K.LIM[i] - 10 * K.D2R
            rw["lbl"].configure(foreground=ERR if near else th["text"])
        if self.mode == "real" and st:
            pose = list(st.pose_mm_abc[:3]) + [v * K.R2D for v in st.pose_mm_abc[3:6]]
            F = math.sqrt(sum(v * v for v in st.wrench[:3]))
            self.info_lbl.configure(text="mode %s · force at tool %.1f N · override %d%% · error: %s" % (st.mode, F, round(st.override * 100), st.last_error))
            self.b_free.configure(text="Stop free drive" if st.mode == "freedrive" else "Start free drive")
        else:
            pose = K.pose_to_arr(K.fk(cq, self.cfg().tcp)[2]) if cq else None
            self.info_lbl.configure(text="Simulation: joint limits ±170/120/170/120/170/120/175°, red label = closer than 10° to a limit."
                                    if self.mode == "sim" else "")
        for i, l in enumerate(self.pose_lbls):
            l.configure(text="%.1f" % pose[i] if pose else "-")
        # real program result messages
        res = pr.get("result", "")
        if res and res != self.last_prog_result:
            if self.last_prog_result in ("running", ""):
                if res == "done":
                    self.log("Real program finished", "ok")
                elif res == "force_stop":
                    self.log("Real program stopped: force stop (tool pushed harder than the threshold)", "err")
                elif res == "stopped":
                    self.log("Real program stopped", "warn")
                elif res in ("error", "motion_failed"):
                    self.log("Real program failed: %s (see SmartPad messages)" % res, "err")
            self.last_prog_result = res
            self.render_steps()
        self.update_prog_msg()
        self.update_dev()

    hud_text = ""
    caption = ""

    def tick(self):
        now = time.time()
        dt = min(0.1, now - self.last_t)
        self.last_t = now
        # results from background threads (robot replies, finished plans)
        try:
            while True:
                cb, ok, r = self.link.results.get_nowait()
                if cb:
                    try:
                        cb(ok, r)
                    except Exception as e:
                        self.log("internal: %s" % e, "err")
        except queue.Empty:
            pass
        self.tick_sim(dt)
        # pulsing lamp (blue in simulation, green on the real robot)
        self.lamp_phase += dt
        f = 0.5 + 0.5 * math.cos(self.lamp_phase * math.pi)
        self.lamp.itemconfigure(self.lamp_item, fill=mix(self.th["lamp"], "#ffffff", 0.45 * (1 - f)))
        self.slow += dt
        if self.slow > 0.12:
            self.update_status(self.slow)
            self.slow = 0.0
            if self.mode == "real" and not self.run:
                q = self.cur_q()
                if q and (not hasattr(self, "_lpq") or self._lpq is None or any(abs(a - b) > 0.01 for a, b in zip(q, self._lpq))):
                    self._lpq = q
                    self.schedule_plan()
        try:
            self.draw()
        except tk.TclError:
            pass
        self.root.after(33, self.tick)


def _screenshot(app, path, delay_ms):
    def grab():
        try:
            from PIL import ImageGrab
            r = app.root
            r.update()
            x, y, w, h = r.winfo_rootx(), r.winfo_rooty(), r.winfo_width(), r.winfo_height()
            ImageGrab.grab(bbox=(x, y, x + w, y + h)).save(path)
            print("screenshot:", path)
        except Exception as e:
            print("screenshot failed:", e)
        app.on_close()
    app.root.after(delay_ms, grab)


def main(argv=None):
    p = argparse.ArgumentParser(description="iiwa teach pendant (desktop, simulation + real robot)")
    p.add_argument("--robot", default="172.31.1.147", help="robot KLI IP address (used in the connect dialog)")
    p.add_argument("--page", default=None, choices=("view", "ctrl", "both"), help="start page")
    p.add_argument("--geometry", default="1280x800", help="window size, e.g. 1280x800")
    p.add_argument("--preview-w", type=int, default=380, dest="preview_w")
    p.add_argument("--preview-h", type=int, default=300, dest="preview_h")
    p.add_argument("--screenshot", default=None, help=argparse.SUPPRESS)       # test helper
    p.add_argument("--demo-real", action="store_true", help=argparse.SUPPRESS)  # test helper (theme only)
    p.add_argument("--connect", action="store_true", help="connect to --robot at start")
    a, _ = p.parse_known_args(argv)
    a.page_given = a.page is not None
    a.page = a.page or "both"
    if sys.platform.startswith("win"):
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = tk.Tk()
    app = App(root, a)
    app.link.host = a.robot
    if a.connect:
        app.link.connect(a.robot, lambda ok, r: app.log(("Connected: " if ok else "") + str(r), "ok" if ok else "err"))
    if a.demo_real:
        app.mode = "real"
        app.apply_theme()
    if a.screenshot:
        _screenshot(app, a.screenshot, 2500)
    root.mainloop()


if __name__ == "__main__":
    main()
