"""ROS 2 Jazzy driver for the KUKA LBR iiwa 7 R800 running IiwaRos2Server on Sunrise.OS.

Topics (published)
  /joint_states                     sensor_msgs/JointState
  ~/state                           iiwa_ros2_interfaces/IiwaState
  ~/tcp_pose                        geometry_msgs/PoseStamped
  ~/tcp_wrench                      geometry_msgs/WrenchStamped

Topics (subscribed, streaming / "servo")
  ~/command/joint_position          std_msgs/Float64MultiArray  7 x rad
  ~/command/joint_velocity          std_msgs/Float64MultiArray  7 x rad/s   (like UR speedj)
  ~/command/twist                   geometry_msgs/Twist         m/s, rad/s  (like UR speedl)

Services
  ~/move_joint  ~/move_cartesian  ~/set_speed  ~/set_payload  ~/set_tcp
  ~/set_control_mode  ~/freedrive  ~/stop  ~/clear_error

Action
  /iiwa_arm_controller/follow_joint_trajectory  control_msgs/FollowJointTrajectory (MoveIt)

Settings
  Every robot setting is a ROS parameter AND a SmartPad process data entry ("ROS2 ..." in the
  Process data view). Both stay in sync: change it with `ros2 param set` or on the SmartPad.
    ros2 param set /iiwa_driver joint_velocity_rel 0.5
    ros2 param set /iiwa_driver speed_override 0.3
  ~/robot_settings (std_msgs/String) shows the robot's full settings once per second.
"""

import math
import os
import threading
import time

# ----------------------------------------------------------------------
# ROS parameter (SI units)  <->  robot setting (SmartPad units: mm, deg, N)
# ----------------------------------------------------------------------
SCALAR_MAP = {                       # ros name: (robot key, factor ROS -> robot)
    "joint_velocity_rel": ("joint_vel_rel", 1.0),
    "joint_acceleration_rel": ("joint_acc_rel", 1.0),
    "cartesian_velocity": ("cart_vel", 1000.0),
    "cartesian_acceleration": ("cart_acc", 1000.0),
    "cartesian_rot_velocity": ("cart_ori_vel", 1.0),
    "speed_override": ("override", 1.0),
    "payload_mass": ("payload_mass", 1.0),
    "force_stop_threshold": ("force_stop", 1.0),
    "max_extra_force": ("force_cap", 1.0),
    "max_extra_torque": ("torque_cap", 1.0),
    "freedrive_stiffness": ("freedrive_stiffness", 1.0),
    "freedrive_damping": ("freedrive_damping", 1.0),
    "servo_min_trajectory_time": ("servo_min_time", 1.0),
    "twist_max_lead": ("twist_max_lead", 1000.0),
}
INT_MAP = {"state_rate_hz": "state_rate"}
STRING_MAP = {"force_stop_axis": "force_stop_axis", "freedrive_type": "freedrive_type"}
_DEG = 180.0 / math.pi
ARRAY_MAP = {
    "payload_center_of_mass": [("payload_cog_x", 1000.0), ("payload_cog_y", 1000.0), ("payload_cog_z", 1000.0)],
    "payload_inertia": [("payload_jx", 1.0), ("payload_jy", 1.0), ("payload_jz", 1.0)],
    # tcp = x y z (m) roll pitch yaw (rad)  ->  tcp_x/y/z (mm), tcp_c/b/a (deg; KUKA C=X, B=Y, A=Z)
    "tcp": [("tcp_x", 1000.0), ("tcp_y", 1000.0), ("tcp_z", 1000.0),
            ("tcp_c", _DEG), ("tcp_b", _DEG), ("tcp_a", _DEG)],
}
MAPPED_PARAMS = list(SCALAR_MAP) + list(INT_MAP) + list(STRING_MAP) + list(ARRAY_MAP)


def ros_to_robot(name, value):
    """-> list of (robot_key, text) | error string | None (not a robot setting)."""
    if name in SCALAR_MAP:
        key, f = SCALAR_MAP[name]
        return [(key, repr(float(value) * f))]
    if name in INT_MAP:
        return [(INT_MAP[name], str(int(value)))]
    if name in STRING_MAP:
        v = str(value).strip()
        if not v or not all(33 <= ord(ch) < 127 for ch in v):   # one printable word, no newline tricks
            return f"{name}: invalid value '{value}'"
        return [(STRING_MAP[name], v)]
    if name in ARRAY_MAP:
        spec = ARRAY_MAP[name]
        if len(value) != len(spec):
            return f"{name} needs {len(spec)} values"
        return [(key, repr(float(v) * f)) for (key, f), v in zip(spec, value)]
    return None


def parse_list(text):
    out = {}
    for tok in text.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def robot_to_ros(cfg):
    """Robot LIST dict -> {ros name: value} for every mapped parameter the robot reported."""
    out = {}
    try:
        for name, (key, f) in SCALAR_MAP.items():
            if key in cfg:
                out[name] = float(cfg[key]) / f
        for name, key in INT_MAP.items():
            if key in cfg:
                out[name] = int(float(cfg[key]))
        for name, key in STRING_MAP.items():
            if key in cfg:
                out[name] = cfg[key]
        for name, spec in ARRAY_MAP.items():
            if all(key in cfg for key, _ in spec):
                out[name] = [float(cfg[key]) / f for key, f in spec]
    except ValueError:
        pass
    return out


def same_value(a, b):
    if isinstance(a, (list, tuple)) or isinstance(b, (list, tuple)):
        a, b = list(a), list(b)
        return len(a) == len(b) and all(same_value(x, y) for x, y in zip(a, b))
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return abs(float(a) - float(b)) <= 1e-6 * max(1.0, abs(float(a)))
    return str(a) == str(b)

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, Twist, WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from iiwa_ros2_interfaces.msg import IiwaState
from iiwa_ros2_interfaces.srv import (MoveCartesian, MoveJoint, SetControlMode, SetForce, SetForceLimits,
                                      SetForceStop, SetFreedrive, SetPayload, SetSpeed, SetTcp)

from .sunrise_client import RobotState, SunriseClient, SunriseError, abc_to_quat, quat_to_abc


class IiwaDriver(Node):

    def __init__(self):
        super().__init__("iiwa_driver")
        p = self.declare_parameter
        p("robot_ip", "172.31.1.147")
        p("command_port", 30001)
        p("state_port", 30002)
        p("state_rate_hz", 100)
        p("servo_rate_hz", 50.0)
        p("command_timeout", 0.2)          # s, streaming commands older than this are ignored
        p("base_frame", "iiwa_link_0")
        p("tcp_frame", "iiwa_link_ee")
        p("joint_prefix", "iiwa_")
        # speeds (live)
        p("joint_velocity_rel", 0.2)
        p("joint_acceleration_rel", 0.2)
        p("cartesian_velocity", 0.1)       # m/s
        p("cartesian_acceleration", 0.2)   # m/s^2
        p("cartesian_rot_velocity", 0.5)   # rad/s
        p("speed_override", 1.0)
        # payload (applied at start and on change while idle)
        p("payload_mass", 0.0)                       # kg
        p("payload_center_of_mass", [0.0, 0.0, 0.0])  # m, flange frame
        p("payload_inertia", [0.0, 0.0, 0.0])        # kg m^2
        p("tcp", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])      # x y z (m) roll pitch yaw (rad) from flange
        # caps for ~/set_force (robot hard ceilings: 300 N, 40 Nm)
        p("max_extra_force", 150.0)    # N
        p("max_extra_torque", 40.0)    # Nm
        # force stop for move_joint / move_cartesian: 0 = off (never stops), max 500 N
        p("force_stop_threshold", 40.0)  # N
        p("force_stop_axis", "all")     # all | x | y | z (TCP frame)
        # freedrive defaults (used by ~/freedrive with empty type, and by the SmartPad FREE DRIVE key)
        p("freedrive_type", "impedance")   # impedance | handguiding
        p("freedrive_stiffness", 0.0)      # Nm/rad
        p("freedrive_damping", 0.7)        # 0.1..1
        # streaming tuning
        p("servo_min_trajectory_time", 0.02)  # s (SmartServo)
        p("twist_max_lead", 0.02)             # m, how far the twist target may run ahead of the robot
        # which side wins at start-up: "robot" = keep the values stored on the robot / SmartPad,
        # "ros" = push this node's parameters (YAML) to the robot
        p("settings_source", "robot")
        p("settings_sync_period", 1.0)     # s, robot/SmartPad -> ROS parameter sync
        # developer password: needed to change speeds, force limits, payload, TCP, ports ...
        # (empty = students: motions, freedrive, override, stop only). Not echoed in the log.
        p("developer_password", "")

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        prefix = g("joint_prefix")
        self.joint_names = [f"{prefix}joint_{i}" for i in range(1, 8)]
        self.base_frame = g("base_frame")
        self.tcp_frame = g("tcp_frame")

        self.cb = ReentrantCallbackGroup()
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_state = self.create_publisher(IiwaState, "~/state", 10)
        self.pub_pose = self.create_publisher(PoseStamped, "~/tcp_pose", 10)
        self.pub_wrench = self.create_publisher(WrenchStamped, "~/tcp_wrench", 10)
        self.pub_settings = self.create_publisher(String, "~/robot_settings", 10)
        self._sync_thread = None     # thread id while robot values are copied into parameters
        self._ros_locked = False

        self._state_lock = threading.Lock()
        self._state: RobotState = None
        self._prev_q = None
        self._prev_t = None
        self._qd = [0.0] * 7

        # streaming
        self._stream_lock = threading.Lock()
        self._jv_cmd = None          # (stamp, [7])
        self._jv_target = None       # integrated joint target
        self._twist_cmd = None       # (stamp, [6])
        self._jp_cmd = None          # (stamp, [7])
        self._trajectory_active = False

        self.client = SunriseClient(g("robot_ip"), g("command_port"), g("state_port"))
        # prefer the environment variable: a ROS parameter can be read by anyone on the ROS network
        self._set_dev_password(os.environ.get("IIWA_DEV_PASSWORD") or str(g("developer_password") or ""))
        if g("developer_password"):
            self.get_logger().warn("developer_password is set as a ROS parameter: anyone on this ROS network can read "
                                   "it (ros2 param get). Prefer: export IIWA_DEV_PASSWORD=... before starting.")
        self._connect()

        self.create_subscription(Float64MultiArray, "~/command/joint_position", self._on_joint_position, 10,
                                 callback_group=self.cb)
        self.create_subscription(Float64MultiArray, "~/command/joint_velocity", self._on_joint_velocity, 10,
                                 callback_group=self.cb)
        self.create_subscription(Twist, "~/command/twist", self._on_twist, 10, callback_group=self.cb)

        self.create_service(MoveJoint, "~/move_joint", self._srv_move_joint, callback_group=self.cb)
        self.create_service(MoveCartesian, "~/move_cartesian", self._srv_move_cart, callback_group=self.cb)
        self.create_service(SetSpeed, "~/set_speed", self._srv_set_speed, callback_group=self.cb)
        self.create_service(SetPayload, "~/set_payload", self._srv_set_payload, callback_group=self.cb)
        self.create_service(SetTcp, "~/set_tcp", self._srv_set_tcp, callback_group=self.cb)
        self.create_service(SetControlMode, "~/set_control_mode", self._srv_set_control_mode, callback_group=self.cb)
        self.create_service(SetFreedrive, "~/freedrive", self._srv_freedrive, callback_group=self.cb)
        self.create_service(SetForce, "~/set_force", self._srv_set_force, callback_group=self.cb)
        self.create_service(SetForceLimits, "~/set_force_limits", self._srv_set_force_limits, callback_group=self.cb)
        self.create_service(SetForceStop, "~/set_force_stop", self._srv_set_force_stop, callback_group=self.cb)
        self.create_service(Trigger, "~/hold", self._srv_hold, callback_group=self.cb)
        self.create_service(Trigger, "~/stop", self._srv_stop, callback_group=self.cb)
        self.create_service(Trigger, "~/clear_error", self._srv_clear_error, callback_group=self.cb)

        self._action = ActionServer(
            self, FollowJointTrajectory, "/iiwa_arm_controller/follow_joint_trajectory",
            execute_callback=self._execute_trajectory, goal_callback=self._goal_cb,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.cb)

        self.add_on_set_parameters_callback(self._on_params)
        # own exclusive group: servo ticks must never overlap
        self.create_timer(1.0 / g("servo_rate_hz"), self._servo_tick,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(max(0.2, g("settings_sync_period")), self._sync_from_robot,
                          callback_group=MutuallyExclusiveCallbackGroup())

    # ==================================================================
    # connection
    # ==================================================================
    def _connect(self):
        ip = self.get_parameter("robot_ip").value
        while rclpy.ok():
            try:
                self.client.connect(self._on_state)
                ver = self.client.command("PING")
                self.get_logger().info(f"Connected to {ip}: {ver}")
                self._report_dev_login()
                break
            except (OSError, SunriseError) as e:
                self.get_logger().warn(f"Waiting for robot {ip} (start IiwaRos2Server on the SmartPad): {e}")
                self.client.close()
                time.sleep(2.0)
        source = str(self.get_parameter("settings_source").value).strip().lower()
        if source == "ros":
            # YAML / command line wins: push every mapped parameter to the robot
            bad = []
            for name in MAPPED_PARAMS:
                pairs = ros_to_robot(name, self.get_parameter(name).value)
                if isinstance(pairs, str):
                    bad.append(pairs)
                    continue
                for key, val in pairs or []:
                    ok, msg = self._cmd(f"SET {key} {val}")
                    if not ok:
                        bad.append(f"{key}: {msg}")
            self.get_logger().info("settings_source=ros: parameters pushed to the robot"
                                   + (f" (rejected: {'; '.join(bad)})" if bad else ""))
        else:
            # robot / SmartPad wins: copy its stored values into our parameters
            # (the parameter callback is not registered yet, so nothing is sent back)
            ok, msg = self._cmd("LIST")
            if ok:
                vals = robot_to_ros(parse_list(msg))
                self.set_parameters([Parameter(n, value=v) for n, v in vals.items()])
                self.get_logger().info("settings_source=robot: loaded settings stored on the robot / SmartPad")

    def _set_dev_password(self, pw: str):
        """Developer mode belongs to one TCP connection: log in again after every reconnect."""
        pw = pw.strip()
        if any(not (33 <= ord(ch) < 127) for ch in pw):
            self.get_logger().error("developer_password: only printable ASCII without spaces")
            pw = ""
        self.client.on_connect_lines = [f"DEV_LOGIN {pw}"] if pw else []

    def _report_dev_login(self):
        if not self.client.on_connect_lines:
            self.get_logger().info("developer_password not set: speed / force / payload / TCP changes are "
                                   "refused by the robot (set developer_password to change them)")
            return
        r = self.client.on_connect_replies[0] if self.client.on_connect_replies else ""
        if r.startswith("OK"):
            self.get_logger().info("developer mode ON (protected settings may be changed from ROS)")
        else:
            self.get_logger().error(f"developer login failed: {r or 'no reply'}")

    def _cmd(self, line: str, quiet: bool = False):
        """Returns (ok, message)."""
        try:
            return True, self.client.command(line)
        except SunriseError as e:
            if not quiet:
                hint = (" -> set the ROS parameter developer_password" if "developer mode required" in str(e) else "")
                self.get_logger().warn(f"'{line.split()[0]}' rejected: {e}{hint}", throttle_duration_sec=1.0)
            return False, str(e)

    def _sync_from_robot(self):
        """Robot / SmartPad -> ROS parameters (pendant edits show up in `ros2 param get`)."""
        ok, msg = self._cmd("LIST", quiet=True)
        if not ok:
            return
        self.pub_settings.publish(String(data=msg))
        cfg = parse_list(msg)
        locked = cfg.get("ros_lock") == "1"
        if locked != self._ros_locked:
            self._ros_locked = locked
            if locked:
                self.get_logger().warn("ROS commands LOCKED on the SmartPad (only state / stop allowed)")
            else:
                self.get_logger().info("ROS commands unlocked on the SmartPad")
        updates = [Parameter(n, value=v) for n, v in robot_to_ros(cfg).items()
                   if not same_value(self.get_parameter(n).value, v)]
        if not updates:
            return
        self._sync_thread = threading.get_ident()
        try:
            self.set_parameters(updates)
        finally:
            self._sync_thread = None
        self.get_logger().info("from robot/SmartPad: " + ", ".join(
            f"{u.name}={u.value}" for u in updates))

    # ==================================================================
    # state
    # ==================================================================
    def _on_state(self, s: RobotState):
        t = s.stamp_ms / 1000.0
        with self._state_lock:
            if self._prev_q is not None and t > self._prev_t:
                dt = t - self._prev_t
                for i in range(7):
                    v = (s.q[i] - self._prev_q[i]) / dt
                    self._qd[i] = 0.7 * self._qd[i] + 0.3 * v   # light low-pass
            self._prev_q, self._prev_t = list(s.q), t
            self._state = s
            qd = list(self._qd)

        now = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = now
        js.name = self.joint_names
        js.position = list(s.q)
        js.velocity = qd
        js.effort = list(s.tau_measured)
        self.pub_js.publish(js)

        x, y, z, a, b, c = s.pose_mm_abc
        ps = PoseStamped()
        ps.header.stamp = now
        ps.header.frame_id = self.base_frame
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x / 1000.0, y / 1000.0, z / 1000.0
        q = abc_to_quat(a, b, c)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        self.pub_pose.publish(ps)

        ws = WrenchStamped()
        ws.header.stamp = now
        ws.header.frame_id = self.tcp_frame
        (ws.wrench.force.x, ws.wrench.force.y, ws.wrench.force.z,
         ws.wrench.torque.x, ws.wrench.torque.y, ws.wrench.torque.z) = s.wrench
        self.pub_wrench.publish(ws)

        st = IiwaState()
        st.header = ps.header
        st.joint_position = list(s.q)
        st.joint_velocity = qd
        st.joint_torque_measured = list(s.tau_measured)
        st.joint_torque_external = list(s.tau_external)
        st.tcp_pose = ps.pose
        st.tcp_wrench = ws.wrench
        st.mode = s.mode
        st.ready_to_move = s.ready
        st.motion_active = s.motion_active
        st.speed_override = s.override
        st.last_error = s.last_error
        self.pub_state.publish(st)

    def _get_state(self) -> RobotState:
        with self._state_lock:
            return self._state

    def _wait_motion_done(self, timeout: float = 120.0):
        t0 = time.time()
        time.sleep(0.15)  # let the state stream report the new motion
        while time.time() - t0 < timeout and rclpy.ok():
            s = self._get_state()
            if s is not None and s.mode != "motion":
                if s.last_error == "force_stop":
                    return True, "stopped by force condition (contact)"
                return s.last_error == "none", f"finished (error: {s.last_error})"
            time.sleep(0.02)
        return False, "timeout waiting for motion to finish"

    # ==================================================================
    # parameters
    # ==================================================================
    def _on_params(self, params):
        """ROS parameter change -> robot (SET key value). Rejected if the robot refuses it."""
        if threading.get_ident() == self._sync_thread:
            return SetParametersResult(successful=True)   # value came from the robot itself
        errors = []
        for p in params:
            if p.name == "developer_password":
                self._set_dev_password(str(p.value or ""))
                if self.client.on_connect_lines:
                    ok, msg = self._cmd(self.client.on_connect_lines[0], quiet=True)
                    if not ok:
                        errors.append(f"developer login failed: {msg}")
                    else:
                        self.get_logger().info("developer mode ON")
                else:
                    self._cmd("DEV_LOGOUT", quiet=True)
                    self.get_logger().info("developer mode OFF")
                continue
            pairs = ros_to_robot(p.name, p.value)
            if pairs is None:
                continue                                   # not a robot setting (e.g. robot_ip)
            if isinstance(pairs, str):
                errors.append(pairs)
                continue
            for key, val in pairs:
                ok, msg = self._cmd(f"SET {key} {val}")
                if not ok:
                    errors.append(f"{p.name}: {msg}")
                    break
        if errors:
            return SetParametersResult(successful=False, reason="; ".join(errors))
        return SetParametersResult(successful=True)

    # ==================================================================
    # streaming
    # ==================================================================
    def _on_joint_position(self, msg: Float64MultiArray):
        if len(msg.data) != 7:
            self.get_logger().warn("joint_position command needs 7 values", throttle_duration_sec=2.0)
            return
        with self._stream_lock:
            self._jp_cmd = (time.time(), list(msg.data))
            self._jv_cmd = self._twist_cmd = None

    def _on_joint_velocity(self, msg: Float64MultiArray):
        if len(msg.data) != 7:
            self.get_logger().warn("joint_velocity command needs 7 values", throttle_duration_sec=2.0)
            return
        with self._stream_lock:
            self._jv_cmd = (time.time(), list(msg.data))
            self._jp_cmd = self._twist_cmd = None

    def _on_twist(self, msg: Twist):
        with self._stream_lock:
            self._twist_cmd = (time.time(), [msg.linear.x, msg.linear.y, msg.linear.z,
                                             msg.angular.x, msg.angular.y, msg.angular.z])
            self._jp_cmd = self._jv_cmd = None

    def _servo_tick(self):
        if self._trajectory_active:
            return
        dt = 1.0 / self.get_parameter("servo_rate_hz").value
        timeout = self.get_parameter("command_timeout").value
        now = time.time()
        with self._stream_lock:
            jp, jv, tw = self._jp_cmd, self._jv_cmd, self._twist_cmd
            if jp and now - jp[0] > timeout:
                self._jp_cmd = jp = None
            if jv and now - jv[0] > timeout:
                self._jv_cmd = jv = None
            if tw and now - tw[0] > timeout:
                # stale: stop integrating; the robot settles on the last target (< 1 servo step ahead)
                self._twist_cmd = tw = None
            if jv is None:
                self._jv_target = None

        if jp:
            self._cmd("SERVO_JOINT " + " ".join(f"{v:.6f}" for v in jp[1]))
        elif jv:
            if self._jv_target is None:
                s = self._get_state()
                if s is None:
                    return
                self._jv_target = list(s.q)
            self._jv_target = [q + v * dt for q, v in zip(self._jv_target, jv[1])]
            # keep the integrated target close to the real robot (no wind-up)
            s = self._get_state()
            if s is not None:
                self._jv_target = [min(max(t, q - 0.1), q + 0.1) for t, q in zip(self._jv_target, s.q)]
            self._cmd("SERVO_JOINT " + " ".join(f"{v:.6f}" for v in self._jv_target))
        elif tw:
            v = tw[1]
            self._cmd(f"SERVO_TWIST {v[0] * 1000.0:.3f} {v[1] * 1000.0:.3f} {v[2] * 1000.0:.3f} "
                      f"{v[3]:.5f} {v[4]:.5f} {v[5]:.5f} {dt:.4f}")

    # ==================================================================
    # services
    # ==================================================================
    def _srv_move_joint(self, req, res):
        if len(req.positions) != 7:
            res.success, res.message = False, "need 7 joint positions"
            return res
        res.success, res.message = self._cmd("MOVE_JOINT " + " ".join(f"{v:.6f}" for v in req.positions))
        if res.success and req.wait:
            res.success, res.message = self._wait_motion_done()
        return res

    def _srv_move_cart(self, req, res):
        p, o = req.pose.position, req.pose.orientation
        a, b, c = quat_to_abc(o.x, o.y, o.z, o.w) if (o.x or o.y or o.z or o.w) else (0.0, 0.0, 0.0)
        xyz = f"{p.x * 1000.0:.3f} {p.y * 1000.0:.3f} {p.z * 1000.0:.3f} {a:.6f} {b:.6f} {c:.6f}"
        if req.relative:
            cmd = "MOVE_LIN_REL " + xyz
        else:
            cmd = ("MOVE_LIN " if req.linear else "MOVE_CART_PTP ") + xyz
        res.success, res.message = self._cmd(cmd)
        if res.success and req.wait:
            res.success, res.message = self._wait_motion_done()
        return res

    def _srv_set_speed(self, req, res):
        mapping = {"joint_velocity_rel": req.joint_velocity_rel,
                   "joint_acceleration_rel": req.joint_acceleration_rel,
                   "cartesian_velocity": req.cartesian_velocity,
                   "cartesian_acceleration": req.cartesian_acceleration,
                   "cartesian_rot_velocity": req.cartesian_rot_velocity,
                   "speed_override": req.speed_override}
        # 0 or negative = leave unchanged (unset request fields are 0)
        params = [Parameter(k, value=float(v)) for k, v in mapping.items() if v > 0.0]
        if not params:
            res.success, res.message = True, "nothing to change"
            return res
        results = self.set_parameters(params)  # goes through _on_params -> robot
        bad = [r.reason for r in results if not r.successful]
        res.success = not bad
        res.message = "; ".join(bad) if bad else self._cmd("GET_CONFIG")[1]
        return res

    def _srv_set_payload(self, req, res):
        com = [req.center_of_mass.x, req.center_of_mass.y, req.center_of_mass.z]
        inertia = [req.inertia.x, req.inertia.y, req.inertia.z]
        results = self.set_parameters([
            Parameter("payload_mass", value=float(req.mass)),
            Parameter("payload_center_of_mass", value=[float(v) for v in com]),
            Parameter("payload_inertia", value=[float(v) for v in inertia])])
        bad = [r.reason for r in results if not r.successful]
        res.success = not bad
        res.message = "; ".join(bad) if bad else self._cmd("GET_CONFIG")[1]
        return res

    def _srv_set_tcp(self, req, res):
        p, o = req.tcp.position, req.tcp.orientation
        a, b, c = quat_to_abc(o.x, o.y, o.z, o.w) if (o.x or o.y or o.z or o.w) else (0.0, 0.0, 0.0)
        results = self.set_parameters([Parameter("tcp", value=[p.x, p.y, p.z, c, b, a])])
        bad = [r.reason for r in results if not r.successful]
        res.success = not bad
        res.message = "; ".join(bad) if bad else self._cmd("GET_CONFIG")[1]
        return res

    def _srv_set_control_mode(self, req, res):
        m = req.mode.strip().lower()
        if m == "position":
            cmd = "SET_CONTROL_MODE position"
        elif m == "joint_impedance":
            k = list(req.joint_stiffness) or [500.0] * 7
            if len(k) == 1:
                k = k * 7
            if len(k) != 7:
                res.success, res.message = False, "joint_stiffness needs 1 or 7 values"
                return res
            d = req.joint_damping if req.joint_damping > 0 else 0.7
            cmd = "SET_CONTROL_MODE joint_impedance " + " ".join(str(v) for v in k) + f" {d}"
        elif m == "cartesian_impedance":
            k = list(req.cartesian_stiffness) or [2000.0, 2000.0, 2000.0, 200.0]
            if len(k) != 4:
                res.success, res.message = False, "cartesian_stiffness needs 4 values [x y z rot]"
                return res
            d = req.cartesian_damping if req.cartesian_damping > 0 else 0.7
            cmd = "SET_CONTROL_MODE cartesian_impedance " + " ".join(str(v) for v in k) + f" {d}"
        else:
            res.success, res.message = False, "mode must be position | joint_impedance | cartesian_impedance"
            return res
        res.success, res.message = self._cmd(cmd)
        return res

    def _srv_freedrive(self, req, res):
        if req.enable:
            kind = (req.type or "").strip().lower()
            if kind not in ("", "impedance", "handguiding"):
                res.success, res.message = False, "type must be '' (settings), 'impedance' or 'handguiding'"
                return res
            if not kind:
                # empty type: use the settings (freedrive_type / _stiffness / _damping, same as the SmartPad key)
                cmd = "FREEDRIVE_START"
            else:
                cmd = f"FREEDRIVE_START {kind}"
                if kind == "impedance":
                    cmd += f" {max(0.0, req.stiffness)}"
            res.success, res.message = self._cmd(cmd)
        else:
            res.success, res.message = self._cmd("FREEDRIVE_STOP")
        return res

    # ---------------- force control ----------------
    def _srv_set_force(self, req, res):
        f, t = req.wrench.force, req.wrench.torque
        res.success, res.message = self._cmd(
            f"SET_FORCE {f.x:.3f} {f.y:.3f} {f.z:.3f} {t.x:.4f} {t.y:.4f} {t.z:.4f}")
        return res

    def _srv_set_force_limits(self, req, res):
        d = req.max_path_deviation
        res.success, res.message = self._cmd(
            f"SET_FORCE_LIMITS {max(0.0, req.max_control_force):.3f} {1 if req.stop_at_max_control_force else 0} "
            f"{max(0.0, d.x) * 1000.0:.2f} {max(0.0, d.y) * 1000.0:.2f} {max(0.0, d.z) * 1000.0:.2f}")
        return res

    def _srv_set_force_stop(self, req, res):
        # goes through the parameters so `ros2 param get` always shows the active value
        results = self.set_parameters([
            Parameter("force_stop_threshold", value=max(0.0, float(req.threshold))),
            Parameter("force_stop_axis", value=(req.axis or "all").strip().lower())])
        bad = [r.reason for r in results if not r.successful]
        res.success = not bad
        res.message = "; ".join(bad) if bad else self._cmd("GET_CONFIG")[1]
        return res

    def _srv_hold(self, req, res):
        with self._stream_lock:
            self._jp_cmd = self._jv_cmd = self._twist_cmd = None
        res.success, res.message = self._cmd("HOLD")
        return res

    def _srv_stop(self, req, res):
        with self._stream_lock:
            self._jp_cmd = self._jv_cmd = self._twist_cmd = None
        res.success, res.message = self._cmd("STOP")
        return res

    def _srv_clear_error(self, req, res):
        res.success, res.message = self._cmd("CLEAR_ERROR")
        return res

    # ==================================================================
    # FollowJointTrajectory (MoveIt) -> streamed through SmartServo
    # ==================================================================
    def _goal_cb(self, goal):
        names = list(goal.trajectory.joint_names)
        if sorted(names) != sorted(self.joint_names):
            self.get_logger().error(f"trajectory joints {names} do not match {self.joint_names}")
            return GoalResponse.REJECT
        if not goal.trajectory.points:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute_trajectory(self, goal_handle):
        traj = goal_handle.request.trajectory
        idx = [list(traj.joint_names).index(n) for n in self.joint_names]
        pts = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9,
                [p.positions[i] for i in idx]) for p in traj.points]
        s = self._get_state()
        if s is None:
            goal_handle.abort()
            return FollowJointTrajectory.Result(error_code=-1, error_string="no robot state")
        if pts[0][0] > 0.0:
            pts.insert(0, (0.0, list(s.q)))

        self._trajectory_active = True
        dt = 1.0 / self.get_parameter("servo_rate_hz").value
        result = FollowJointTrajectory.Result()
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = self.joint_names
        try:
            t0 = time.time()
            k = 0
            while True:
                if goal_handle.is_cancel_requested:
                    self._cmd("STOP")
                    goal_handle.canceled()
                    result.error_string = "canceled"
                    return result
                t = time.time() - t0
                while k < len(pts) - 2 and t > pts[k + 1][0]:
                    k += 1
                (ta, qa), (tb, qb) = pts[k], pts[min(k + 1, len(pts) - 1)]
                u = 1.0 if tb <= ta else min(max((t - ta) / (tb - ta), 0.0), 1.0)
                q = [a + (b - a) * u for a, b in zip(qa, qb)]
                ok, msg = self._cmd("SERVO_JOINT " + " ".join(f"{v:.6f}" for v in q))
                if not ok:
                    goal_handle.abort()
                    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                    result.error_string = msg
                    return result
                st = self._get_state()
                if st is not None:
                    fb.desired.positions = q
                    fb.actual.positions = list(st.q)
                    fb.error.positions = [a - b for a, b in zip(q, st.q)]
                    goal_handle.publish_feedback(fb)
                if t > pts[-1][0]:
                    # wait until the robot has settled on the last point (max 5 s)
                    st = self._get_state()
                    if st and max(abs(a - b) for a, b in zip(pts[-1][1], st.q)) < 0.01:
                        break
                    if t > pts[-1][0] + 5.0:
                        goal_handle.abort()
                        result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                        result.error_string = "robot did not reach final point (raise joint_velocity_rel?)"
                        return result
                time.sleep(dt)
        finally:
            self._trajectory_active = False
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result


def main(args=None):
    rclpy.init(args=args)
    node = IiwaDriver()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.client.command("STOP")
        except Exception:
            pass
        node.client.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
