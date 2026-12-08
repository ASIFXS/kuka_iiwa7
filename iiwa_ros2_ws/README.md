# iiwa_ros2 — ROS 2 Jazzy control of the KUKA LBR iiwa 7 R800

Two parts, both new. **No existing project folder was modified.**

| Part | Folder | Runs on |
|---|---|---|
| Robot server (Java) | `SunriseWorkspace/iiwa_ros2_sunrise/src/iiwaros2/IiwaRos2Server.java` | Sunrise cabinet (Sunrise.OS 1.16) |
| ROS 2 packages | `SunriseWorkspace/iiwa_ros2_ws/src/` (`iiwa_ros2_interfaces`, `iiwa_ros2_driver`) | Ubuntu 24.04 + ROS 2 Jazzy PC |

`iiwa_ros2_sunrise` is a **copy** of `project_beam` (same station setup, safety config and KUKA libs) with the
new app added and the Eclipse project renamed. `project_beam` itself is unchanged.

```
 Ubuntu PC (ROS 2 Jazzy)                           KUKA Sunrise cabinet
 ┌──────────────────────────┐   TCP 30001 commands  ┌──────────────────────────┐
 │ iiwa_driver (rclpy)      │ ───────────────────▶  │ IiwaRos2Server (Java)    │
 │  topics/services/action  │ ◀───────────────────  │  PTP/LIN, SmartServo,    │
 │ robot_state_publisher    │   TCP 30002 state     │  payload, freedrive      │
 └──────────────────────────┘   (100 Hz)            └──────────────────────────┘
        PC 172.31.1.150                                KLI 172.31.1.147
```

Why TCP and not FRI: the FRI option is **not installed** on any project in this workspace (no
`fastRobotInterface` jar in `KUKAJavaLib`, not selected in `StationSetup.cat`). Without an FRI licence you
cannot use `lbr_fri_ros2_stack`. This bridge uses only options you already have (SmartServo, SmartServoLIN,
DirectServo, HandGuiding).

---

## 1. Network

* Cable from the PC to the cabinet's **KLI** port (X66).
* PC address: `172.31.1.150`, mask `255.255.0.0` (the robot is `172.31.1.147`, from `project_beam`'s station setup).
* Test: `ping 172.31.1.147`.

## 2. Robot side (Sunrise Workbench, Windows)

1. Workbench → *File → Import → Existing Projects into Workspace* → select `iiwa_ros2_sunrise`.
2. Open `StationSetup.cat` → *Installation* → install, then *Synchronize project* to the cabinet
   (this replaces the project currently on the controller; you can sync `project_beam` back any time).
3. On the SmartPad: *Applications → IiwaRos2Server* → start (AUT or T1 mode; in T1 hold the enabling switch).
   The log shows `iiwa_ros2 1.0: command port 30001, state port 30002`.

## 3. PC side (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-control-msgs ros-jazzy-robot-state-publisher ros-jazzy-rviz2
mkdir -p ~/iiwa_ros2_ws && cp -r <this folder>/src ~/iiwa_ros2_ws/
cd ~/iiwa_ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch iiwa_ros2_driver iiwa.launch.py rviz:=true          # real robot
```

Test **without the robot** first:

```bash
ros2 run iiwa_ros2_driver mock_robot                             # terminal 1
ros2 launch iiwa_ros2_driver iiwa.launch.py robot_ip:=127.0.0.1 rviz:=true   # terminal 2
```

In RViz: Fixed Frame `world`, add *RobotModel* (topic `/robot_description`) and *TF*.

---

## 4. What you can do (UR5e → iiwa equivalents)

| UR5e | iiwa_ros2 |
|---|---|
| `movej` | `ros2 service call /iiwa_driver/move_joint iiwa_ros2_interfaces/srv/MoveJoint "{positions: [0, 0.5, 0, -1.2, 0, 0.8, 0], wait: true}"` |
| `movel` | `ros2 service call /iiwa_driver/move_cartesian iiwa_ros2_interfaces/srv/MoveCartesian "{pose: {position: {x: 0.5, y: 0.0, z: 0.5}, orientation: {x: 0, y: 1, z: 0, w: 0}}, linear: true, wait: true}"` |
| relative move (tool frame) | same service with `relative: true`, e.g. `pose: {position: {z: 0.05}, orientation: {w: 1}}` |
| `speedj` (joint velocity) | `ros2 topic pub -r 50 /iiwa_driver/command/joint_velocity std_msgs/Float64MultiArray "{data: [0,0,0,0,0,0,0.2]}"` |
| `speedl` (Cartesian velocity) | `ros2 topic pub -r 50 /iiwa_driver/command/twist geometry_msgs/Twist "{linear: {z: 0.02}}"` |
| `servoj` (stream positions) | publish 7 values to `/iiwa_driver/command/joint_position` at 20–100 Hz |
| speed slider | `ros2 param set /iiwa_driver speed_override 0.3` (also slows a motion already running) |
| joint speed / accel | `ros2 param set /iiwa_driver joint_velocity_rel 0.5` / `joint_acceleration_rel 0.5` |
| Cartesian speed | `ros2 param set /iiwa_driver cartesian_velocity 0.25` (m/s, LIN and twist) |
| all speeds at once | `ros2 service call /iiwa_driver/set_speed iiwa_ros2_interfaces/srv/SetSpeed "{joint_velocity_rel: 0.3, joint_acceleration_rel: 0.3, cartesian_velocity: 0.1, cartesian_acceleration: 0.2, cartesian_rot_velocity: 0.5, speed_override: 1.0}"` (use `-1` to leave a field unchanged) |
| payload | `ros2 service call /iiwa_driver/set_payload iiwa_ros2_interfaces/srv/SetPayload "{mass: 1.2, center_of_mass: {x: 0, y: 0, z: 0.06}}"` or set `payload_*` params / the YAML file |
| TCP | `ros2 service call /iiwa_driver/set_tcp iiwa_ros2_interfaces/srv/SetTcp "{tcp: {position: {z: 0.15}, orientation: {w: 1}}}"` |
| **freedrive** | `ros2 service call /iiwa_driver/freedrive iiwa_ros2_interfaces/srv/SetFreedrive "{enable: true}"`, off with `{enable: false}` |
| stop | `ros2 service call /iiwa_driver/stop std_srvs/srv/Trigger` |
| MoveIt | action `/iiwa_arm_controller/follow_joint_trajectory` (`control_msgs/FollowJointTrajectory`) |
| keyboard jog | `ros2 run iiwa_ros2_driver teleop_keyboard` (`g` = freedrive on, `h` = off) |

Extra (iiwa only):

* **Impedance control** (compliant motions):
  `ros2 service call /iiwa_driver/set_control_mode iiwa_ros2_interfaces/srv/SetControlMode "{mode: cartesian_impedance, cartesian_stiffness: [1000, 1000, 500, 150], cartesian_damping: 0.7}"`
  back to stiff: `"{mode: position}"`.
* **Force control**: see section 4b.
* **State**: `/joint_states`, `/iiwa_driver/state` (torques, external torques, mode, errors),
  `/iiwa_driver/tcp_pose`, `/iiwa_driver/tcp_wrench` (estimated external force at the flange).

Parameters are floats: write `1.0`, not `1`, with `ros2 param set`.

### Freedrive — two types

| `type` | How it works | Needs |
|---|---|---|
| `impedance` (default) | `PositionHold` with joint impedance, stiffness 0 Nm/rad (or `stiffness: 50` for a light spring back) and damping 0.7. Gravity compensated, you push the arm anywhere. | **Correct payload** (`set_payload`), otherwise the arm drifts up or down. |
| `handguiding` | KUKA HRC `handGuiding()` motion, ends when you release the enabling button. | Hand-guiding enabling device configured in the safety configuration (Media Flange Touch button). |

The robot must be stopped (`mode: idle`) before changing payload, TCP or control mode. Any new move
automatically ends freedrive or streaming.

---

## 4b. Force control

There is no force sensor on the flange. Forces come from the joint torque sensors (expect a few N of
error; set the payload correctly). Force control works through **Cartesian impedance** plus an
**extra force** that the robot adds on top of the spring.

| Service | What it does |
|---|---|
| `~/set_force_stop` | Stop `move_joint` / `move_cartesian` when the external force exceeds a threshold ("move until contact"). Works in any control mode. |
| `~/set_force` | Push with a constant force/torque (TCP frame). Needs `cartesian_impedance`. |
| `~/set_force_limits` | Max spring force (optionally stop when reached) and max path deviation. |
| `~/hold` | Hold the current pose with the current control mode, so the extra force is applied. End it with `~/stop`. |

Example — move down until contact, then press with 10 N:

```bash
S=/iiwa_driver
# 1. approach: stop at 8 N contact force along tool Z
ros2 service call $S/set_force_stop iiwa_ros2_interfaces/srv/SetForceStop "{threshold: 8.0, axis: z}"
ros2 service call $S/move_cartesian iiwa_ros2_interfaces/srv/MoveCartesian \
  "{pose: {position: {z: 0.10}, orientation: {w: 1}}, relative: true, wait: true}"   # message: "stopped by force condition"
ros2 service call $S/set_force_stop iiwa_ros2_interfaces/srv/SetForceStop "{threshold: 40.0}"   # back to the default

# 2. compliant mode: soft in tool Z, stiff in X/Y
ros2 service call $S/set_control_mode iiwa_ros2_interfaces/srv/SetControlMode \
  "{mode: cartesian_impedance, cartesian_stiffness: [3000, 3000, 300, 200], cartesian_damping: 0.7}"
# 3. safety limits: never more than 2 cm off target, spring force max 40 N
ros2 service call $S/set_force_limits iiwa_ros2_interfaces/srv/SetForceLimits \
  "{max_control_force: 40.0, stop_at_max_control_force: false, max_path_deviation: {x: 0.02, y: 0.02, z: 0.02}}"
# 4. press with 10 N along tool +Z
ros2 service call $S/set_force iiwa_ros2_interfaces/srv/SetForce "{wrench: {force: {z: 10.0}}}"
ros2 service call $S/hold std_srvs/srv/Trigger
#    ...or slide along the surface while pressing:  move_cartesian with linear: true
ros2 topic echo $S/tcp_wrench        # watch the measured force
# 5. release
ros2 service call $S/stop std_srvs/srv/Trigger
ros2 service call $S/set_control_mode iiwa_ros2_interfaces/srv/SetControlMode "{mode: position}"   # also clears the force
```

Calling `set_force` again while holding restarts the hold with the new force (short step change).

**Limits and how to raise them**

| Limit | Value | Where | Raise? |
|---|---|---|---|
| Extra force per axis | ±150 N (default) | ROS param `max_extra_force` (live) | Up to 300 N (`HARD_MAX_ADD_FORCE` in `IiwaRos2Server.java`). Real limit: joint torques (J1/J2 176 Nm, J3–J5 110 Nm, J6/J7 40 Nm), the pose and the safety config. |
| Extra torque per axis | ±40 Nm (default = max) | ROS param `max_extra_torque` (live) | 40 Nm is the ceiling (`HARD_MAX_ADD_TORQUE`): wrist joints A6/A7 are rated 40 Nm. |
| Cartesian stiffness | 5000 N/m, 300 Nm/rad | KUKA limit | No. |
| Force-stop threshold | 40 N (default), 0 = off, up to 500 N | ROS params `force_stop_threshold`, `force_stop_axis` (live, or YAML), or `~/set_force_stop` | 500 N ceiling (`HARD_MAX_FORCE_STOP`); higher is pointless, the arm cannot push that hard. |
| Max control force | 0 = off, up to 500 N | `~/set_force_limits` | Same as above. |
| Safety config (collision detection, TCP force monitoring) | unknown (binary file) | Workbench → `SafetyConfiguration.sconf` | Safety password + risk assessment. |

Change the caps live:

```bash
ros2 param set /iiwa_driver force_stop_threshold 0.0     # off: software never stops the move
ros2 param set /iiwa_driver force_stop_threshold 25.0    # stop at 25 N contact
ros2 param set /iiwa_driver force_stop_axis z            # only count force along tool Z
ros2 param set /iiwa_driver max_extra_torque 40.0
ros2 param set /iiwa_driver max_extra_force 200.0
ros2 service call /iiwa_driver/set_force iiwa_ros2_interfaces/srv/SetForce "{wrench: {torque: {z: 30.0}}}"
```

**Grabbing a weight without the robot stopping**

1. **Tell the robot about the weight after grasping:** `set_payload` with gripper + object mass and its
   centre of mass (robot must be idle: call `stop` first). Otherwise the weight is seen as an
   *external* force, which trips force stops and collision detection and makes the arm sag in impedance.
2. Keep `set_force_stop` at `0` (off) and `stop_at_max_control_force: false` during the test.
3. The 40 Nm wrist limit is shared: gravity of the weight on the wrist + the extra torque you command
   must stay under 40 Nm on A6/A7, e.g. 5 kg held 0.2 m from A6 already uses about 10 Nm.
4. If the robot still stops with a safety message on the SmartPad, the stop comes from the safety
   configuration (collision detection / force monitoring). Note the message text; that limit is
   changed in Workbench, not in this code.

---

## 4c. SmartPad: settings and keys

Nothing here changes a safety function. The safety configuration, **CRR/KRF mode** (the recovery mode
after a collision or limit violation), enabling switch, E-stop and collision monitoring work exactly
as before. The STOP key below is an *application* stop, not an emergency stop.

### Settings — edit on the SmartPad or from ROS, both stay in sync

On the SmartPad open **Process data** (while `IiwaRos2Server` is selected). All entries starting with
**"ROS2 …"** are live settings:

| SmartPad entry | ROS parameter | SmartPad unit → ROS unit |
|---|---|---|
| ROS2 speed: Joint velocity / acceleration | `joint_velocity_rel`, `joint_acceleration_rel` | 0..1 |
| ROS2 speed: Cartesian velocity / acceleration | `cartesian_velocity`, `cartesian_acceleration` | mm/s → m/s |
| ROS2 speed: Rotation velocity | `cartesian_rot_velocity` | rad/s |
| ROS2 speed: Application override | `speed_override` | 0..1 |
| ROS2 payload: Mass, CoM X/Y/Z, Inertia Jx/Jy/Jz | `payload_mass`, `payload_center_of_mass`, `payload_inertia` | kg, mm → m, kg m² |
| ROS2 TCP: X/Y/Z, A/B/C | `tcp` [x y z roll pitch yaw] | mm → m, deg → rad (A=yaw, B=pitch, C=roll) |
| ROS2 force: Stop threshold / Stop axis | `force_stop_threshold`, `force_stop_axis` | N |
| ROS2 force: Max extra force / torque | `max_extra_force`, `max_extra_torque` | N, Nm |
| ROS2 freedrive: Type / Stiffness / Damping | `freedrive_type`, `freedrive_stiffness`, `freedrive_damping` | |
| ROS2 servo: Min trajectory time / Twist max lead | `servo_min_trajectory_time`, `twist_max_lead` | s, mm → m |
| ROS2 network: State rate | `state_rate_hz` | Hz |
| ROS2 network: Command / State port | (driver `command_port`, `state_port`) | restart app after change, 30000–30010 only |
| ROS2: Status | read only | mode, ROS lock, connected PC, force stop, control mode |

* Change on the SmartPad → the robot applies it within 0.3 s → `ros2 param get` shows it within 1 s.
* Change with `ros2 param set` → the SmartPad shows it within 0.3 s.
* Values are stored on the controller, so they survive a restart. With `settings_source: robot`
  (default) the driver takes the stored values at start-up; use `settings_source: ros` to push the YAML instead.
* Payload and TCP can only change while the robot is idle; otherwise the change is rejected and the old
  value is written back.
* Raw access: `SET key value`, `GET key`, `LIST` (keys = the process data ids without `r2_`), and
  topic `/iiwa_driver/robot_settings` shows the full list once per second.

### User keys

Select the key bar on the SmartPad's side keys (user key bar selection):

**Bar "ROS2"**

| Key | Action | LED |
|---|---|---|
| FREE DRIVE | freedrive on/off (type/stiffness/damping from the settings) | green = on |
| STOP MOTION | stop the current ROS motion / streaming / hold (application stop) | yellow = motion active |
| OVR + / OVR − | application override ±10 % | |

**Bar "ROS2 force"**

| Key | Action | Shows |
|---|---|---|
| F-STOP | force stop on/off (remembers the last threshold, default 40 N) | value or OFF, green = on |
| ROS | **ROS lock**: ROS may only read state and stop; motions, settings and streaming from ROS are refused. Locking stops a running ROS motion (freedrive keeps running). | LOCKED / free, red = locked |
| POS MODE | back to position control, clears the extra force | |
| INFO | writes all settings to the SmartPad message window | |

**Bar "ROS2 dev"**

| Key | Action | Shows |
|---|---|---|
| DEV | shows whether SmartPad developer mode is on and how to unlock it | ON / off, yellow = on |
| PROG STOP | stops a running program (from the web pendant or `PROG_RUN`) | green = program running |

### Developer mode (password protected)

Students may move the robot, run programs, use freedrive, stop and set the override (1–100 % of the speeds
the developer configured — never above them). Everything that
changes how hard or fast the robot can move needs the **developer password**:
speeds and accelerations, force control (`SET_FORCE`, `SET_FORCE_LIMITS`, `SET_FORCE_STOP`, `SET_FORCE_CAPS`),
control mode, payload, TCP, freedrive parameters, state rate and ports — i.e. every `SET key value`
except `override`.

* **SmartPad:** type the password into the process data field **ROS2 dev: Password** → developer mode for
  15 min (the field is cleared at once). Without it, edits of protected `ROS2 …` entries are rejected and
  reset to the old value.
* **ROS 2:** `export IIWA_DEV_PASSWORD=<password>` before starting (recommended), or
  `ros2 launch iiwa_ros2_driver iiwa.launch.py developer_password:=<password>`, or
  `ros2 param set /iiwa_driver developer_password <password>` (empty string = log out). The driver logs in
  again automatically after a reconnect.
* **Web pendant:** Developer tab → Unlock (15 min).
* **Raw protocol:** `DEV_LOGIN <password>` / `DEV_LOGOUT` (per TCP connection; wrong password = 1 s delay).

The robot only stores a SHA-256 hash of the password (`DEV_PASSWORD_SHA256` in `IiwaRos2Server.java`;
to change the password put the SHA-256 of the new one there, also in `mock_robot.py` and `web/index.html`).

## 4d. Web teach pendant — program mode for newcomers

A browser app with a 3D robot, a program editor and explanations. It runs on the PC (no ROS needed):

```bash
ros2 run iiwa_ros2_driver web_pendant                 # or: python3 iiwa_ros2_driver/web_pendant.py --robot 172.31.1.147
# open http://localhost:8080
```

* **SIMULATION (light blue)** – everything is calculated in the browser (kinematics of the iiwa 7 R800,
  joint limits, speeds, reach, singularities). The robot never moves. You can also open
  `web/index.html` directly from the file system for simulation only.
* **REAL ROBOT (light green, green lamp)** – after a checklist (app running, workspace clear, E-STOP in reach,
  simulated first). Jog, freedrive, programs and settings go to `IiwaRos2Server`.
  During a simulation in real mode the simulated robot is shown as a ghost over the real one.
* **Jog** tab: joint jog (A1…A7), Cartesian jog in world or tool frame, home pose, add the current pose
  as a program step.
* **Program** tab: steps `PTP` (joints or pose), `LIN`, `CIRC` (auxiliary + end point), `LIN REL`
  (tool frame), `WAIT`; speed % and blending (mm) per step; teach / touch-up; loops; step-by-step mode;
  examples; save/open as JSON. The path is drawn coloured by motion type, with the target points;
  errors (out of reach, singularity, joint limit) are shown on the step. **Run on REAL robot** is only
  enabled after the current version of the program was simulated without errors.
* **Learn** tab: short lessons (coordinates, PTP, LIN, CIRC, LIN REL, blending, speed, singularities,
  safety) with "Try" buttons and exercises.
* **Developer** tab: password unlock, all settings of 4c, raw command console.

The server listens on `127.0.0.1` only. `--bind 0.0.0.0` makes it reachable from a tablet, but then
anyone on that network can move the robot — use it only on a closed lab network.
If port 8080 is already used on your PC, start it with `--port 8765` and open `http://localhost:8765`.

Pages (buttons in the header): **3D VIEW** (big robot), **CONTROLLER** (all controls + small zoomable
preview), **BOTH**. On a narrow screen the controller page is chosen automatically.

## 4e. Desktop teach pendant — same features, no browser, no web server

`pendant_app.py` is a normal window (Tkinter, Python standard library only) that talks directly to
`IiwaRos2Server` on 30001/30002 — like a teach pendant. It opens no port on the PC, so there is nothing
web-related to secure. Works on Windows and Ubuntu (Python 3.8+; on Ubuntu `sudo apt install python3-tk`).

```bash
ros2 run iiwa_ros2_driver pendant_app                 # or: python3 iiwa_ros2_driver/pendant_app.py
python3 iiwa_ros2_driver/pendant_app.py --robot 172.31.1.147 --connect --page ctrl
```

* Same tabs as the web pendant: Jog, Program, Learn, Developer; same program JSON files and examples.
* Pages 3D VIEW / CONTROLLER / BOTH in the header; mouse: drag = rotate, right/shift-drag = move, wheel = zoom.
* Blue window + blue lamp = SIMULATION, green window + green lamp = REAL ROBOT. Connection indicator in the header.
* **STOP** button (and the **Esc** key) always stops the real robot when connected, over a separate connection.
* Run on REAL robot unlocks only after the current program was simulated in REAL mode from the robot's
  current pose with the robot's current settings. The developer password is checked by the robot
  (5 wrong tries → 60 s lockout).
* The program and the selected page are remembered in `~/.iiwa_pendant.json`.

## 5. Raw protocol (for debugging, e.g. `nc 172.31.1.147 30001`)

Units: rad, mm, N, Nm, kg. Each command is one line; reply `OK ...` or `ERR reason`.

```
PING | STOP | CLEAR_ERROR | GET_STATE | GET_CONFIG (= LIST)
SET key value | GET key | LIST         (settings, see 4c; LIST also shows control mode, ros_lock, mode)
MOVE_JOINT q1 .. q7
MOVE_CART_PTP x y z a b c          (KUKA A/B/C = rot Z/Y/X, robot base)
MOVE_LIN      x y z a b c
MOVE_LIN_REL  dx dy dz da db dc    (TCP frame)
SERVO_JOINT   q1 .. q7             (starts SmartServo on first call)
SERVO_TWIST   vx vy vz wx wy wz dt (mm/s base frame, rad/s TCP frame, s)
SERVO_STOP
SET_JOINT_SPEED vel_rel acc_rel    (0.01..1)
SET_CART_SPEED  mm_s mm_s2 rad_s
SET_OVERRIDE    0.01..1
SET_STATE_RATE  hz
SET_PAYLOAD mass cx cy cz [jx jy jz]   (kg, mm, kg m^2)
SET_TCP x y z a b c
SET_CONTROL_MODE position | joint_impedance k1..k7 d | cartesian_impedance kx ky kz krot d
FREEDRIVE_START [impedance [k] | handguiding]
FREEDRIVE_STOP
SET_FORCE fx fy fz tx ty tz                 (N, Nm, TCP frame; needs cartesian_impedance)
SET_FORCE_LIMITS max_N stop(0|1) dx dy dz   (N, mm; 0 = off)
SET_FORCE_STOP threshold_N [all|x|y|z]      (0 = off; applies to MOVE_*)
SET_FORCE_CAPS max_force_N max_torque_Nm    (caps for SET_FORCE; hard ceiling 300 N / 40 Nm)
HOLD                                        (hold pose with current control mode until STOP)
DEV_LOGIN password | DEV_LOGOUT             (developer mode for this connection, see 4c)
PROG_CLEAR
PROG_ADD PTP_J   speed blend q1..q7         (speed 0.01..1 of the configured speed, blend mm, 0 = exact stop)
PROG_ADD PTP_C   speed blend x y z a b c
PROG_ADD LIN     speed blend x y z a b c
PROG_ADD LIN_REL speed blend dx dy dz da db dc   (TCP frame)
PROG_ADD CIRC    speed blend ax ay az x y z a b c (auxiliary point, end pose)
PROG_ADD WAIT    seconds
PROG_RUN [loops]                            (0 = until PROG_STOP / STOP)
PROG_STOP | PROG_STATUS                     (running= step= steps= loop= loops= result=done|stopped|force_stop|error)
```
Protected (developer mode): SET_JOINT_SPEED, SET_CART_SPEED, SET_STATE_RATE, SET_PAYLOAD, SET_TCP,
SET_CONTROL_MODE, SET_FORCE*, and `SET key value` for every key except `override`.

State stream (port 30002), one line per cycle:
`S t_ms q1..q7 tau_meas1..7 tau_ext1..7 x y z a b c fx fy fz mx my mz mode ready motion_active override last_error`

---

## 5b. Safety, security, and switching projects

**Installing / going back**
* `iiwa_ros2_sunrise` is a copy of `project_beam` plus `iiwaros2/IiwaRos2Server.java` and the `r2_*`
  process data. Its safety configuration (`SafetyConfiguration.sconf`, `.SafetyConfiguration`,
  `StationSetup.cat`) is byte-identical to `project_beam`, and `IOConfiguration.wvs` is the version Sunrise
  Workbench loaded from the robot on 08-12-2026 (the older 2023 file is kept in `_backup_before_sync/`).
* All old applications (LibIiwa, MatlabToolboxServer, ROS1 SmartServo, brake test, ...) are still inside and
  work as before. Only one application runs at a time, so they never compete for the ports.
* The controller holds one project. To go back, install `project_beam` from Sunrise Workbench again
  (Installation → Synchronize) — nothing on the robot is changed permanently by this project.
* If you change the IO or safety configuration in `project_beam` later, copy that file into
  `iiwa_ros2_sunrise` too before installing it, otherwise installing it would roll the change back.

**What protects the robot**
* KUKA safety (E-STOP, enabling switch, T1 250 mm/s, collision detection, KRF/CRR) — untouched, always wins.
* Robot app: joint limits checked, NaN/Infinity rejected, payload ≤ 7 kg, force ≤ 300 N / torque ≤ 40 Nm,
  max 8 command + 8 state connections, max 4096 characters per line, streaming and programs stop when the
  client that started them disconnects, developer password with 5-tries/60 s lockout (only the SHA-256 is stored).
* Web pendant: listens on 127.0.0.1 only; refuses requests whose address is not `localhost` or an IP
  (blocks DNS rebinding), requests from other web sites (CSRF), multi-line commands, oversized requests;
  program files are checked before use (no script injection); developer mode belongs to the browser window
  that unlocked it and ends when that window closes; STOP always reaches the robot; "Run on REAL robot"
  only after a simulation in REAL mode from the robot's current pose with the robot's current settings.
* Driver/client: one command = one line (no command smuggling); motion commands are never re-sent
  automatically after a timeout.

**Recommendations**
* Use a longer developer password (12+ characters): a 7-letter password can be guessed offline from its
  hash. To change it, put the SHA-256 of the new password into `DEV_PASSWORD_SHA256` in
  `IiwaRos2Server.java`, `mock_robot.py` and `DEV_HASH` in `web/index.html`.
* ROS: prefer `export IIWA_DEV_PASSWORD=...` over the `developer_password` parameter (parameters are
  readable by everyone on the ROS network).
* If port 8080 is taken on your PC, start the pendant with `--port 8765`.
* The KLI network (172.31.1.x) should only connect the robot and the lab PC: anyone on it can send
  student-level commands (move, programs) to port 30001 — the same as for the older apps.

## 6. Limits — please read

* Streaming runs at ~50–100 Hz through SmartServo (good for MoveIt, teleop and visual servoing).
  It is **not** 1 kHz torque control. For that you need the KUKA **FRI** option + `lbr_fri_ros2_stack`.
* No `ros2_control` hardware interface: MoveIt talks to the action server directly. Create a MoveIt
  config from `urdf/iiwa7.urdf` with the MoveIt Setup Assistant and point its controller at
  `iiwa_arm_controller` (type `FollowJointTrajectory`). Raise `joint_velocity_rel` (e.g. 0.5) for MoveIt,
  because SmartServo caps speed at that value.
* The URDF is a simple cylinder model. Check once that each joint turns the same way in RViz as on the
  real robot (jog one axis on the SmartPad).
* SmartServo / Cartesian impedance require the payload to be set correctly (`validateForImpedanceMode`).
* Losing the command connection stops streaming motions on the robot. PTP/LIN moves already started
  finish normally; press STOP or use the SmartPad if needed.
* **Tested so far (08-12-2026):** the whole Sunrise project compiles with the Workbench's own Eclipse compiler
  (no errors); all Python files parse; the web pendant + mock robot were run on the PC (simulation, REAL mode
  against the mock, program upload/run, STOP, security tests). **Not yet tested:** the real robot and the
  ROS 2 driver (needs Ubuntu + ROS 2 Jazzy). First real test: T1, low speed (`speed_override 0.1`).
