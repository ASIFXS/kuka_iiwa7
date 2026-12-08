# kuka_iiwa7 — ROS 2 Jazzy control of the KUKA LBR iiwa 7 R800 (Sunrise.OS 1.16)

| Folder | What it is |
|---|---|
| [`iiwa_ros2_ws`](iiwa_ros2_ws) | ROS 2 workspace: driver node, interfaces, mock robot, web teach pendant and desktop teach pendant (`pendant_app.py`). **Full documentation: [iiwa_ros2_ws/README.md](iiwa_ros2_ws/README.md).** |
| [`iiwa_ros2_sunrise`](iiwa_ros2_sunrise) | Robot side: `src/iiwaros2/IiwaRos2Server.java` (TCP 30001 commands / 30002 state) and `src/RoboticsAPI.data.xml` (the r2_* SmartPad settings). |

## Robot side setup

1. In Sunrise Workbench open (or copy) your existing Sunrise project for this robot.
2. Copy `iiwa_ros2_sunrise/src/iiwaros2/IiwaRos2Server.java` into its `src/iiwaros2/` folder.
3. Merge the `r2_*` `processData` entries from `iiwa_ros2_sunrise/src/RoboticsAPI.data.xml` into the project's
   `src/RoboticsAPI.data.xml` (or replace the file if your project has no other process data).
4. Synchronise the project to the robot and start `IiwaRos2Server` on the SmartPad.

## Developer password

Developer password (SmartPad field "ROS2 dev: Password", web/desktop pendant Developer tab, ROS 2 `IIWA_DEV_PASSWORD`): **`vmtkuka`**

It unlocks speeds, accelerations, force limits, payload, TCP, free-drive parameters and ports. To change
it, put the SHA-256 of the new password into `IiwaRos2Server.java` (`DEV_PASSWORD_SHA256`),
`pendant_app.py` (`DEV_HASH`), `mock_robot.py` and `web/index.html`.

The KUKA safety configuration (E-STOP, enabling switch, T1 250 mm/s, collision detection, KRF/CRR) is never changed by this software.
