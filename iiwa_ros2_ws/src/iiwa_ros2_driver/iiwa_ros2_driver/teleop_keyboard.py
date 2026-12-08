"""Keyboard jog for the iiwa (Linux terminal). Run next to the driver:

    ros2 run iiwa_ros2_driver teleop_keyboard

  w/s  +X/-X      a/d  +Y/-Y      r/f  +Z/-Z      (base frame)
  u/o  roll  +/-  i/k  pitch +/-  j/l  yaw +/-    (tool frame)
  +/-  faster / slower            space  stop
  g    freedrive ON               h      freedrive OFF
  q    quit

Hold a key to keep moving: the driver stops the robot 0.2 s after the last key.
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

from iiwa_ros2_interfaces.srv import SetFreedrive

LIN = {"w": (0, 1), "s": (0, -1), "a": (1, 1), "d": (1, -1), "r": (2, 1), "f": (2, -1)}
ROT = {"u": (0, 1), "o": (0, -1), "i": (1, 1), "k": (1, -1), "j": (2, 1), "l": (2, -1)}


def get_key(timeout):
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if r else ""


def main():
    rclpy.init()
    node = rclpy.create_node("iiwa_teleop_keyboard")
    pub = node.create_publisher(Twist, "/iiwa_driver/command/twist", 10)
    stop = node.create_client(Trigger, "/iiwa_driver/stop")
    free = node.create_client(SetFreedrive, "/iiwa_driver/freedrive")
    speed = 0.05  # m/s, rad/s = 4x
    settings = termios.tcgetattr(sys.stdin)
    print(__doc__)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            k = get_key(0.05)
            if k == "q":
                break
            if k == " ":
                stop.call_async(Trigger.Request())
                continue
            if k in "+=":
                speed = min(speed * 1.5, 0.25)
                print(f"speed {speed:.3f} m/s")
            elif k == "-":
                speed = max(speed / 1.5, 0.005)
                print(f"speed {speed:.3f} m/s")
            elif k == "g":
                free.call_async(SetFreedrive.Request(enable=True, type=""))   # uses the freedrive_* settings
                print("freedrive ON")
            elif k == "h":
                free.call_async(SetFreedrive.Request(enable=False))
                print("freedrive OFF")
            elif k in LIN or k in ROT:
                t = Twist()
                if k in LIN:
                    ax, sgn = LIN[k]
                    setattr(t.linear, "xyz"[ax], sgn * speed)
                else:
                    ax, sgn = ROT[k]
                    setattr(t.angular, "xyz"[ax], sgn * speed * 4.0)
                pub.publish(t)
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
