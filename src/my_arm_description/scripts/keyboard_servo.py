#!/usr/bin/env python3
"""Full teleop keyboard for the GentleStack arm.

Motion (translate end-effector):
   w / s   forward / back      (X)
   a / d   left  / right       (Y)
   q / e   up    / down        (Z)

Base rotation:
   j / l   rotate base CCW / CW

Speed:
   +/-     faster / slower
   0       stop instantly

Gripper:
   o       open
   c       close

Quit:
   x

Press once to move. Motion continues until you press 0 or another direction.
"""
import rclpy, sys, termios, tty, threading
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray


HELP = """
  Motion:   w/s  forward/back   a/d  left/right   q/e  up/down
  Rotate:   j    CCW            l    CW
  Speed:    + / -   0=stop
  Gripper:  o=open  c=close
  x=quit
"""


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.twist_pub = self.create_publisher(
            TwistStamped, '/servo_node/delta_twist_cmds', 10)
        self.grip_pub = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)
        self.create_timer(0.05, self.publish_loop)  # 20 Hz PUBLISH ONLY

        self.vel = [0.0, 0.0, 0.0, 0.0]  # x, y, z, yaw
        self.speed = 0.15
        self.yaw_speed = 0.8
        self.running = True

        self.get_logger().info(HELP)
        self.print_status()

        # Input runs in its own thread with blocking reads — reliable, not racy
        self.input_thread = threading.Thread(target=self.input_loop, daemon=True)
        self.input_thread.start()

    def print_status(self):
        v = self.vel
        sys.stdout.write(
            f"\r  speed={self.speed:.2f} m/s  |  "
            f"vx={v[0]:+.2f} vy={v[1]:+.2f} vz={v[2]:+.2f} vyaw={v[3]:+.2f}   "
        )
        sys.stdout.flush()

    def input_loop(self):
        """Blocking read of one key at a time. Runs in a background thread."""
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)  # cbreak instead of raw — keeps Ctrl+C working
            while self.running:
                key = sys.stdin.read(1)  # BLOCKS until a key is pressed
                self.handle_key(key)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

    def handle_key(self, key):
        s = self.speed
        if   key == 'w': self.vel = [+s, 0.0, 0.0, 0.0]
        elif key == 's': self.vel = [-s, 0.0, 0.0, 0.0]
        elif key == 'a': self.vel = [0.0, +s, 0.0, 0.0]
        elif key == 'd': self.vel = [0.0, -s, 0.0, 0.0]
        elif key == 'q': self.vel = [0.0, 0.0, +s, 0.0]
        elif key == 'e': self.vel = [0.0, 0.0, -s, 0.0]
        elif key == 'j': self.vel = [0.0, 0.0, 0.0, +self.yaw_speed]
        elif key == 'l': self.vel = [0.0, 0.0, 0.0, -self.yaw_speed]
        elif key == '0': self.vel = [0.0, 0.0, 0.0, 0.0]
        elif key in ('+', '='):
            self.speed = min(0.5, self.speed + 0.05)
        elif key == '-':
            self.speed = max(0.02, self.speed - 0.05)
        elif key == 'o':
            m = Float64MultiArray(); m.data = [0.045, -0.045]
            self.grip_pub.publish(m)
        elif key == 'c':
            m = Float64MultiArray(); m.data = [0.0, 0.0]
            self.grip_pub.publish(m)
        elif key == 'x':
            self.running = False
            rclpy.shutdown()
            return
        else:
            return
        self.print_status()

    def publish_loop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x  = self.vel[0]
        msg.twist.linear.y  = self.vel[1]
        msg.twist.linear.z  = self.vel[2]
        msg.twist.angular.z = self.vel[3]
        self.twist_pub.publish(msg)


def main():
    rclpy.init()
    node = KeyboardTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.running = False
        # Always restore the terminal, even after a crash
        import termios as t
        try:
            t.tcsetattr(sys.stdin.fileno(), t.TCSADRAIN,
                        t.tcgetattr(sys.stdin.fileno()))
        except Exception:
            pass


if __name__ == '__main__':
    main()