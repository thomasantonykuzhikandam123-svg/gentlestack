#!/usr/bin/env python3
"""UDP -> TwistStamped bridge. Receives hand velocities from the Mac tracker
and publishes to the SAME topic the keyboard uses. Pinch drives the gripper."""
import rclpy, socket, json, threading
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray

PORT = 5005

class HandBridge(Node):
    def __init__(self):
        super().__init__('hand_bridge')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.twist_pub = self.create_publisher(
            TwistStamped, '/servo_node/delta_twist_cmds', 10)
        self.grip_pub = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)
        self.vel = [0.0, 0.0, 0.0]
        self.pinch = 0
        self.last_pinch = 0
        self.create_timer(0.05, self.publish_loop)
        threading.Thread(target=self.udp_loop, daemon=True).start()
        self.get_logger().info(f"hand_bridge listening on UDP {PORT}")

    def udp_loop(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", PORT))
        while True:
            data, _ = s.recvfrom(1024)
            try:
                d = json.loads(data.decode())
                self.vel = [float(d["vx"]), float(d["vy"]), float(d["vz"])]
                self.pinch = int(d["pinch"])
            except (ValueError, KeyError):
                pass

    def publish_loop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = self.vel[0]
        msg.twist.linear.y = self.vel[1]
        msg.twist.linear.z = self.vel[2]
        self.twist_pub.publish(msg)
        if self.pinch != self.last_pinch:
            m = Float64MultiArray()
            m.data = [0.0, 0.0] if self.pinch else [0.045, -0.045]
            self.grip_pub.publish(m)
            self.get_logger().info("gripper CLOSE" if self.pinch else "gripper OPEN")
            self.last_pinch = self.pinch

def main():
    rclpy.init()
    node = HandBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()