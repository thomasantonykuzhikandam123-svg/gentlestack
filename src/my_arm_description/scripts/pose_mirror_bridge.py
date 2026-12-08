#!/usr/bin/env python3
"""UDP absolute-joint targets -> arm. Pose-mirror mode.
Rate-limits every joint so the puppet can never snap violently.
Do NOT run ik_teleop / hand_bridge at the same time."""
import rclpy, socket, json, threading
from rclpy.node import Node
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray

PORT = 5005
MAX_STEP = 0.12          # rad per 50ms cycle (~2.4 rad/s cap)
FIRST_MOVE_S = 1.5       # gentle ramp on engage


class PoseMirrorBridge(Node):
    def __init__(self):
        super().__init__('pose_mirror_bridge')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.arm_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)
        self.goal = None
        self.engaged = False
        self.grip = 0
        self.last_grip = 0
        self.current = [0.0, 0.0, 0.0, 0.0]
        self.first_move = True
        self.create_timer(0.05, self.loop)
        threading.Thread(target=self.udp_loop, daemon=True).start()
        self.get_logger().info(f"pose_mirror_bridge on UDP {PORT}")

    def udp_loop(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", PORT))
        while True:
            data, _ = s.recvfrom(1024)
            try:
                d = json.loads(data.decode())
                self.engaged = bool(d.get("engage", 0))
                self.goal = [float(d["j1"]), float(d["j2"]),
                             float(d["j3"]), float(d["j4"])]
                self.grip = int(d.get("grip", 0))
            except (ValueError, KeyError):
                pass

    def loop(self):
        if self.grip != self.last_grip:
            m = Float64MultiArray()
            m.data = [0.0, 0.0] if self.grip else [0.045, -0.045]
            self.grip_pub.publish(m)
            self.last_grip = self.grip
        if not self.engaged or self.goal is None:
            self.first_move = True
            return
        if self.first_move:
            self.current = list(self.goal)
            self._send(self.current, FIRST_MOVE_S)
            self.first_move = False
            self.get_logger().info("engaged - ramping to your pose")
            return
        for i in range(4):
            d = self.goal[i] - self.current[i]
            d = max(-MAX_STEP, min(MAX_STEP, d))
            self.current[i] += d
        self._send(self.current, 0.15)

    def _send(self, q, dur):
        msg = JointTrajectory()
        msg.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
        pt = JointTrajectoryPoint()
        pt.positions = list(q)
        pt.time_from_start.sec = int(dur)
        pt.time_from_start.nanosec = int((dur % 1.0) * 1e9)
        msg.points = [pt]
        self.arm_pub.publish(msg)


def main():
    rclpy.init()
    node = PoseMirrorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()