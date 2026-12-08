#!/usr/bin/env python3
"""Closed-form IK teleop for the 4-DOF GentleStack arm. v2 (audited).

Fixes over v1: yaw only commits when IK succeeds; seed move gets 2s;
z clamped above the floor; throttled warning at workspace edge.
"""
import rclpy, math
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import TwistStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

BASE_H = 0.10
L1     = 0.15
L2     = 0.30
L3     = 0.25
L4T    = 0.06 + 0.02 + 0.06
SHOULDER_Z = BASE_H + L1
TOOL_ANGLE = math.pi / 2
JOINT_LIMITS = [(-3.14, 3.14), (-1.57, 1.57), (-2.6, 2.6), (-2.0, 2.0)]

Z_MIN = 0.06   # keep gripper above the floor
Z_MAX = 0.90


class IKTeleop(Node):
    def __init__(self):
        super().__init__('ik_teleop')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.create_subscription(TwistStamped, '/servo_node/delta_twist_cmds',
                                 self.twist_cb, 10)
        self.pub = self.create_publisher(JointTrajectory,
                                         '/arm_controller/joint_trajectory', 10)
        self.create_timer(0.05, self.loop)
        self.target = None
        self.vel = [0.0, 0.0, 0.0, 0.0]
        self.last_cmd = None
        self.at_edge = False
        self.get_logger().info("ik_teleop v2 up - will seed a start pose")

    def twist_cb(self, msg):
        self.vel = [msg.twist.linear.x, msg.twist.linear.y,
                    msg.twist.linear.z, msg.twist.angular.z]
        self.last_cmd = self.get_clock().now()

    def ik(self, p):
        """Exact IK for tool0 at p. Tries both elbow solutions, returns first valid."""
        x, y, z = p
        t1 = math.atan2(y, x)
        r = math.hypot(x, y)
        rw = r - L4T * math.sin(TOOL_ANGLE)
        zw = (z - SHOULDER_Z) - L4T * math.cos(TOOL_ANGLE)
        d2 = rw*rw + zw*zw
        d = math.sqrt(d2)
        if d > (L2 + L3) * 0.999 or d < abs(L2 - L3) + 1e-3:
            return None
        cos_t3 = (d2 - L2*L2 - L3*L3) / (2*L2*L3)
        cos_t3 = max(-1.0, min(1.0, cos_t3))
        phi = math.atan2(rw, zw)

        # Try both elbow-up and elbow-down; return the first within joint limits
        for sign in (-1.0, +1.0):
            t3 = sign * math.acos(cos_t3)
            psi = math.atan2(L3*math.sin(t3), L2 + L3*math.cos(t3))
            t2 = phi - psi
            t4 = TOOL_ANGLE - t2 - t3
            q = [t1, t2, t3, t4]
            if all(lo <= qi <= hi for qi, (lo, hi) in zip(q, JOINT_LIMITS)):
                return q
        return None

    def _send(self, q, duration_s):
        msg = JointTrajectory()
        msg.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
        pt = JointTrajectoryPoint()
        pt.positions = q
        pt.time_from_start.sec = int(duration_s)
        pt.time_from_start.nanosec = int((duration_s % 1.0) * 1e9)
        msg.points = [pt]
        self.pub.publish(msg)

    def loop(self):
        if self.target is None:
            self.target = [0.30, 0.0, 0.30]
            q = self.ik(self.target)
            if q is not None:
                self._send(q, 2.0)
                self.get_logger().info(f"seeded start pose over 2s, joints={[round(v,2) for v in q]}")
            else:
                self.get_logger().warn("seed pose unreachable")
                self.target = None
            return

        now = self.get_clock().now()
        if self.last_cmd is None or (now - self.last_cmd).nanoseconds > 3e8:
            return
        if self.vel == [0.0, 0.0, 0.0, 0.0]:
            return

        dt = 0.05
        # Rotate w/s/a/d into the arm's CURRENT heading:
        # w = outward along the arm, s = inward, a/d = sideways relative to arm
        heading = math.atan2(self.target[1], self.target[0])
        ch, sh = math.cos(heading), math.sin(heading)
        vx = ch*self.vel[0] - sh*self.vel[1]
        vy = sh*self.vel[0] + ch*self.vel[1]

        cx, cy, cz = self.target
        yaw_delta = self.vel[3] * dt
        if yaw_delta != 0.0:
            c, s = math.cos(yaw_delta), math.sin(yaw_delta)
            cx, cy = c*cx - s*cy, s*cx + c*cy
        cand = [cx + vx*dt, cy + vy*dt,
                min(Z_MAX, max(Z_MIN, cz + self.vel[2]*dt))]

        q = self.ik(cand)
        if q is None:
            if not self.at_edge:
                self.get_logger().warn("workspace edge - blocked; steer another way")
                self.at_edge = True
            return
        self.at_edge = False
        self.target = cand
        self._send(q, 0.15)


def main():
    rclpy.init()
    node = IKTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()