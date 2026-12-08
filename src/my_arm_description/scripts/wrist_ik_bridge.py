#!/usr/bin/env python3
"""Task-space wrist teleop bridge v5: arm IK + hand + wrist roll + WRIST PITCH.

v5 change: TOOL_ANGLE is no longer hardcoded. The 4th arm joint now
receives a commanded tool angle ("pitch" in the UDP packet), so the
end-effector can point DOWN onto a box top instead of a fixed 90deg.
This is the standard 4-DOF pick-and-place approach: theta1-3 = position,
theta4 = the one controllable orientation angle (pitch).

v4 changes vs v3:
  * Parses "roll" (radians) from the UDP packet -> 11th value of
    /hand_controller/commands (wrist_roll_joint, appended LAST -
    must match controllers.yaml order).
  * Slew-limited (2.4 rad/s) so roll snaps become sweeps.
  * Backward compatible: packets without "roll" -> roll 0.

Arm IK UNCHANGED (roll is a zero-length insertion; L4T = 0.14 valid).
Do NOT run with ik_teleop / hand_bridge / pose_mirror_bridge."""
import rclpy, socket, json, threading, math
from rclpy.node import Node
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray

PORT = 5005
READY = [0.30, 0.0, 0.30]
V_LIM = 0.55   # sim-time m/s; wall speed = V_LIM x RTF (raised for ~40% RTF VMs)
Z_MIN, Z_MAX = 0.06, 0.85

BASE_H, L1, L2, L3 = 0.10, 0.15, 0.30, 0.25
L4T = 0.06 + 0.02 + 0.06
SHOULDER_Z = BASE_H + L1
TOOL_ANGLE = math.pi / 2
J_LIMS = [(-3.14, 3.14), (-1.57, 1.57), (-2.6, 2.6), (-2.0, 2.0)]

# ---- hand mapping: 5 curls + roll -> 11 joint angles ------------------
# Order MUST match controllers.yaml hand_controller joints:
# [index_prox, index_dist, middle_prox, middle_dist, ring_prox, ring_dist,
#  pinky_prox, pinky_dist, thumb_opp, thumb_curl, wrist_roll]
PROX_MAX    = 1.45
DIST_COUPLE = 0.83
DIST_MAX    = PROX_MAX * DIST_COUPLE
TH_OPP_BASE = 0.25
TH_OPP_GAIN = 0.95
TH_CURL_MAX = 1.10
ROLL_MAX    = 1.5
ROLL_SLEW   = 0.12          # rad per 50 ms tick = 2.4 rad/s


def curls_to_cmd(c, roll):
    out = []
    for i in range(4):
        ci = max(0.0, min(1.0, c[i]))
        out.append(ci * PROX_MAX)
        out.append(ci * DIST_MAX)
    ct = max(0.0, min(1.0, c[4]))
    out.append(TH_OPP_BASE + ct * TH_OPP_GAIN)
    out.append(ct * TH_CURL_MAX)
    out.append(max(-ROLL_MAX, min(ROLL_MAX, roll)))
    return out


def ik(p, tool_angle=TOOL_ANGLE):
    x, y, z = p
    t1 = math.atan2(y, x)
    r = math.hypot(x, y)
    rw = r - L4T * math.sin(tool_angle)
    zw = (z - SHOULDER_Z) - L4T * math.cos(tool_angle)
    d2 = rw * rw + zw * zw
    d = math.sqrt(d2)
    if d > (L2 + L3) * 0.999 or d < abs(L2 - L3) + 1e-3:
        return None
    c3 = max(-1.0, min(1.0, (d2 - L2 * L2 - L3 * L3) / (2 * L2 * L3)))
    phi = math.atan2(rw, zw)
    for sign in (-1.0, +1.0):
        t3 = sign * math.acos(c3)
        psi = math.atan2(L3 * math.sin(t3), L2 + L3 * math.cos(t3))
        t2 = phi - psi
        t4 = tool_angle - t2 - t3
        q = [t1, t2, t3, t4]
        if all(lo <= qi <= hi for qi, (lo, hi) in zip(q, J_LIMS)):
            return q
    return None


class WristIKBridge(Node):
    def __init__(self):
        super().__init__('wrist_ik_bridge')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.arm_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.hand_pub = self.create_publisher(
            Float64MultiArray, '/hand_controller/commands', 10)
        self.goal = None
        self.engaged = False
        self.was_engaged = False
        self.curl = [0.0] * 5
        self.roll_goal = 0.0
        self.roll_cur = 0.0
        self.pitch_goal = TOOL_ANGLE   # commanded tool angle (rad)
        self.pitch_cur = TOOL_ANGLE
        self.last_cmd = None
        self.target = list(READY)
        self.create_timer(0.05, self.loop)
        threading.Thread(target=self.udp_loop, daemon=True).start()
        self.get_logger().info(f"wrist_ik_bridge v5 (hand + roll + pitch) on UDP {PORT}")

    def udp_loop(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", PORT))
        while True:
            data, _ = s.recvfrom(1024)
            try:
                d = json.loads(data.decode())
                self.engaged = bool(d.get("engage", 0))
                if "dx" in d:
                    self.goal = [READY[0] + float(d["dx"]),
                                 READY[1] + float(d["dy"]),
                                 READY[2] + float(d["dz"])]
                if "curl" in d and isinstance(d["curl"], list) and len(d["curl"]) == 5:
                    self.curl = [float(v) for v in d["curl"]]
                elif "grip" in d:
                    g = 1.0 if int(d["grip"]) else 0.0
                    self.curl = [g] * 5
                if "roll" in d:
                    self.roll_goal = max(-ROLL_MAX, min(ROLL_MAX, float(d["roll"])))
                if "pitch" in d:
                    # tool angle range: 1.0 (angled up/forward) .. 2.6 (pointing down)
                    self.pitch_goal = max(1.0, min(2.6, float(d["pitch"])))
            except (ValueError, KeyError, TypeError):
                pass

    def loop(self):
        # roll + pitch slew
        dr = self.roll_goal - self.roll_cur
        self.roll_cur += max(-ROLL_SLEW, min(ROLL_SLEW, dr))
        dp = self.pitch_goal - self.pitch_cur
        self.pitch_cur += max(-ROLL_SLEW, min(ROLL_SLEW, dp))
        # hand publish on meaningful change
        cmd = curls_to_cmd(self.curl, self.roll_cur)
        if (self.last_cmd is None
                or any(abs(a - b) > 0.01 for a, b in zip(cmd, self.last_cmd))):
            m = Float64MultiArray()
            m.data = cmd
            self.hand_pub.publish(m)
            self.last_cmd = cmd
        # arm (unchanged)
        if not self.engaged or self.goal is None:
            self.was_engaged = False
            return
        if not self.was_engaged:
            self.target = list(READY)
            q = ik(self.target, self.pitch_cur)
            if q:
                self._send(q, 1.5)
                self.get_logger().info("engaged - ramping to ready pose")
            self.was_engaged = True
            return
        step = V_LIM * 0.05
        cand = list(self.target)
        for i in range(3):
            d = self.goal[i] - self.target[i]
            cand[i] += max(-step, min(step, d))
        cand[2] = max(Z_MIN, min(Z_MAX, cand[2]))
        q = ik(cand, self.pitch_cur)
        if q is None:
            return
        self.target = cand
        self._send(q, 0.15)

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
    node = WristIKBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()