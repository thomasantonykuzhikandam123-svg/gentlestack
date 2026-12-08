#!/usr/bin/env python3
# ============================================================================
#  gentlestack_autopick_v6.py  —  PICK & PLACE for the Mk5-JAW hand
# ----------------------------------------------------------------------------
#  v4 FIXES THE BUG THE GEOMETRY AUDIT FOUND (v1/v2/v3 are DEAD — delete):
#
#     v3 commanded finger prox = 0.26.
#     Solving the kinematics: that puts the middle fingertip at
#         x = -1.6 mm
#     but the box face is at
#         x = -17.5 mm
#     -> the fingers drove 16 mm PAST the box face, through its centre
#        line. They would ram the box out of the hand every time.
#
#     Correct value, solved from the link lengths:  prox = 0.065
#     v3 was 4.0x too large.
#
#  ALL close angles below are now SOLVED from the box half-width, not
#  guessed. If you change the box size, change BOX_W and re-solve with
#  the printout in the dry run.
#
#  RUN (VM; sim up, box spawned, teleop/bridge/governor OFF):
#      python3 gentlestack_autopick_v6.py            # dry run
#      python3 gentlestack_autopick_v6.py --run
# ============================================================================

import sys, math, time
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray

# ============================ CONFIG ========================================
PICK_XY  = (0.30, -0.10)      # box CoG (from Gazebo pose)
POCKET_OFFSET = 0.014          # box sits at palm-frame x=+0.014
POCKET_SIGN   = +1             # flip to -1 if jaws land on the wrong side
PLACE_XY = (0.30,  0.10)
BOX_W    = 0.035              # box width — drives every close angle below

GRASP_Z    = 0.026
APPROACH_Z = 0.160
READY      = (0.30, 0.0, 0.30)

# --- SOLVED JAW ANGLES  [see dry run for the derivation] --------------------
# contact:  jaw pad just meets the box face
# squeeze:  ~2 mm past contact -> position controller generates grip force
F_TOUCH,  F_TOUCH_D  = -0.035, 0.000
F_CLOSE,  F_CLOSE_D  = 0.017, 0.009
T_TOUCH,  T_TOUCH_D  = 0.500, 0.832
T_CLOSE,  T_CLOSE_D  = 0.532, 0.856

# [i_p,i_d, m_p,m_d, r_p,r_d, p_p,p_d, th_opp,th_curl, roll]
HAND_OPEN  = [-0.15, 0.00]*4 + [0.00,    0.00,      0.0]
HAND_TOUCH = [F_TOUCH, F_TOUCH_D]*4 + [T_TOUCH, T_TOUCH_D, 0.0]
HAND_CLOSE = [F_CLOSE, F_CLOSE_D]*4 + [T_CLOSE, T_CLOSE_D, 0.0]

T_MOVE, T_GRIP, T_PAUSE = 3.0, 1.5, 1.0

# ============================ HAND GEOMETRY (Mk5) ===========================
KNUCKLE_X, F_PROX, F_DIST = -0.023, 0.040, 0.030
THUMB_X, THUMB_LEAN, T_PROX, T_DIST = 0.040, 0.90, 0.046, 0.036

def finger_tip_x(prox, dist):
    return KNUCKLE_X + F_PROX*math.sin(prox) + F_DIST*math.sin(prox + dist)

def thumb_tip_x(opp, curl):
    a1 = THUMB_LEAN - opp
    return THUMB_X + T_PROX*math.sin(a1) + T_DIST*math.sin(a1 - curl)

# ============================ ARM GEOMETRY ==================================
BASE_H, L1, L2, L3, L4T = 0.10, 0.15, 0.30, 0.25, 0.14
SHOULDER_Z = BASE_H + L1
TOOL_ANGLE = math.pi
JOINT_LIMITS = [(-3.14, 3.14), (-1.57, 1.57), (-2.6, 2.6), (-2.0, 2.0)]

ARM_TOPIC  = '/arm_controller/joint_trajectory'
HAND_TOPIC = '/hand_controller/commands'
ARM_JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4']

BANNER = r"""
+==============================================================+
|  GENTLESTACK AUTOPICK v6  —  v7 hand: original look, SOLVED grasp thumb     |
|  pocket offset restored: box sits at palm-frame x=+0.014 |
+==============================================================+
"""


def ik(x, y, z):
    t1 = math.atan2(y, x)
    r  = math.hypot(x, y)
    rw = r - L4T*math.sin(TOOL_ANGLE)
    zw = (z - SHOULDER_Z) - L4T*math.cos(TOOL_ANGLE)
    d2 = rw*rw + zw*zw
    d  = math.sqrt(d2)
    if d > (L2 + L3)*0.999 or d < abs(L2 - L3) + 1e-3:
        return None
    c3  = max(-1.0, min(1.0, (d2 - L2*L2 - L3*L3)/(2*L2*L3)))
    phi = math.atan2(rw, zw)
    for sign in (+1.0, -1.0):
        t3  = sign*math.acos(c3)
        psi = math.atan2(L3*math.sin(t3), L2 + L3*math.cos(t3))
        t2  = phi - psi
        q   = [t1, t2, t3, TOOL_ANGLE - t2 - t3]
        if all(lo <= qi <= hi for qi, (lo, hi) in zip(q, JOINT_LIMITS)):
            return q
    return None


def pocket(xy):
    x, y = xy
    r = (x*x + y*y) ** 0.5
    d = POCKET_SIGN * POCKET_OFFSET
    return (x + d*x/r, y + d*y/r)


def build_sequence():
    px, py = pocket(PICK_XY)
    qx, qy = pocket(PLACE_XY)
    return [
        ('P0 HOME     ', READY,                HAND_OPEN,  T_MOVE),
        ('P1 APPROACH ', (px, py, APPROACH_Z), HAND_OPEN,  T_MOVE),
        ('P2 DESCEND  ', (px, py, GRASP_Z),    HAND_OPEN,  T_MOVE),
        ('P3 TOUCH    ', None,                 HAND_TOUCH, T_GRIP),
        ('P4 SQUEEZE  ', None,                 HAND_CLOSE, T_GRIP),
        ('P5 LIFT     ', (px, py, APPROACH_Z), HAND_CLOSE, T_MOVE),
        ('P6 TRANSFER ', (qx, qy, APPROACH_Z), HAND_CLOSE, T_MOVE),
        ('P7 LOWER    ', (qx, qy, GRASP_Z),    HAND_CLOSE, T_MOVE),
        ('P8 RELEASE  ', None,                 HAND_OPEN,  T_GRIP),
        ('P9 RETREAT  ', (qx, qy, APPROACH_Z), HAND_OPEN,  T_MOVE),
        ('P10 HOME    ', READY,                HAND_OPEN,  T_MOVE),
    ]


def dry_run():
    print(BANNER)
    half = BOX_W/2
    print("JAW SOLUTION (this is what v3 got wrong)\n")
    print(f"  box width {BOX_W*1000:.0f} mm -> faces at x = {-half*1000:+.1f} / {+half*1000:+.1f} mm\n")
    print(f"  {'state':<10}{'finger tip':>12}{'thumb tip':>12}   verdict")
    print("  " + "-"*52)
    for name, fp, fd, tp, td in [
        ('OPEN',   -0.15, 0.0,  0.0,     0.0),
        ('TOUCH',  F_TOUCH, F_TOUCH_D, T_TOUCH, T_TOUCH_D),
        ('SQUEEZE',F_CLOSE, F_CLOSE_D, T_CLOSE, T_CLOSE_D),
    ]:
        ft = finger_tip_x(fp, fd)*1000
        tt = thumb_tip_x(tp, td)*1000
        if name == 'OPEN':
            v = 'clear of box' if ft < -half*1000 and tt > half*1000 else 'TOO NARROW'
        elif name == 'TOUCH':
            v = 'pads on faces' if abs(ft+half*1000) < 2 and abs(tt-half*1000) < 2 else 'MISS'
        else:
            v = 'squeezing' if -half*1000 < ft < 0 and 0 < tt < half*1000 else 'OVERSHOOT'
        print(f"  {name:<10}{ft:>+11.1f}{tt:>+12.1f}   {v}")
    print("  " + "-"*52)
    print(f"\n  (v3 used finger prox 0.26 -> tip {finger_tip_x(0.26,0.12)*1000:+.1f} mm: "
          f"{abs(finger_tip_x(0.26,0.12)*1000 + half*1000):.0f} mm PAST the face)\n")

    print("ARM WAYPOINTS")
    print("  " + "-"*66)
    ok = True
    for label, xyz, hand, _ in build_sequence():
        if xyz is None:
            print(f"  {label:<13}(hand only)")
            continue
        q = ik(*xyz)
        if q is None:
            ok = False
            print(f"  {label:<13}{xyz[0]:7.3f}{xyz[1]:7.3f}{xyz[2]:7.3f}  *** UNREACHABLE ***")
        else:
            print(f"  {label:<13}{xyz[0]:7.3f}{xyz[1]:7.3f}{xyz[2]:7.3f}  "
                  f"{q[0]:7.3f}{q[1]:7.3f}{q[2]:7.3f}{q[3]:7.3f}")
    print("  " + "-"*66)
    print("\n  ALL REACHABLE.  Run: python3 gentlestack_autopick_v6.py --run\n"
          if ok else "\n  *** UNREACHABLE — adjust PICK/PLACE or GRASP_Z ***\n")
    return ok


class AutoPick(Node):
    def __init__(self):
        super().__init__('gentlestack_autopick_v6')
        self.arm  = self.create_publisher(JointTrajectory, ARM_TOPIC, 10)
        self.hand = self.create_publisher(Float64MultiArray, HAND_TOPIC, 10)

    def send_arm(self, xyz, secs):
        q = ik(*xyz)
        if q is None:
            self.get_logger().error(f"UNREACHABLE {xyz}")
            return
        m = JointTrajectory(); m.joint_names = ARM_JOINTS
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start.sec = int(secs)
        p.time_from_start.nanosec = int((secs - int(secs))*1e9)
        m.points = [p]; self.arm.publish(m)

    def send_hand(self, vals):
        m = Float64MultiArray(); m.data = [float(v) for v in vals]
        self.hand.publish(m)

    def flush(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def execute():
    print(BANNER)
    print("EXECUTING — watch P3 TOUCH: pads should MEET the box faces, not pass them.\n")
    rclpy.init()
    node = AutoPick()
    time.sleep(1.0)
    try:
        for label, xyz, hand, dur in build_sequence():
            where = f"-> ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f})" if xyz else "(hand only)"
            print(f"  {label} {where}", flush=True)
            if xyz is not None:
                node.send_arm(xyz, dur)
            if hand is not None:
                node.send_hand(hand)
            node.flush(dur + T_PAUSE)

        print("\n" + "="*64)
        print("  OUTCOME?")
        print("="*64)
        print("  A. picked, carried, placed     -> IT GRASPS. Teleop next.")
        print("  B. pads touched, box slipped   -> squeeze deeper:")
        print("       F_CLOSE 0.090 -> 0.110,  T_CLOSE 0.350 -> 0.390")
        print("  C. pads closed above/below box -> GRASP_Z +/- 0.005")
        print("  D. box shoved sideways         -> T_MOVE 3.0 -> 4.5 (slower)")
        print("  E. pads never reached the box  -> box not centred in the")
        print("       channel: check PICK_XY against the Gazebo box pose")
        print("="*64 + "\n")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    if '--run' in sys.argv:
        execute()
    else:
        dry_run()
