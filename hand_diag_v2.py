#!/usr/bin/env python3
# ============================================================================
#  hand_diag_v2.py  —  WHICH VECTOR INDEX DRIVES WHICH JOINT?
# ----------------------------------------------------------------------------
#  diag v1 proved: fingers TRACK, thumb_opp FROZEN. The URDF for thumb_opp is
#  correct (axis, limits, dynamics all fine), so the remaining explanation is
#  that vector index 8 is NOT reaching thumb_opp_joint — i.e. the joint ORDER
#  in your controllers.yaml differs from the order autopick assumes.
#
#  (diag v1 also reported index_abd FROZEN — that was MY bug: it commanded
#   abd = 0.0 the whole time, so 0.000 was perfect tracking. v2 sweeps it.)
#
#  This drives ONE index at a time and reports which joint actually moved,
#  producing the true index -> joint map. No inference, just measurement.
#
#  RUN (VM; sim up, NO object, teleop/bridge/autopick OFF):
#      python3 hand_diag_v2.py
# ============================================================================

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

N = 15
EXPECTED = ['index_prox_joint','index_dist_joint','middle_prox_joint','middle_dist_joint',
            'ring_prox_joint','ring_dist_joint','pinky_prox_joint','pinky_dist_joint',
            'thumb_opp_joint','thumb_curl_joint','wrist_roll_joint',
            'index_abd_joint','middle_abd_joint','ring_abd_joint','pinky_abd_joint']
# a safe, in-range probe value for each expected joint
PROBE = [0.60,0.60, 0.60,0.60, 0.60,0.60, 0.60,0.60, 0.80,0.60, 0.60, 0.25,0.25,0.25,0.25]
MOVED = 0.05


class Diag(Node):
    def __init__(self):
        super().__init__('hand_diag_v2')
        self.pub = self.create_publisher(Float64MultiArray,
                                         '/hand_controller/commands', 10)
        self.js = {}
        self.create_subscription(JointState, '/joint_states', self.cb, 20)

    def cb(self, m):
        for i, n in enumerate(m.name):
            self.js[n] = m.position[i]

    def send(self, vec):
        msg = Float64MultiArray(); msg.data = [float(v) for v in vec]
        self.pub.publish(msg)

    def spin(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    rclpy.init(); n = Diag()
    print("\n" + "=" * 72)
    print("  HAND DIAGNOSTIC v2 — true index -> joint mapping")
    print("=" * 72)
    print("  ALSO RUN THIS, it answers the same question instantly:")
    print("      ros2 param get /hand_controller joints\n")

    zero = [0.0]*N
    n.send(zero); n.spin(2.5)
    if not n.js:
        print("  no /joint_states — is the sim running?\n"); return
    hand_joints = [j for j in n.js if j in EXPECTED]
    print(f"  hand joints visible in /joint_states: {len(hand_joints)}/15")
    absent = [j for j in EXPECTED if j not in n.js]
    if absent:
        print(f"  MISSING FROM THE MODEL: {absent}\n")

    print(f"\n  {'idx':>4}  {'autopick assumes':<22}{'actually moved':<22} result")
    print("  " + "-" * 66)
    bad = []
    for i in range(N):
        n.send(zero); n.spin(1.2)
        base = dict(n.js)
        v = list(zero); v[i] = PROBE[i]
        n.send(v); n.spin(1.6)
        moved = [j for j in hand_joints
                 if abs(n.js.get(j, 0.0) - base.get(j, 0.0)) > MOVED]
        exp = EXPECTED[i]
        got = moved[0] if len(moved) == 1 else (','.join(moved) if moved else '(nothing)')
        ok = (moved == [exp])
        if not ok: bad.append((i, exp, got))
        print(f"  {i:>4}  {exp:<22}{got:<22}{'OK' if ok else '<-- MISMATCH'}")
    n.send(zero); n.spin(1.0)

    print("  " + "-" * 66)
    if not bad:
        print("\n  VERDICT: mapping is CORRECT. Index 8 really does drive the thumb,")
        print("  so the thumb is frozen for a physical reason, not a wiring one.")
        print("  Next suspect: effort/limit or a contact. Send me this table.\n")
    else:
        print(f"\n  VERDICT: {len(bad)} INDEX MISMATCH(ES) — this is the bug.")
        for i, e, g in bad:
            print(f"     index {i}: autopick sends this to '{e}' but it drives '{g}'")
        print("\n  FIX: make controllers.yaml list the joints in EXACTLY this order")
        print("  (the 4 abduction joints LAST):")
        for j in EXPECTED:
            print(f"      - {j}")
        print("  then rebuild + relaunch and re-run this test.\n")
    n.destroy_node()
    if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
