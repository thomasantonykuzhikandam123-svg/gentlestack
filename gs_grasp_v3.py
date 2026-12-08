#!/usr/bin/env python3
# =============================================================================
#  gs_grasp_v3.py                    FINGERPRINT: GS_GRASP_V3_20260809
# =============================================================================
#
#  Keeps everything v2 got right (calibration, solve, ground spawn, limit
#  awareness) and fixes the two things the run exposed.
#
#  ---------------------------------------------------------------------------
#  WHAT THE v2 RUN PROVED
#  ---------------------------------------------------------------------------
#  GEOMETRY: SOLVED.  Predicted palm 0.298/0.0785, measured 0.294/0.077.
#  4 mm.  The arm tracked every joint exactly.  Stop touching this part.
#
#  FINGERS: TOO WEAK.  Commanded -0.20 -> +1.10, travelled 0.013-0.049 rad.
#  TAU_TOUCH was 0.05 N.m.  The teleop fold check closes the same fingers to
#  1.58 rad using up to 0.115 N.m.  The clamp was under half of what the hand
#  demonstrably needs.
#
#  Why the old autopick did not hit this: it drove a JointGroupPositionController,
#  which supplies whatever effort the URDF permits.  Nobody had to choose a
#  number.  Effort control moves that choice to us, and 0.05 was wrong.
#
#  THUMB: JAMMED.  All three thumb joints moved exactly 0.000, and thumb_ip
#  sat at 1.200 -- its upper limit -- while being commanded to 0.05, which is
#  0.30 N.m of opening torque into a 4e-6 kg.m2 link.  That is a mechanical
#  block, not a gain problem.  --freetest below measures it directly.
#
#  ---------------------------------------------------------------------------
#  FIX 1 -- ADAPTIVE TORQUE, THE GentleGrip PRINCIPLE
#  ---------------------------------------------------------------------------
#  A single fixed clamp cannot be both gentle and sufficient: too low and the
#  finger never moves, too high and a 30 g box is flicked away.  Your teleop
#  already solves this -- grip RISES with squeeze, so lag raises torque until
#  the joint moves.
#
#  Here each joint carries its own cap:
#
#      lagging and slow   ->  cap += RAMP*dt   (up to TAU_MAX)
#      moving freely      ->  cap decays toward TAU_MIN
#
#  Free motion therefore happens at the lowest torque that actually moves the
#  finger, and only a real obstruction drives the cap to the ceiling.
#
#  CONTACT then means something unambiguous:
#
#      cap at ceiling  AND  still not moving  AND  not against a joint stop
#      AND  this joint has already demonstrated free motion this run
#
#  That last clause is what v2 lacked.  A joint that never moved at all is
#  not evidence of an object -- it is evidence of a jam, and v2 counted it as
#  a grasp.  A false success is worse than a failure.
#
#  ---------------------------------------------------------------------------
#  FIX 2 -- MEASURE THE THUMB INSTEAD OF ARGUING ABOUT IT
#  ---------------------------------------------------------------------------
#  --freetest drives each digit alone, in free space, at full TAU_MAX, and
#  reports how far it actually travels.  It also sweeps thumb_cmc_abd to find
#  an abduction angle at which the thumb is free rather than wedged.
#
#  Run it with NO BOX in the scene.  30 seconds, and it ends the guessing.
#
#  ---------------------------------------------------------------------------
#  FORCE BUDGET  (why TAU_MAX = 0.16 N.m is still gentle)
#  ---------------------------------------------------------------------------
#      tip force            0.16 / 0.054      = 2.96 N
#      friction hold        2 x 1.5 x 2.96    = 8.9 N
#      box weight (30 g)                      = 0.294 N        -> 30x margin
#  The ramp means this ceiling is only reached against a real obstruction,
#  so free-space closing stays near TAU_MIN and the box is not flicked.
#
#  ---------------------------------------------------------------------------
#  USAGE
#  ---------------------------------------------------------------------------
#     python3 ~/gs_grasp_v3.py --freetest              # NO BOX. do this first
#     python3 ~/gs_grasp_v3.py --run --pose "0.00,1.04,2.02,-0.06"
#
#     --thumb-abd 0.45     thumb abduction to hold during the grasp
#     --no-thumb           grasp with fingers against the palm only
#     --tau-max 0.16       ceiling
#
#  Reuses ~/gs_arm_cal.txt from v2 --calibrate.  Nothing else may publish to
#  /hand_controller/commands:   pkill -f gs_teleop_vm.py
# =============================================================================

import argparse
import math
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy,
                       QoSReliabilityPolicy, QoSHistoryPolicy)
from std_msgs.msg import String, Float64MultiArray
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

FINGERPRINT = "GS_GRASP_V3_20260809"

KP        = 0.6
TAU_MIN   = 0.03
TAU_MAX   = 0.16
TAU_RAMP  = 0.30      # N.m per second while a joint is blocked
TAU_DECAY = 0.20      # N.m per second while a joint moves freely
TAU_OPEN  = 0.35

CLOSE_RATE = 0.12
SQUEEZE    = 0.12
LAG_THRESH = 0.05
VEL_THRESH = 0.05
HOLD_TICKS = 8
AT_LIMIT   = 0.02
FREE_PROOF = 0.08     # rad a joint must travel before its stall can mean contact
RATE_HZ    = 50.0

R_MIN, R_MAX = 0.18, 0.50
PALM_ABOVE   = (0.02, 0.14)

DIGITS = ("index", "middle", "ring", "pinky")
SEGS   = ("prox", "mid", "dist")
THUMB  = ("thumb_cmc_flex_joint", "thumb_mcp_joint", "thumb_ip_joint")
ARM    = ("joint_1", "joint_2", "joint_3", "joint_4")

OPEN_T  = {"prox": -0.20, "mid": 0.05, "dist": 0.05,
           "thumb_cmc_flex_joint": 0.10, "thumb_mcp_joint": 0.05,
           "thumb_ip_joint": 0.05}
CLOSE_T = {"prox": 1.10, "mid": 1.10, "dist": 0.80,
           "thumb_cmc_flex_joint": 1.10, "thumb_mcp_joint": 0.90,
           "thumb_ip_joint": 0.70}


def banner(m):
    print()
    print("=" * 72)
    print(f"  {m}")
    print("=" * 72)


class G(Node):
    def __init__(self, a):
        super().__init__("gs_grasp_v3")
        self.a = a
        self.order, self.lim = [], {}
        self.pos, self.vel = {}, {}
        self.urdf = False
        self.cap = {}
        self.free = {}          # rad of travel demonstrated this run
        self.tf = None
        self.bf = self.pf = None

        L = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/robot_description", self._u, L)
        self.create_subscription(JointState, "/joint_states", self._j, 10)
        self.ph = self.create_publisher(Float64MultiArray,
                                        "/hand_controller/commands", 10)
        self.pa = self.create_publisher(JointTrajectory,
                                        "/arm_controller/joint_trajectory", 10)

    def _u(self, m):
        if self.urdf:
            return
        try:
            r = ET.fromstring(m.data)
        except ET.ParseError:
            return
        for j in r.findall("joint"):
            if j.get("type") not in ("revolute", "prismatic"):
                continue
            l = j.find("limit")
            if l is None:
                continue
            try:
                self.lim[j.get("name")] = (float(l.get("lower", "0")),
                                           float(l.get("upper", "0")))
            except (TypeError, ValueError):
                pass
        self.urdf = True

    def _j(self, m):
        for i, n in enumerate(m.name):
            if i < len(m.position):
                self.pos[n] = m.position[i]
            if i < len(m.velocity):
                self.vel[n] = m.velocity[i]

    def spin(self, s):
        t = time.time()
        while time.time() - t < s and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def setup(self):
        banner(f"gs_grasp_v3   {FINGERPRINT}")
        print("  waiting for topics ", end="", flush=True)
        t = time.time()
        while time.time() - t < 20 and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.urdf and self.pos:
                break
        print()
        if not (self.urdf and self.pos):
            print("  [BAD] /robot_description or /joint_states never arrived")
            return False
        o = subprocess.run(["ros2", "param", "get", "/hand_controller",
                            "joints"], capture_output=True, text=True,
                           timeout=15).stdout
        if "[" not in o:
            print("  [BAD] no /hand_controller")
            return False
        self.order = [s.strip().strip("'\"")
                      for s in o[o.index("[") + 1:o.rindex("]")].split(",")
                      if s.strip()]
        print(f"  [ok] {len(self.order)} joints, urdf {len(self.lim)}, "
              f"states {len(self.pos)}")
        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.spin(2.0)
        for b in ("world", "base_link", "base"):
            for p in ("palm", "palm_link", "hand_root"):
                try:
                    self.tf.lookup_transform(b, p, rclpy.time.Time())
                    self.bf, self.pf = b, p
                    print(f"  [ok] tf {b} -> {p}")
                    return True
                except Exception:
                    continue
        print("  [warn] no palm frame; --freetest still works")
        return True

    def palm(self):
        try:
            t = self.tf.lookup_transform(self.bf, self.pf,
                                         rclpy.time.Time()).transform.translation
            return (t.x, t.y, t.z)
        except Exception:
            return None

    # ------------------------------------------------------------- utilities
    def clamp(self, n, q):
        lo, hi = self.lim.get(n, (-9e9, 9e9))
        return max(lo + 0.005, min(hi - 0.005, q))

    def at_stop(self, n):
        lo, hi = self.lim.get(n, (-9e9, 9e9))
        q = self.pos.get(n, 0.0)
        return (q - lo) < AT_LIMIT or (hi - q) < AT_LIMIT

    def tgt(self, table, thumb=True):
        t = {}
        for d in DIGITS:
            for s in SEGS:
                n = f"{d}_{s}_joint"
                if n in self.order:
                    t[n] = self.clamp(n, table[s])
            n = f"{d}_abd_joint"
            if n in self.order:
                t[n] = self.clamp(n, 0.0)
        if thumb and not self.a.no_thumb:
            for n in THUMB:
                if n in self.order and n in table:
                    t[n] = self.clamp(n, table[n])
        if "thumb_cmc_abd_joint" in self.order:
            t["thumb_cmc_abd_joint"] = self.clamp("thumb_cmc_abd_joint",
                                                  self.a.thumb_abd)
        return t

    def tick(self, tg, dt, adapt=True, fixed=None):
        """One control tick with the per-joint adaptive cap."""
        data = [0.0] * len(self.order)
        for i, n in enumerate(self.order):
            if n not in tg:
                continue
            q = self.pos.get(n, 0.0)
            raw = KP * (tg[n] - q)
            if fixed is not None:
                cap = fixed
            else:
                cap = self.cap.get(n, TAU_MIN)
                if adapt:
                    lag = abs(tg[n] - q)
                    slow = abs(self.vel.get(n, 0.0)) < VEL_THRESH
                    if lag > LAG_THRESH and slow:
                        cap = min(TAU_MAX, cap + TAU_RAMP * dt)
                    else:
                        cap = max(TAU_MIN, cap - TAU_DECAY * dt)
                    self.cap[n] = cap
            data[i] = min(raw, cap) if raw >= 0 else max(raw, -TAU_OPEN)
        m = Float64MultiArray()
        m.data = data
        self.ph.publish(m)

    def hold(self, tg, secs, adapt=True, fixed=None):
        n = int(secs * RATE_HZ)
        for _ in range(n):
            self.tick(tg, 1.0 / RATE_HZ, adapt, fixed)
            rclpy.spin_once(self, timeout_sec=1.0 / RATE_HZ)

    def send_arm(self, q, s=3.0):
        jt = JointTrajectory()
        jt.joint_names = list(ARM)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start = Duration(sec=int(s), nanosec=int((s % 1) * 1e9))
        jt.points = [p]
        self.pa.publish(jt)

    # ------------------------------------------------------------- freetest
    def freetest(self):
        banner("FREE MOTION TEST -- remove any box from the scene first")
        print("  Each digit is driven alone, in free space, at the full")
        print(f"  {TAU_MAX} N.m ceiling.  Travel is measured, not assumed.")
        print()
        groups = [(d, [f"{d}_{s}_joint" for s in SEGS]) for d in DIGITS]
        groups.append(("thumb", list(THUMB)))

        print(f"  {'digit':<10}{'joint':<24}{'start':>8}{'end':>8}"
              f"{'travel':>9}   verdict")
        results = {}
        for name, joints in groups:
            op = self.tgt(OPEN_T)
            self.hold(op, 2.0, adapt=False, fixed=TAU_OPEN)
            q0 = {n: self.pos.get(n, 0.0) for n in joints if n in self.order}
            cl = dict(op)
            for n in joints:
                if n in self.order:
                    key = n.split("_")[1] if not n.startswith("thumb") else n
                    cl[n] = self.clamp(n, CLOSE_T.get(key, CLOSE_T.get(n, 1.0)))
            self.hold(cl, 3.0, adapt=False, fixed=TAU_MAX)
            tot = 0.0
            for n in joints:
                if n not in self.order:
                    continue
                q1 = self.pos.get(n, 0.0)
                tr = abs(q1 - q0[n])
                tot += tr
                v = ("JAMMED" if tr < 0.02 else
                     "stiff" if tr < 0.15 else "free")
                if self.at_stop(n):
                    v += " AT-STOP"
                print(f"  {name:<10}{n:<24}{q0[n]:>8.3f}{q1:>8.3f}"
                      f"{tr:>9.3f}   {v}")
            results[name] = tot
            print()
        self.hold(self.tgt(OPEN_T), 2.0, adapt=False, fixed=TAU_OPEN)

        banner("THUMB ABDUCTION SWEEP")
        print("  If the thumb is wedged, a different abduction may free it.")
        print(f"  {'abd':>7}{'ip travel':>12}{'mcp travel':>12}"
              f"{'flex travel':>13}")
        best, bt = None, -1.0
        for abd in (-0.5, -0.25, 0.0, 0.25, 0.5):
            if "thumb_cmc_abd_joint" not in self.order:
                break
            base = self.tgt(OPEN_T)
            base["thumb_cmc_abd_joint"] = self.clamp("thumb_cmc_abd_joint",
                                                     abd)
            self.hold(base, 2.0, adapt=False, fixed=TAU_OPEN)
            q0 = {n: self.pos.get(n, 0.0) for n in THUMB if n in self.order}
            cl = dict(base)
            for n in THUMB:
                if n in self.order:
                    cl[n] = self.clamp(n, CLOSE_T[n])
            self.hold(cl, 2.5, adapt=False, fixed=TAU_MAX)
            tr = {n: abs(self.pos.get(n, 0.0) - q0[n]) for n in q0}
            tot = sum(tr.values())
            print(f"  {abd:>7.2f}"
                  f"{tr.get('thumb_ip_joint', 0):>12.3f}"
                  f"{tr.get('thumb_mcp_joint', 0):>12.3f}"
                  f"{tr.get('thumb_cmc_flex_joint', 0):>13.3f}")
            if tot > bt:
                bt, best = tot, abd
        print()
        if bt > 0.20:
            print(f"  BEST: --thumb-abd {best:.2f}  (total travel "
                  f"{bt:.3f} rad)")
            print(f"  Use it:  python3 ~/gs_grasp_v3.py --run "
                  f"--thumb-abd {best:.2f} --pose \"{self.a.pose}\"")
        else:
            print(f"  The thumb barely moves at ANY abduction "
                  f"(best {bt:.3f} rad).")
            print("  It is mechanically wedged -- the known geometry defect")
            print("  where the thumb sits on the wrong side of the palm.")
            print("  Do not fight it under deadline.  Grasp without it:")
            print(f"      python3 ~/gs_grasp_v3.py --run --no-thumb "
                  f"--pose \"{self.a.pose}\"")
            print("  Four fingers curling onto the palm is a power grasp and")
            print("  works well for a small light cube; it just is not a")
            print("  thumb-opposed precision pinch.")
        self.hold(self.tgt(OPEN_T), 1.5, adapt=False, fixed=TAU_OPEN)
        return 0

    # ------------------------------------------------------------------ cage
    def cage(self):
        start = self.tgt(OPEN_T)
        goal = self.tgt(CLOSE_T)
        q0 = {n: self.pos.get(n, 0.0) for n in goal}
        self.cap = {n: TAU_MIN for n in goal}
        self.free = {n: 0.0 for n in goal}
        span = max((abs(goal[n] - start[n]) for n in goal), default=1.0)
        steps = max(20, int((span / CLOSE_RATE) * RATE_HZ))
        cnt = {n: 0 for n in goal}
        contact = set()
        dt = 1.0 / RATE_HZ
        prev = dict(q0)

        print("  closing (torque ramps only where something blocks) ",
              end="", flush=True)
        for k in range(steps):
            a = (k + 1) / steps
            cur = {n: start[n] + a * (goal[n] - start[n]) for n in goal}
            self.tick(cur, dt, adapt=True)
            rclpy.spin_once(self, timeout_sec=dt)
            for n in goal:
                q = self.pos.get(n, 0.0)
                self.free[n] += abs(q - prev.get(n, q))
                prev[n] = q
                blocked = (abs(cur[n] - q) > LAG_THRESH
                           and abs(self.vel.get(n, 0.0)) < VEL_THRESH
                           and self.cap.get(n, 0) >= TAU_MAX * 0.95
                           and not self.at_stop(n)
                           and self.free[n] >= FREE_PROOF)
                cnt[n] = cnt[n] + 1 if blocked else 0
                if cnt[n] >= HOLD_TICKS:
                    contact.add(n)
            if k % 25 == 0:
                print(".", end="", flush=True)
            dg = {n.split("_")[0] for n in contact if not n.startswith("thumb")}
            need_thumb = not self.a.no_thumb
            if len(dg) >= 2 and (not need_thumb
                                 or any(n in contact for n in THUMB)):
                print(f" CONTACT ({len(dg)} digits"
                      f"{' + thumb' if need_thumb else ''})")
                return cur, contact
        print(" closed fully")
        return goal, contact

    def run(self):
        pose = [float(v) for v in self.a.pose.split(",")]
        banner("P1  ARM")
        self.send_arm(pose, 3.0)
        self.spin(4.5)
        for j, v in zip(ARM, pose):
            print(f"    {j:<10} cmd {v:+.3f}  meas "
                  f"{self.pos.get(j, float('nan')):+.3f}")

        banner("P2  PALM")
        p = self.palm()
        if p is None:
            print("  [BAD] tf failed")
            return 1
        r = math.hypot(p[0], p[1])
        gap = p[2] - 0.020
        print(f"  palm ({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f})  r={r:.3f}"
              f"  gap above box top {gap:.3f}")
        if not (R_MIN <= r <= R_MAX and PALM_ABOVE[0] <= gap <= PALM_ABOVE[1]):
            print("  [BAD] outside reach band or wrong height. Re-solve.")
            return 1
        print("  [ok]")

        banner("P3  SPAWN")
        rr = subprocess.run(["ros2", "run", "ros_gz_sim", "create", "-file",
                             os.path.expanduser(self.a.box), "-name",
                             "pick_box", "-x", f"{p[0]:.3f}", "-y",
                             f"{p[1]:.3f}", "-z", "0.010"],
                            capture_output=True, text=True, timeout=30)
        print("  " + (rr.stdout or rr.stderr).strip().replace("\n", "\n  "))
        self.spin(2.0)

        banner("P4  OPEN")
        self.hold(self.tgt(OPEN_T), 2.5, adapt=False, fixed=TAU_OPEN)

        banner("P5  CLOSE")
        held, contact = self.cage()
        print("  " + "-" * 62)
        print(f"  {'joint':<24}{'angle':>8}{'travel':>9}{'cap':>8}"
              f"{'contact':>9}")
        for d in DIGITS:
            for s in SEGS:
                n = f"{d}_{s}_joint"
                if n in self.free:
                    print(f"  {n:<24}{self.pos.get(n, 0):>8.3f}"
                          f"{self.free[n]:>9.3f}{self.cap.get(n, 0):>8.3f}"
                          f"{str(n in contact):>9}")
        for n in THUMB:
            if n in self.free:
                print(f"  {n:<24}{self.pos.get(n, 0):>8.3f}"
                      f"{self.free[n]:>9.3f}{self.cap.get(n, 0):>8.3f}"
                      f"{str(n in contact):>9}")
        print("  " + "-" * 62)

        dg = {n.split("_")[0] for n in contact if not n.startswith("thumb")}
        if len(dg) < 2:
            banner("RESULT: NO GRASP")
            jam = [n for n, f in self.free.items() if f < FREE_PROOF]
            if jam:
                print(f"  {len(jam)} joints never moved {FREE_PROOF} rad, so")
                print("  their stalls cannot count.  Run --freetest.")
            else:
                print("  Fingers moved freely and nothing blocked them: the")
                print("  box is not between them.  Check Gazebo.")
            return 2

        banner("P6  SQUEEZE")
        sq = {n: self.clamp(n, v + SQUEEZE) for n, v in held.items()}
        self.hold(sq, 1.5, adapt=False, fixed=TAU_MAX)

        banner("P7  LIFT")
        lift = list(pose)
        lift[1] = pose[1] - 0.25
        self.send_arm(lift, 2.5)
        t0 = time.time()
        while time.time() - t0 < 4.5 and rclpy.ok():
            self.tick(sq, 1.0 / RATE_HZ, adapt=False, fixed=TAU_MAX)
            rclpy.spin_once(self, timeout_sec=1.0 / RATE_HZ)

        banner("P8  VERIFY")
        good = 0
        for n in sorted(sq):
            if n.endswith("abd_joint"):
                continue
            lag = abs(sq[n] - self.pos.get(n, 0.0))
            ok = lag > LAG_THRESH and not self.at_stop(n) \
                and self.free.get(n, 0) >= FREE_PROOF
            good += 1 if ok else 0
            if lag > LAG_THRESH:
                print(f"    {n:<24} lag {lag:+.3f}"
                      f"{'  AT-STOP (ignored)' if self.at_stop(n) else ''}")
        print()
        if good >= 3:
            print(f"  HELD -- {good} joints blocked clear of any stop, having")
            print("  moved freely earlier.  The box is in the hand.")
            return 0
        print(f"  DROPPED -- only {good} qualifying joints.")
        return 3


def main():
    global TAU_MAX
    ap = argparse.ArgumentParser()
    ap.add_argument("--freetest", action="store_true")
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--pose", default="0.00,1.04,2.02,-0.06")
    ap.add_argument("--box", default="~/pick_box.sdf")
    ap.add_argument("--thumb-abd", type=float, default=0.45)
    ap.add_argument("--no-thumb", action="store_true")
    ap.add_argument("--tau-max", type=float, default=TAU_MAX)
    a = ap.parse_args()

    if not (a.freetest or a.run):
        print(f"\n  gs_grasp_v3  {FINGERPRINT}\n")
        print("  Remove any box from Gazebo, then:\n")
        print("      python3 ~/gs_grasp_v3.py --freetest\n")
        print("  It measures how far each digit can actually travel and")
        print("  tells you whether the thumb is usable.\n")
        return 0

    TAU_MAX = a.tau_max

    rclpy.init()
    n = G(a)
    try:
        rc = 1
        if n.setup():
            rc = n.freetest() if a.freetest else n.run()
    except KeyboardInterrupt:
        rc = 130
    finally:
        try:
            z = Float64MultiArray()
            z.data = [0.0] * max(1, len(n.order))
            n.ph.publish(z)
            time.sleep(0.2)
        except Exception:
            pass
        n.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return rc


if __name__ == "__main__":
    sys.exit(main())
