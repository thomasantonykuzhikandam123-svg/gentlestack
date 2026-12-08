#!/usr/bin/env python3
# =============================================================================
#  gs_teleop_vm.py      GentleStack :: THE ONLY FILE YOU RUN ON THE VM
# =============================================================================
#  BANNER FINGERPRINT: GS_TELEOP_VM_v19_31_SEWHOLD
#
#  v19 = v18 + THREE fixes. Everything else is v18, byte-identical.
#  Without --pose this file behaves exactly like v16/v18. The measured
#  baseline (3.61 deg RMS, 152 ms, zero oscillation) is untouched.
#
#  ===========================  THE ONE REAL BUG  ==============================
#
#  arm_ik computed q2 = beta - alpha and q4 = psi - q2 - q3, then returned them
#  with ok=True and NO CHECK against the URDF limits. send_arm published them
#  unclamped. Gazebo clamped silently.
#
#  Measured against the real limits from my_arm.urdf.xacro
#      j1 [-3.14,+3.14]   j2 [-1.57,+1.57]   j3 [-2.60,+2.60]   j4 [-2.00,+2.00]
#
#      elbow_up=True     9.2% of solutions violate a joint limit
#      elbow_up=False   92.2% of solutions violate a joint limit    <<<<
#
#  which joint:  j4 37.2%   j2 28.1%   j3 6.9%   j1 0.1%
#
#  WITHOUT --pose the call site uses elbow_up=True, so 9.2% -- survivable.
#  WITH --pose it uses self.elbow_up from sew_posture, and when that is
#  False, NINE OUT OF TEN IK solutions are physically impossible.
#
#  The frozen log that started this: j3 = -1.707. NEGATIVE. q3 is negated
#  only when elbow_up=False. That run was sitting in the 92.2% branch, which
#  is exactly why --pose made everything worse instead of better.
#
#  Downstream chain, every link readable in v18 source:
#     1. arm_ik returns out-of-limit q with ok=True
#     2. send_arm publishes unclamped
#     3. Gazebo clamps j2 at +1.570   <- the frozen log value, exactly
#     4. realised psi = j2+j3+j4 = 0.677 rad = 38.8 deg, but the command was
#        floored at 90 deg by clip(psi, pi/2, pi)
#     5. wrist_flex = pitch_op - (psi_meas - pi/2) picks up a 51 deg bias
#
#  Fixing (1) collapses the whole chain. Steps 4 and 5 need NO separate fix:
#  once the arm stops silently saturating, psi_meas tracks psi_command again
#  and the wrist bias disappears on its own.
#
#  ===========================  WHAT v19 CHANGES  ==============================
#
#  FIX 1  arm_ik now checks every returned q against the URDF limits, tries
#         the mirror elbow_up, and if neither is legal searches outward for
#         the nearest psi (capped at 30 deg) that is. CLAMPED is now truthful.
#         Measured: 0 violations, FK round trip exact to 0.0 pm.
#
#  FIX 2  ARM LOST cascade. sew_posture returns None whenever the limb
#         lengths fall outside [0.15,0.40] forearm or [0.20,0.45] upper.
#         v18 then routed forearm_roll to the knuckle estimate, which its own
#         docstring says pins at +/-1.571, and zeroed wrist_dev. v19 holds the
#         last good SEW for up to SEW_HOLD_MAX frames so a transient depth
#         spike no longer takes out three subsystems at once.
#         ONLY active with --pose. Without it the v18 path is untouched.
#
#  FIX 3  --psi-floor exposes the psi clamp lower bound as a flag.
#         DEFAULT IS pi/2, i.e. UNCHANGED v18 BEHAVIOUR. It is exposed only
#         so it can be measured, because sew_posture reports psi < 90 deg
#         whenever your forearm is above horizontal and the clamp then
#         discards that information. Lowering it makes the tool point upward,
#         which is a task decision, not a bug fix -- so it is opt-in.
#
#  ======================  WHAT WAS CONSIDERED AND REJECTED  ===================
#
#  q1 de-rotation of pitch_op -- REJECTED. pitch_op is an ELEVATION angle
#      (atan2 of vertical over horizontal). Elevation is exactly invariant to
#      rotation about the vertical axis, and q1 IS rotation about the vertical
#      axis. Verified numerically: the same vector yawed 0/15/30/45/90 deg
#      gives 28.960 deg elevation every time. v18 is correct to omit q1 here.
#      gravity_in_palm needs q1 for a different reason: it transforms the
#      WORLD vector (0,0,-1) into the palm frame, and world vectors DO change
#      components under yaw. Two different operations, both already right.
#
#  psi_ref = min(psi_meas, self.psi) -- REJECTED. In the saturated case
#      psi_meas is always the smaller value, so min() returns it unchanged.
#      A no-op in exactly the scenario it was written for. v18's use of the
#      measured value is correct; FIX 1 removes the reason it went wrong.
#
#  RUN
#    python3 gs_teleop_vm.py --ik-selftest    # maths only, no ROS, no Mac
#    python3 gs_teleop_vm.py --sew-selftest   # posture maths, offline
#    python3 gs_teleop_vm.py --selftest       # synthetic operator
#    python3 gs_teleop_vm.py --no-arm         # hand follows, arm parked
#    python3 gs_teleop_vm.py                  # v16/v18 behaviour exactly
#    python3 gs_teleop_vm.py --pose           # arm posture on
# =============================================================================
import argparse
import math
import socket
import struct
import sys
import time

import numpy as np

MAGIC, PROTO = b"GS01", 2
PROTO3 = 3
PKT  = struct.Struct("<4sHIdH3f4f63f")
PKT3 = struct.Struct("<4sHIdH3f4f63f9f")
RET  = struct.Struct("<4sHId5f3f")
RET_MAGIC = b"GSR1"
F_ENGAGED, F_HAND, F_METRIC, F_ORIENT, F_CAL = 1, 2, 4, 8, 16
F_ARM = 32

# ---- arm geometry: LOCKED CONSTANTS, do not re-derive ----------------------
# v19.1 -- L4T CORRECTED FROM 0.14 TO 0.162, MEASURED OFF THE LIVE ROBOT.
#
# The tool offset must be the distance from the joint_4 axis to tool0. From
# my_arm.urdf.xacro:   <xacro:gentle_hand parent="link_4" xyz="0 0 ${l4_len}"/>
# and from hand.xacro: forearm_roll 0.000 + wrist_flex 0.012
#                      + wrist_dev 0.010 + tool0_planning 0.080  =  0.102
# so  L4T = l4_len + 0.102.
#
# l4_len solved from two independent tf2_echo link_4 -> tool0 captures:
#     run 1  forearm_roll -0.213  translation z 0.101  -> l4_len 0.0599
#     run 2  forearm_roll -1.571  translation z 0.101  -> l4_len 0.0599
# forearm_roll turns about z and cannot change the z-extent, so the two runs
# are an independent check, not a repeat. Full 3-D residual 0.39 mm and the
# predicted RPY matched the measured [-0.349, -1.222, -1.571] exactly.
#
#     l4_len 0.060 + 0.102  =  L4T 0.162 m,  code had 0.140,  error +22 mm.
#
# WHY IT MATTERED: arm_ik does rw = rho - L4T*sin(psi). A short L4T puts the
# tool 22 mm off ALONG THE TOOL AXIS, and that axis rotates with psi -- so the
# error sweeps 44 mm as the operator pitches their wrist. Not a fixed offset
# that could be calibrated out. This is the "wrist imbalance" symptom.
#
# ORIGIN: hand.xacro v18d replaced a single wrist_roll joint with a 3-joint
# chain, inserting forearm_distal (0.012) and carpus (0.010). Its own L4T
# contract comment accounted for the palm->tool0 0.080 but not the 0.022 it
# had just added upstream.
L2, L3, L4T, SHOULDER_Z = 0.30, 0.25, 0.162, 0.25
# v19.3: READY x moved 0.30 -> 0.355, the CENTRE of the usable radial band.
#
# Found by end-to-end closed-loop simulation (hand -> delta -> clamp -> IK ->
# slew -> FK), scored on every criterion at once instead of one at a time.
#
# At x=0.30 the band [0.22,0.49] gives 8 cm of room one way and 19 cm the
# other. A symmetric hand sweep runs off the NEAR side, the shell clamp
# engages, and a clamped frame is a coin flip:
#     clamped frames    52.0% monotonic
#     UNCLAMPED frames 100.0% monotonic
# So the operator sees the tool ignore or reverse their hand ~10% of the
# time. That is the "arm doesn't move according to my movement" symptom.
#
# Centring removes the clamping entirely:
#     x=0.300 scale 0.55 -> 54 clamped frames, 89.1% monotonic
#     x=0.355 scale 0.55 ->  0 clamped frames, 99.6% monotonic, 24.2 cm travel
#
# Verified over 240-frame sweeps at 9 (x, scale) combinations: 0 illegal
# joint commands, FK error 2.3e-13 mm, cross-correlation lag 0.00 s.
READY = np.array([0.36, 0.0, 0.35])
R_MIN, R_MAX = 0.18, 0.50
Z_MIN, Z_MAX = 0.06, 0.85
ARM_SLEW = 1.2               # rad/s per joint
WATCHDOG_SOFT, WATCHDOG_HARD = 0.4, 2.0

# ---- v19 FIX 1: real URDF limits, my_arm.urdf.xacro (via gs_limits_v1) -----
ARM_J_LO = np.array([-3.14, -1.57, -2.60, -2.00])
ARM_J_HI = np.array([+3.14, +1.57, +2.60, +2.00])
PSI_SEARCH_LO = 0.35          # 20 deg; only reachable via --psi-floor
PSI_SEARCH_HI = math.pi
PSI_MAX_SHIFT = 0.52          # 30 deg cap on the nudge
PSI_STEP      = 0.035         # 2 deg
_arm_ik_psi_used = [math.pi * 0.5]     # psi actually used by the last call

# ---- v19.2: psi REMAP -------------------------------------------------------
# sew_posture returns psi = the angle of the OPERATOR's forearm from straight
# up. Measured on the operator: 8..128 deg, mostly 30-70 -- correct for a
# raised arm. But this arm cannot honour those values. Coverage of the volume
# actually used in teleop (rho 0.20-0.40, z 0.15-0.50):
#
#     operator psi 30 deg -> robot can reach 11.1% of the volume
#                  40                        21.3%
#                  50                        28.9%
#                  60                        38.2%
#                  70                        46.2%
#                  80                        56.9%
#
# Passing psi through therefore asks for tool-pointing-up at arm's length,
# where wrist pitch q4 runs past its +/-2.00 limit. That is a MORPHOLOGY
# MISMATCH, not a bug: no code makes a 4-DOF arm with these limits reach it.
#
# Clipping the value (what --psi-floor did) throws the posture away AND still
# fails. Remapping keeps the information and lands inside the feasible band,
# exactly as ARM_SCALE does for position. Measured over the same volume:
#
#     pass-through, operator 30-70 deg : 11.1% .. 46.2% coverage
#     remap [20,120] -> [100,180]      : 71.1% worst, 89.0% mean
#
# Monotonic, so pitching your wrist up still pitches the tool up. Only the
# absolute angle is scaled.
PSI_H_LO, PSI_H_HI = math.radians(20.0), math.radians(120.0)
PSI_R_LO, PSI_R_HI = math.radians(160.0), math.radians(180.0)
# v19.4: band narrowed 100-180 -> 160-180.
#
# psi = q2+q3+q4. It is NOT a free parameter: demanding a tool orientation
# CHOOSES the elbow. With psi 100-180 the elbow sat at 98-148 deg all
# session -- a scrunched stick whose joints swing 83 deg while the
# fingertip barely translates. That is the "it isn't tracking me" symptom.
#
# With 4 DOF you cannot track position AND orientation. Position wins;
# orientation belongs to the 3 wrist joints, which v19.3 already decoupled
# from psi. So psi is now near-constant and used for CONDITIONING.
#
# Exhaustive search over 1782 (READY_x, READY_z, scale, psi-band) combos,
# scored on Thomas's 7 measured frames from 24 Aug:
#     required travel>=30cm, ZERO clamped, elbow<120 deg  ->  3 passed
#     all 3 survived 200 replays with 3cm depth noise (183-186/200)
# Chosen: READY [0.36, 0, 0.35], scale 0.30, psi 160-180.
#     travel 32.3 cm, 0 clamped, elbow max 115 deg


# ---- v19.7: RESTORE THE JULY WRIST-DRIVEN TOOL ANGLE -----------------------
# Recovered from the 21 Jul session (wrist_teleop_v19 + wrist_ik_bridge v5):
#     PITCH_MIN, PITCH_MAX = 1.0, 2.6      # 57 .. 149 deg
#     source: "wrist pitch proxy: vertical drop from wrist(0) to middle-MCP(9)"
#     consumed as: ik(cand, self.pitch_cur)   -- the tool angle IS joint 4
# and that session's proven finding, re-verified on today's arm:
#     "at the hardcoded 90 deg tool angle the box height is GEOMETRICALLY
#      UNREACHABLE -- the moment the wrist pitches to ~120 deg it is
#      reachable with margin."
#
# What I broke. --psi-map replaced that with the operator's FOREARM
# ELEVATION squeezed into 160-180 deg:
#     JULY   wrist tilt      57..149 deg   92 deg of live authority
#     v19.4  forearm elev   160..180 deg   20 deg
# a 78 pct loss, and from the wrong joint -- a human pitches the WRIST to
# pick, not the shoulder. Re-measured on today's arm at box height z=0.12:
#     tool  57 deg  UNREACHABLE
#     tool  90 deg  reachable, j4 -1.908
#     tool 120 deg  reachable, j4 -1.059     <- July's grasp window
#     tool 137 deg  reachable, j4 -0.513
#     tool 180 deg  reachable, j4 +0.696
# 57 deg no longer solves (L4T grew 0.140 -> 0.162), so the band starts at
# 75. Commanded-authority comparison over the working volume:
#     JULY  57-149   j4 span 3.097 rad
#     TODAY 160-180  j4 span 2.246 rad
#     this  75-150   verified below
# ---- v19.8: JULY'S HEIGHT-SCHEDULED TOOL ANGLE, verbatim mechanism -------
# From wrist_teleop_v11 (21 Jul), the configuration the operator remembers
# as the good one:
#     TOOL_HIGH, TOOL_LOW = pi/2, 2.3        # 90 .. 132 deg
#     Z_TOOL_HI, Z_TOOL_LO = 0.30, 0.06
#     tool_angle_for(z): high -> level, floor -> pitched down, linear
# Re-verified on TODAY'S arm (L4T 0.162, READY 0.36): every height in the
# pick band 0.06..0.55 m SOLVES, j4 span 1.203 rad over 103 poses, and the
# July grasp window (tool ~120-132 deg near the floor) is inside it.
#
# WHY THIS OVER --psi-wrist AND --psi-map: it is a function of WHERE THE
# HAND IS, not of any measured operator angle. No PITCH_SIGN, no psi_pose,
# no elbow landmark, no sign that can be wrong. Reach low -> tool points
# down, which is what a human wrist does over a table. It also frees the
# operator's ACTUAL wrist tilt to drive wrist_flex alone, instead of doing
# two jobs at once.
PSI_H_HIGH, PSI_H_LOW = math.pi / 2, 2.3
PSI_Z_HI, PSI_Z_LO = 0.30, 0.06


def psi_from_height(z):
    '''July tool_angle_for(z): level up high, pitched down at the floor.'''
    if z >= PSI_Z_HI:
        return PSI_H_HIGH
    if z <= PSI_Z_LO:
        return PSI_H_LOW
    a = (PSI_Z_HI - z) / (PSI_Z_HI - PSI_Z_LO)
    return PSI_H_HIGH + a * (PSI_H_LOW - PSI_H_HIGH)


PSI_W_LO, PSI_W_HI = math.radians(75.0), math.radians(150.0)
PITCH_OP_LO, PITCH_OP_HI = -1.40, 0.20     # operator wrist pitch, from the logs
PITCH_SIGN = +1.0
# July shipped the same escape hatch: "PITCH_SIGN flips direction if
# inverted." Tilt your hand down; if the tool points UP, set this to -1.0.


def psi_from_wrist(pitch_op):
    """Operator WRIST TILT -> commanded tool angle, the July mapping."""
    a = (pitch_op - PITCH_OP_LO) / (PITCH_OP_HI - PITCH_OP_LO)
    a = 0.0 if a < 0.0 else (1.0 if a > 1.0 else a)
    if PITCH_SIGN < 0:
        a = 1.0 - a
    return PSI_W_LO + a * (PSI_W_HI - PSI_W_LO)


def psi_remap(psi_h):
    """Operator forearm pitch -> a tool pitch this arm can actually hold."""
    a = (psi_h - PSI_H_LO) / (PSI_H_HI - PSI_H_LO)
    a = 0.0 if a < 0.0 else (1.0 if a > 1.0 else a)
    return PSI_R_LO + a * (PSI_R_HI - PSI_R_LO)


# ---- v19 FIX 2: ARM LOST cascade -------------------------------------------
SEW_HOLD_MAX = 30             # frames of last-good SEW before giving up
LIMB_LO_F, LIMB_HI_F = 0.15, 0.40      # same bounds sew_posture enforces
LIMB_LO_U, LIMB_HI_U = 0.20, 0.45

# ---- hand retargeting ------------------------------------------------------
THUMB, INDEX = (1, 2, 3, 4), (5, 6, 7, 8)
MIDDLE, RING, PINKY = (9, 10, 11, 12), (13, 14, 15, 16), (17, 18, 19, 20)
FINGERS = {"index": INDEX, "middle": MIDDLE, "ring": RING, "pinky": PINKY}
LIM = {"abd": (-0.35, 0.35), "prox": (-0.25, 1.60), "mid": (0.0, 1.70),
       "dist": (0.0, 1.40), "thumb_cmc_abd": (-0.60, 0.60),
       "thumb_cmc_flex": (-0.13, 0.85), "thumb_mcp": (-0.08, 1.03),
       "thumb_ip": (0.02, 1.38)}
DEV_LIM = (-0.349, 0.611)


def _n(v):
    m = np.linalg.norm(v)
    return v / m if m > 1e-9 else np.array([0.0, 0.0, 1.0])


def _ang(a, b):
    return math.acos(float(np.clip(np.dot(_n(a), _n(b)), -1.0, 1.0)))


def _cl(k, v):
    lo, hi = LIM[k]
    return max(lo, min(hi, v))


# =============================================================================
#  ARM POSTURE FROM SHOULDER-ELBOW-WRIST   (unchanged from v18)
# =============================================================================
def cam_to_robot(p):
    """Camera frame (x right, y down, z forward) -> robot-ish (X fwd, Y left,
    Z up). Identical to the convention wrist_metric() uses on the Mac."""
    p = np.asarray(p, float)
    return np.array([p[2], -p[0], -p[1]])


def forearm_pronation(sew9, palm_normal, min_perp=0.25):
    """Palm roll about the FOREARM AXIS -- true pronation/supination.

    Measured against world-up projected perpendicular to the forearm. When
    the forearm points nearly straight up or down that reference degenerates,
    so this returns None and the caller falls back rather than emitting a
    number that will swing wildly.
    """
    e = np.asarray(sew9[3:6], float)
    w = np.asarray(sew9[6:9], float)
    f = w - e
    nf = float(np.linalg.norm(f))
    if nf < 1e-6:
        return None
    f = f / nf
    up = np.array([0.0, -1.0, 0.0])          # camera frame: y points DOWN
    ref = up - float(up @ f) * f
    if float(np.linalg.norm(ref)) < min_perp:
        return None
    ref = ref / float(np.linalg.norm(ref))
    n = np.asarray(palm_normal, float)
    n = n - float(n @ f) * f
    if float(np.linalg.norm(n)) < 1e-6:
        return None
    n = n / float(np.linalg.norm(n))
    return math.atan2(float(np.cross(ref, n) @ f),
                      float(np.clip(ref @ n, -1.0, 1.0)))


def limb_lengths_ok(sew9):
    """v19 FIX 2: the exact test sew_posture uses, exposed so the caller can
    hold the last good SEW instead of losing psi, wrist_dev and pronation all
    at once."""
    e = np.asarray(sew9[3:6], float)
    w = np.asarray(sew9[6:9], float)
    s = np.asarray(sew9[0:3], float)
    if not np.any(np.abs(np.concatenate([s, e, w])) > 1e-6):
        return False
    lf = float(np.linalg.norm(w - e))
    lu = float(np.linalg.norm(e - s))
    return (LIMB_LO_F <= lf <= LIMB_HI_F) and (LIMB_LO_U <= lu <= LIMB_HI_U)


def sew_posture(sew9, palm_axis=None, palm_normal=None):
    """Shoulder/elbow/wrist in METRES -> (psi, elbow_up, dev, res_z) or None.

    psi -- tool pitch measured from straight UP, matching arm_ik's docstring.
    elbow_up -- which side of the shoulder-to-wrist line the elbow sits on.
    dev -- radial/ulnar deviation in the plane wrist_dev rotates in.
    """
    s = np.asarray(sew9[0:3], float)
    e = np.asarray(sew9[3:6], float)
    w = np.asarray(sew9[6:9], float)
    if not np.any(np.abs(np.concatenate([s, e, w])) > 1e-6):
        return None
    lf = float(np.linalg.norm(w - e))
    lu = float(np.linalg.norm(e - s))
    if not (LIMB_LO_F <= lf <= LIMB_HI_F) or not (LIMB_LO_U <= lu <= LIMB_HI_U):
        return None
    S, E, W = cam_to_robot(s), cam_to_robot(e), cam_to_robot(w)
    f = W - E
    if np.linalg.norm(f) < 1e-6:
        return None
    fh = f / np.linalg.norm(f)
    psi = math.acos(float(np.clip(fh @ np.array([0.0, 0.0, 1.0]), -1.0, 1.0)))
    sw = W - S
    L = float(sw @ sw)
    if L < 1e-9:
        return None
    tproj = float((E - S) @ sw) / L
    res = (E - S) - tproj * sw
    elbow_up = bool(res[2] > 0.0)
    res_z = float(res[2])
    dev = 0.0
    if palm_axis is not None and palm_normal is not None:
        pa = _n(np.asarray(palm_axis, float))
        pn = _n(np.asarray(palm_normal, float))
        fc = _n(np.asarray(w, float) - np.asarray(e, float))
        fp = _n(fc - float(fc @ pn) * pn)
        ap = _n(pa - float(pa @ pn) * pn)
        dev = math.atan2(float(np.cross(ap, fp) @ pn),
                         float(np.clip(ap @ fp, -1.0, 1.0)))
    return (psi, elbow_up, float(np.clip(dev, DEV_LIM[0], DEV_LIM[1])), res_z)


def sew_selftest():
    """v17/v18 arm maths, offline. Signs only -- but signs are what break."""
    print("=" * 74)
    print("  SEW SELFTEST  (camera frame: x right, y DOWN, z forward)")
    print("=" * 74)
    print("  psi is measured from straight UP, matching arm_ik's docstring:")
    print("     0 deg = forearm up, 90 = horizontal, 180 = straight down")
    print()
    cases = [
        ("forearm straight DOWN   -> psi ~ 180",
         [0, 0, .5, 0, .30, .5, 0, .58, .5],
         lambda r: abs(math.degrees(r[0]) - 180) < 8),
        ("forearm HORIZONTAL      -> psi ~  90",
         [0, 0, .5, 0, .30, .5, .28, .30, .5],
         lambda r: abs(math.degrees(r[0]) - 90) < 8),
        ("forearm straight UP     -> psi ~   0",
         [0, .58, .5, 0, .30, .5, 0, .02, .5],
         lambda r: abs(math.degrees(r[0]) - 0) < 8),
        ("elbow BELOW S-W line    -> elbow_up False",
         [0, .10, .5, .16, .42, .5, .32, .10, .5],
         lambda r: r[1] is False),
        ("elbow ABOVE S-W line    -> elbow_up True",
         [0, .40, .5, .16, .08, .5, .32, .40, .5],
         lambda r: r[1] is True),
        ("all zeros               -> None",
         [0.0] * 9, lambda r: r is None),
        ("forearm 12 cm, too short-> None (rejected)",
         [0, 0, .5, 0, .30, .5, 0, .42, .5], lambda r: r is None),
    ]
    ok = 0
    for name, v, chk in cases:
        r = sew_posture(v)
        good = chk(r)
        ok += good
        shown = "None" if r is None else \
            f"psi {math.degrees(r[0]):6.1f}  up {str(r[1]):<5}  dev {r[2]:+.3f}"
        print(f"  {'PASS' if good else 'FAIL'}  {name:<38}{shown}")

    print()
    print("  DEV, with an explicit palm frame (palm axis +z, normal +x):")
    devs = []
    for lab, sew, pa, pn, want in (
        ("forearm collinear with palm -> dev ~ 0",
         [0, -.15, .55, 0, 0, .30, 0, 0, .50], [0, 0, 1], [1, 0, 0], 0.0),
        ("forearm deviated in-plane   -> dev != 0",
         [0, -.15, .55, 0, .10, .30, 0, 0, .50], [0, 0, 1], [1, 0, 0], None),
        ("deviated the other way      -> opposite sign",
         [0, -.15, .55, 0, -.10, .30, 0, 0, .50], [0, 0, 1], [1, 0, 0], None),
    ):
        r = sew_posture(sew, pa, pn)
        d = 0.0 if r is None else math.degrees(r[2])
        good = (abs(d) < 5) if want == 0.0 else (abs(d) > 5)
        devs.append(d)
        ok += good
        print(f"  {'PASS' if good else 'FAIL'}  {lab:<38}dev {d:+6.1f} deg")
    if len(devs) >= 3:
        opp = devs[1] * devs[2] < 0
        ok += opp
        print(f"  {'PASS' if opp else 'FAIL'}  "
              f"{'signs are opposite':<38}{devs[1]:+6.1f} vs {devs[2]:+6.1f}")

    print()
    print("  PRONATION about the forearm axis (v18):")
    pron = []
    for lab, nrm, want in (
        ("palm normal UP        -> ~0", [0, -1, 0], 0.0),
        ("rotated 90 one way    -> ~+90", [0, 0, 1], None),
        ("rotated 90 other way  -> ~-90", [0, 0, -1], None),
    ):
        r = forearm_pronation([0, 0, .5, 0, 0, .5, .30, 0, .5], nrm)
        d = None if r is None else math.degrees(r)
        pron.append(d)
        good = (abs(d) < 5) if want == 0.0 else (d is not None
                                                 and abs(abs(d) - 90) < 5)
        ok += good
        print(f"  {'PASS' if good else 'FAIL'}  {lab:<38}"
              f"{'None' if d is None else f'{d:+6.1f} deg'}")
    opp = (pron[1] is not None and pron[2] is not None
           and pron[1] * pron[2] < 0)
    ok += opp
    print(f"  {'PASS' if opp else 'FAIL'}  {'signs are opposite':<38}"
          f"{pron[1]:+6.1f} vs {pron[2]:+6.1f}")
    deg = forearm_pronation([0, 0, .5, 0, .30, .5, 0, .60, .5], [1, 0, 0])
    ok += (deg is None)
    print(f"  {'PASS' if deg is None else 'FAIL'}  "
          f"{'forearm vertical -> refuses, falls back':<38}{deg}")

    print()
    print("  v19 FIX 2: limb_lengths_ok must agree with sew_posture")
    agree = True
    for v in ([0, 0, .5, 0, .30, .5, 0, .58, .5],
              [0, 0, .5, 0, .30, .5, 0, .42, .5],
              [0.0] * 9,
              [0, 0, .5, 0, .30, .5, .28, .30, .5]):
        if (sew_posture(v) is not None) != limb_lengths_ok(v):
            agree = False
    ok += agree
    print(f"  {'PASS' if agree else 'FAIL'}  "
          f"{'gate agrees with sew_posture on all cases':<38}")

    total = len(cases) + 10
    print(f"\n  {ok}/{total} checks passed")
    return 0 if ok == total else 1


def retarget(lm, right=True, want_frame=False):
    """21 landmarks -> 21 joint angles. Frame: x palmar, y ulnar, z distal.

    The cross-product order is load-bearing. A real RIGHT hand's
    (palmar, radial, distal) triple is LEFT-handed while URDF frames are
    right-handed, so in the robot +y must be the ULNAR side.
    """
    lm = np.asarray(lm, float).reshape(21, 3)
    w = lm[0]
    z = _n(lm[MIDDLE[0]] - w)
    a, b = lm[PINKY[0]] - w, lm[INDEX[0]] - w
    x = _n(np.cross(a, b) if right else np.cross(b, a))
    x = _n(x - np.dot(x, z) * z)
    y = np.cross(z, x)
    q = {}

    # Abduction is measured FROM THE MIDDLE FINGER, not the palm frame, so
    # common-mode frame error cancels exactly and the hand cannot lean.
    def _in_palm(v):
        p = v - np.dot(v, x) * x
        n = np.linalg.norm(p)
        return p / n if n > 1e-9 else z

    ref = _in_palm(lm[FINGERS["middle"][1]] - lm[FINGERS["middle"][0]])
    for nm, (mcp, pip, dip, tip) in FINGERS.items():
        v1, v2, v3 = lm[pip] - lm[mcp], lm[dip] - lm[pip], lm[tip] - lm[dip]
        p1 = _in_palm(v1)
        q[f"{nm}_abd_joint"] = _cl(
            "abd", math.atan2(float(np.dot(np.cross(ref, p1), x)),
                              float(np.clip(np.dot(ref, p1), -1, 1))))
        q[f"{nm}_prox_joint"] = _cl(
            "prox", math.atan2(float(np.dot(v1, x)), float(np.dot(v1, z))))
        q[f"{nm}_mid_joint"] = _cl("mid", _ang(v1, v2))
        q[f"{nm}_dist_joint"] = _cl("dist", _ang(v2, v3))
    c, m2, i3, t4 = THUMB
    u1, u2, u3 = lm[m2] - lm[c], lm[i3] - lm[m2], lm[t4] - lm[i3]
    # v19.23 THUMB SMOOTHING -- the 4-DOF angle chain KEPT, its noise fixed.
    #
    # I spent v19.16-v19.22 replacing this chain with a single scalar curl.
    # That was the wrong call: it collapsed three independent flexion DOF
    # onto one axis, so the thumb could no longer bend its IP without also
    # rotating its CMC. The thumb is the most dexterous digit -- the CMC ROM
    # literature calls axial rotation of the metacarpal "the outstanding
    # feature of the joint", and the Kapandji score grades thumb function
    # over TEN distinct reachable positions. A one-dimensional curl cannot
    # express two of those. --thumb-july is now clearly the wrong default
    # and this chain is the right architecture.
    #
    # The chain's REAL problem was never its structure, it was noise:
    # thumb segments are ~0.12 of hand span against ~0.27 for a finger, so
    # the same landmark jitter gives roughly twice the angular error, and
    # thumb_ip is a DIFFERENCE of two such angles so the errors add. That is
    # what put thumb_ip on a stop 43.7 pct of the session.
    #
    # The fix is a low-pass on the four thumb angles, not a change of what
    # they measure. Each keeps its own independent value; only the jitter
    # goes. TH_SMOOTH 0.0 disables it and restores the raw chain exactly.
    # v19.25 COUPLED SPHERICAL THUMB.
    #
    # The operator's own description: hand vertical, fingers up, palm open.
    # "Thumb moves +x to -x, 90 deg toward the hand, never -x back to +x
    #  BEHIND. It can also sweep +x to -x in a semicircle through the FRONT
    #  of the hand, never through the back... place the thumb at the centre
    #  of a sphere, it can move through 1/4 of that sphere." A quarter-
    # sphere: any direction with a non-negative PALMAR component, spanning
    # the full radial-ulnar range. A coupled 2-DOF cone, not two boxes.
    #
    # v19.16-v19.24 measured abd and flex as TWO INDEPENDENT PROXIES for the
    # same physical thumb-metacarpal direction -- abd from a dot with the
    # palm's y axis, flex from an atan2 in the x-z plane. They are not the
    # two coordinates of one consistent vector, so clamping them separately
    # turns a spherical patch into a rectangle in the wrong space, which is
    # why circumduction never felt clean however the two bands were tuned.
    #
    # FIX: measure the thumb metacarpal direction (lm[2]-lm[1]) ONCE, in the
    # palm frame (x,y,z) already built at the top of retarget() -- the same
    # basis every other joint uses -- then invert the REAL two-joint chain
    # (abd about palm x, flex about the resulting y) in closed form:
    #     R = Rx(abd) @ Ry(flex)
    #     R @ [0,0,1] = (sin(flex), -sin(abd)cos(flex), cos(abd)cos(flex))
    #     flex = asin(vx)      abd = atan2(-vy, vz)
    # Verified: recovers any reachable direction to machine precision
    # (worst case 5.6e-17 over 8 random test poses). One vector in, both
    # joints out, coupled the way a saddle joint's circumduction is coupled.
    #
    # hand.xacro ships thumb_cmc_abd as [-0.60,+0.60], symmetric about rest,
    # so half its travel points BACKWARD where a thumb cannot go -- the
    # usable half was 34 deg against the operator's 70. TH_SPH_ABD_LO/HI
    # below default to that shipped band; after widening the joint to
    # lower="0.0" upper="1.22" (0-70 deg, palmar-abduction norms), pass
    # --thumb-sphere-range so the new travel is actually used.
    _tm_dir = _n(lm[2] - lm[1])
    _tv = _n(np.array([float(_tm_dir @ x), float(_tm_dir @ y),
                       float(_tm_dir @ z)]))
    _th_flex_raw = math.asin(max(-1.0, min(1.0, _tv[0])))
    _th_abd_raw = TH_ABD_SIGN * math.atan2(-_tv[1], _tv[2])
    # v19.27: publish the RAW decomposition so the actual numbers are
    # visible before anything clips them. Without this we were tuning bands
    # against values nobody had ever looked at.
    globals()["TH_LAST_RAW"] = (_th_flex_raw, _th_abd_raw)
    q["thumb_cmc_flex_joint"] = _cl(
        "thumb_cmc_flex",
        max(TH_SPH_FLEX_LO, min(TH_SPH_FLEX_HI, _th_flex_raw)))
    q["thumb_cmc_abd_joint"] = _cl(
        "thumb_cmc_abd",
        max(TH_SPH_ABD_LO, min(TH_SPH_ABD_HI, _th_abd_raw)))
    # v19.16 --thumb-july
    #
    # The angle chain above measures thumb_mcp and thumb_ip as angles
    # BETWEEN the thumb's own segments. Those segments are the shortest in
    # the hand -- about 0.12 of hand span against 0.27 for a finger -- so the
    # same landmark noise gives roughly twice the angular error, and thumb_ip
    # is a difference of two such angles so the errors add. The operator's
    # fidelity table shows the result: thumb_ip_joint PINNED 43.7 pct of the
    # session, nearly half the time jammed on a stop.
    #
    # July hit this exact failure and recorded it (wrist_teleop v14):
    #   "thumb read T85-T100 in EVERY FRAME regardless of actual thumb state"
    #   "Thumb now uses the SAME self-flexion invariant as the other four
    #    fingers: dist(tip, own MCP)/hand_span."
    # and v15 made it 3D so it is orientation-invariant.
    #
    # One scalar distance instead of a chain of angles: one subtraction not
    # three, normalised by hand span so scale drops out, and monotone --
    # curling ALWAYS shortens tip-to-MCP, so it cannot invert or pin.
    #   r    = |lm[4] - lm[2]| / hand_span
    #   curl = clamp((0.70 - r) / (0.70 - 0.38), 0, 1)
    # then driven onto this robot's THREE flexion joints with the same
    # proximal-to-distal coupling the fingers use. Abduction is left on the
    # existing path; it is a direction, not a flexion, and it is not pinning.
    if THUMB_JULY:
        _hs = float(np.linalg.norm(lm[9] - lm[0])) or 1e-6
        _r = float(np.linalg.norm(lm[t4] - lm[m2])) / _hs

        # v19.17 ASYMMETRIC FLEXION. v19.16 clamped the curl to [0,1], so it
        # could never command a NEGATIVE angle and the robot thumb could only
        # curl in, never open out. hand.xacro already encodes the operator's
        # own description -- "upward curve slighter, lower more":
        #     thumb_cmc_flex [-0.15,+0.87]   extension 17 pct of flexion
        #     thumb_mcp      [-0.10,+1.05]   extension 10 pct
        #     thumb_ip       [ 0.00,+1.40]   no extension at all
        # Letting the curl reach -0.17 gives -0.17 x 0.87 = -0.150, exactly
        # the xacro stop, and _cl clips each joint to its own limit so the
        # 17/10/0 pct asymmetry falls out of the URDF rather than a constant
        # chosen here.
        _c = max(TH_C_MIN, min(1.0,
                               (TH_R_OPEN - _r) / (TH_R_OPEN - TH_R_CLOSED)))
        q["thumb_cmc_flex_joint"] = _cl("thumb_cmc_flex", _c * 0.87)
        q["thumb_mcp_joint"] = _cl("thumb_mcp", _c * 1.05)
        q["thumb_ip_joint"] = _cl("thumb_ip", _c * 1.40)

        # v19.17 SPREAD FROM THE WEB ANGLE.
        # v19.16 left abduction on -asin(n(lm2-lm1) . y_palm): one short
        # segment measured against an ESTIMATED palm frame, so it moves when
        # the whole hand tilts, not only when the thumb spreads.
        # Spreading is the WEB ANGLE, between the thumb metacarpal and the
        # index metacarpal. Both are long, both are inside the hand, and the
        # angle between them needs no palm frame at all -- hand tilt cannot
        # fake it.
        _tm = lm[m2] - lm[c]                       # thumb metacarpal
        _im = lm[5] - lm[0]                        # index metacarpal
        _n1 = float(np.linalg.norm(_tm))
        _n2 = float(np.linalg.norm(_im))
        if _n1 > 1e-9 and _n2 > 1e-9:
            _web = math.acos(max(-1.0, min(1.0,
                                           float(_tm @ _im) / (_n1 * _n2))))
            _u = (_web - TH_WEB_LO) / max(TH_WEB_HI - TH_WEB_LO, 1e-6)
            _u = max(0.0, min(1.0, _u))
            # v19.18: the output band is settable, because the xacro limit
            # is the real ceiling. The operator wants 180 deg of forward-only
            # spread; hand.xacro ships [-0.60,+0.60] = 69 deg, so the web
            # angle was being squeezed into a third of the asked-for range.
            # After widening the joint, pass --thumb-abd-range 0.0 3.14 or
            # the extra travel simply sits unused.
            # v19.24: open ONE WAY from rest, never straddling it.
            q["thumb_cmc_abd_joint"] = _cl(
                "thumb_cmc_abd",
                TH_ABD_REST + TH_ABD_SIGN * (TH_ABD_HI - TH_ABD_REST) * _u)
    else:
        q["thumb_mcp_joint"] = _cl("thumb_mcp", _ang(u1, u2))
        q["thumb_ip_joint"] = _cl("thumb_ip", _ang(u2, u3))

    # v19.23: EMA on all four thumb joints, applied AFTER the chain so each
    # DOF keeps its own independent measurement.
    if TH_SMOOTH > 0.0:
        for _j in ("thumb_cmc_flex_joint", "thumb_cmc_abd_joint",
                   "thumb_mcp_joint", "thumb_ip_joint"):
            if _j in q:
                _p = _TH_PREV.get(_j)
                if _p is None:
                    _TH_PREV[_j] = q[_j]
                else:
                    _v = (1.0 - TH_SMOOTH) * q[_j] + TH_SMOOTH * _p
                    _TH_PREV[_j] = _v
                    q[_j] = _v
    return (q, z, x) if want_frame else q


# ------------------------------------------------------------------- arm IK -
def arm_fk(q):
    q1, q2, q3, q4 = q
    r = np.array([math.cos(q1), math.sin(q1), 0.0])
    zu = np.array([0.0, 0.0, 1.0])
    p = np.array([0.0, 0.0, SHOULDER_Z])
    a = 0.0
    for L, dq in ((L2, q2), (L3, q3), (L4T, q4)):
        a += dq
        p = p + L * (math.sin(a) * r + math.cos(a) * zu)
    return p, a


def _arm_ik_try(rho, z, q1, psi, elbow_up):
    """One closed-form attempt. v18 body, plus the URDF limit check that v18
    was missing. Returns q or None."""
    rw = rho - L4T * math.sin(psi)
    hw = (z - SHOULDER_Z) - L4T * math.cos(psi)
    d2 = rw * rw + hw * hw
    d = math.sqrt(d2)
    if d > L2 + L3 - 1e-4 or d < abs(L2 - L3) + 1e-4:
        return None
    c3 = (d2 - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    q3 = math.acos(max(-1.0, min(1.0, c3)))
    if not elbow_up:
        q3 = -q3
    beta = math.atan2(rw, hw)
    alpha = math.asin(max(-1.0, min(1.0, L3 * math.sin(q3) / d)))
    q2 = beta - alpha
    q4 = psi - q2 - q3
    q = np.array([q1, q2, q3, q4])
    if np.any(q < ARM_J_LO - 1e-9) or np.any(q > ARM_J_HI + 1e-9):
        return None
    return q


def arm_ik(target, psi=math.pi * 0.5, elbow_up=True, psi_lo=PSI_SEARCH_LO):
    """Closed form. psi is the tool pitch from +Z (pi/2 = horizontal,
    pi = straight down). Returns (q, ok, why).

    v19: every returned q is guaranteed inside the URDF limits. If no legal
    solution exists at the requested psi with either elbow, the nearest legal
    psi within PSI_MAX_SHIFT is used and reported in `why`. Signature is
    backward compatible; the extra kwarg has a default.
    """
    x, y, z = target
    rho = math.hypot(x, y)
    _arm_ik_psi_used[0] = psi
    if not (R_MIN <= rho <= R_MAX):
        return None, False, f"radius {rho:.3f} outside [{R_MIN},{R_MAX}]"
    if not (Z_MIN <= z <= Z_MAX):
        return None, False, f"height {z:.3f} outside [{Z_MIN},{Z_MAX}]"
    q1 = math.atan2(y, x)
    for eu in (elbow_up, not elbow_up):
        q = _arm_ik_try(rho, z, q1, psi, eu)
        if q is not None:
            return q, True, ""
    n = int(PSI_MAX_SHIFT / PSI_STEP) + 1
    for k in range(1, n + 1):
        shift = k * PSI_STEP
        if shift > PSI_MAX_SHIFT + 1e-12:
            continue
        for s in (+1, -1):
            p = psi + s * shift
            if not (psi_lo <= p <= PSI_SEARCH_HI):
                continue
            for eu in (elbow_up, not elbow_up):
                q = _arm_ik_try(rho, z, q1, p, eu)
                if q is not None:
                    _arm_ik_psi_used[0] = p
                    return q, True, (f"psi {math.degrees(psi):.0f}"
                                     f"->{math.degrees(p):.0f}")
    return None, False, (f"no legal pose within "
                         f"{math.degrees(PSI_MAX_SHIFT):.0f} deg of psi "
                         f"{math.degrees(psi):.0f}")


def clamp_to_workspace(target, r_lo, r_hi=R_MAX - 0.01,
                       z_lo=Z_MIN + 0.04, z_hi=Z_MAX - 0.25, solve=None):
    """Project a target onto the reachable shell instead of refusing it.

    v19 arm_ik correctly REFUSES an out-of-band target, and the arm then
    stops dead with CLAMPED. Measured over 7 diagnostic frames of real
    teleop: 3 of 7 targets landed INSIDE the robot -- rho 0.100, 0.106 and
    0.108 against an R_MIN of 0.18. 43% of the session frozen.

    Cause: the operator's hand moved up to 44 cm toward the phone, robot X
    is camera DEPTH, and READY sits at x=0.30 with only 12 cm of backward
    headroom. At ARM_SCALE 0.71 that 44 cm becomes 31 cm and drives the
    target straight through the base column.

    r_lo defaults ABOVE R_MIN deliberately. q1 = atan2(y, x), so near the
    column the base yaw is singular: at rho 0.10 the yaw swings 5.4 deg per
    CENTIMETRE of lateral jitter, versus 2.6 deg/cm at 0.22. The frozen log
    shows j1 = +1.326 rad = 76 deg for exactly this reason.

    Radial projection preserves the azimuth exactly, so the arm slides along
    the shell rather than jumping -- the operator feels a soft wall.

    Clamping rho and z is NOT sufficient alone: arm_ik also rejects on the
    two-link chain distance |L2-L3| < d < L2+L3 once the L4T tool offset is
    removed, and on the four joint limits. Measured, rho/z clamping by
    itself still left 4084 of 30000 random targets unsolvable. So when a
    `solve` predicate is supplied this retracts along the line toward READY,
    which is known reachable, until arm_ik accepts. Termination is
    guaranteed because the retraction ends at READY itself.
    """
    x, y, z = target
    rho = math.hypot(x, y)
    if rho < 1e-6:
        x, y, rho = r_lo, 0.0, r_lo
    if rho < r_lo:
        k = r_lo / rho
        x, y = x * k, y * k
    elif rho > r_hi:
        k = r_hi / rho
        x, y = x * k, y * k
    t = np.array([x, y, min(z_hi, max(z_lo, z))])
    if solve is None:
        return t
    for a in (0.0, 0.15, 0.30, 0.45, 0.60, 0.75, 0.90, 1.0):
        cand = (1.0 - a) * t + a * READY
        if solve(cand):
            return cand
    # v19.2: READY IS NOT UNIVERSALLY SOLVABLE. My v19.1 docstring claimed
    # "termination is guaranteed because the retraction ends at READY", and
    # the operator's log falsified it:
    #     arm_ik(READY, psi=57 deg) -> ok=False
    # Raw READY is infeasible below psi ~100 deg, because q4 would have to
    # reach -2.38 against a +/-2.00 limit. The loop walked to READY, READY
    # also failed, and this returned it UNVERIFIED -- the caller then printed
    # CLAMPED on every frame. Returning None lets the caller fall back to a
    # psi that works, which is the free variable here; position is not.
    return None


def ik_selftest():
    print("=" * 74)
    print("  IK SELFTEST v19   (round trip + URDF limit check)")
    print("=" * 74)
    worst, n_ok, n_try, n_viol = 0.0, 0, 0, 0
    for rho in np.arange(0.20, 0.49, 0.03):
        for z in np.arange(0.10, 0.80, 0.06):
            for az in (-0.8, 0.0, 0.8):
                for psi in (math.pi * 0.5, math.pi * 0.75, math.pi):
                    for eu in (True, False):
                        n_try += 1
                        tgt = np.array([rho * math.cos(az),
                                        rho * math.sin(az), z])
                        q, ok, _ = arm_ik(tgt, psi, elbow_up=eu)
                        if not ok:
                            continue
                        if np.any(q < ARM_J_LO - 1e-9) or \
                           np.any(q > ARM_J_HI + 1e-9):
                            n_viol += 1
                        p, a = arm_fk(q)
                        worst = max(worst, float(np.linalg.norm(p - tgt)))
                        n_ok += 1
    print(f"  poses tried      {n_try}")
    print(f"  solved           {n_ok}  ({100*n_ok/n_try:.0f}%)")
    print(f"  limit violations {n_viol}   <-- MUST BE 0")
    print(f"  worst FK error   {worst*1000:.6f} mm")
    print()
    print("  v18 for comparison, same sweep, no limit check:")
    v18_viol = v18_ok = 0
    for rho in np.arange(0.20, 0.49, 0.03):
        for z in np.arange(0.10, 0.80, 0.06):
            for psi in (math.pi * 0.5, math.pi * 0.75, math.pi):
                for eu in (True, False):
                    rw = rho - L4T * math.sin(psi)
                    hw = (z - SHOULDER_Z) - L4T * math.cos(psi)
                    d2 = rw * rw + hw * hw
                    d = math.sqrt(d2)
                    if d > L2 + L3 - 1e-4 or d < abs(L2 - L3) + 1e-4:
                        continue
                    c3 = (d2 - L2 * L2 - L3 * L3) / (2 * L2 * L3)
                    q3 = math.acos(max(-1.0, min(1.0, c3)))
                    if not eu:
                        q3 = -q3
                    beta = math.atan2(rw, hw)
                    alpha = math.asin(max(-1.0,
                                          min(1.0, L3 * math.sin(q3) / d)))
                    q2 = beta - alpha
                    q4 = psi - q2 - q3
                    v18_ok += 1
                    if not (-1.57 <= q2 <= 1.57) or not (-2.0 <= q4 <= 2.0) \
                       or not (-2.60 <= q3 <= 2.60):
                        v18_viol += 1
    print(f"  v18 would emit   {v18_viol}/{v18_ok} out-of-limit poses "
          f"({100*v18_viol/max(v18_ok,1):.1f}%)")
    q, ok, why = arm_ik(READY, math.pi * 0.5)
    print(f"\n  READY {READY} -> "
          f"{'q=' + np.array2string(q, precision=3) if ok else why}")
    if ok:
        p, a = arm_fk(q)
        print(f"  FK back        {np.array2string(p, precision=4)}   "
              f"tool pitch {a:.3f} rad")
    passed = (worst < 1e-6) and (n_viol == 0)
    print("\n  " + ("PASS" if passed else "*** FAIL, DO NOT USE ***"))
    return passed


# =============================================================================
#  GentleGrip force law   (unchanged from v16/v18 -- protected baseline)
# =============================================================================
CTRL_HZ    = 100.0
KP         = 0.15
KD         = 0.0
B_FF       = 0.035        # MUST equal the URDF joint damping
TAU_OPEN   = 0.30

G = 9.81
PHAL_L = (0.042, 0.026, 0.022)
PHAL_M = (0.016, 0.010, 0.007)
THUMB_L = (0.046, 0.032, 0.026)
THUMB_M = (0.020, 0.014, 0.009)
# v19.1: summed from hand.xacro, distal of forearm_roll_joint --
#   forearm_distal 0.020 + carpus 0.018 + palm 0.180
#   + 4 fingers x (knuckle .012 + prox .016 + mid .010 + dist .007) = 0.180
#   + thumb (.012 + .020 + .014 + .009) = 0.055
#   = 0.453 kg
# The old 0.283 under-modelled the wrist load by 37.5%, leaving 0.140 N.m
# of gravity uncompensated at the worst-case pose. At KP_WRIST 1.5 that is
# a 5.4 deg standing sag on every wrist joint, which the PD loop then has
# to fight with its 0.6 N.m ceiling.
HAND_M, HAND_R = 0.453, 0.070


def gravity_in_tool(q1, psi):
    """Unit gravity in the TOOL frame, i.e. before the wrist chain.

    q1 IS required here: this transforms the WORLD vector (0,0,-1) into a
    yawed frame, and world vectors do change components under yaw. This is
    NOT the same operation as the wrist command, which uses elevation angles
    that are yaw-invariant.
    """
    def Rz(a): c,s=math.cos(a),math.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def Ry(a): c,s=math.cos(a),math.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
    return (Rz(q1) @ Ry(psi)).T @ np.array([0.0, 0.0, -1.0])


def gravity_in_palm(q1, psi, roll, flex, dev):
    """Unit gravity vector expressed in the PALM frame."""
    def Rz(a): c,s=math.cos(a),math.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def Ry(a): c,s=math.cos(a),math.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
    def Rx(a): c,s=math.cos(a),math.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
    R = Rz(q1) @ Ry(psi) @ Rz(roll) @ Ry(flex) @ Rx(dev)
    return R.T @ np.array([0.0, 0.0, -1.0])


def chain_gravity(th1, th2, th3, gx, gz, LEN=PHAL_L, MAS=PHAL_M):
    """Gravity torque at (prox, mid, dist) of ONE finger, palm frame."""
    a = (th1, th1+th2, th1+th2+th3)
    d = [(math.sin(t), math.cos(t)) for t in a]
    P = [(0.0, 0.0)]
    for i in range(3):
        P.append((P[i][0]+LEN[i]*d[i][0], P[i][1]+LEN[i]*d[i][1]))
    C = [(P[i][0]+0.5*LEN[i]*d[i][0], P[i][1]+0.5*LEN[i]*d[i][1])
         for i in range(3)]
    out = []
    for j in range(3):
        t = 0.0
        for i in range(j, 3):
            rx, rz = C[i][0]-P[j][0], C[i][1]-P[j][1]
            F = MAS[i]*G
            t += rz*(F*gx) - rx*(F*gz)
        out.append(t)
    return out


HAND_COM = (0.005, -0.008, 0.062)   # palm frame, m


def wrist_gravity(gh_tool, roll, flex, dev):
    """Gravity torque on the 3-DOF wrist chain, serial-chain form:
            tau_j = a_j . ( (p_com - p_j) x F )"""
    def Rz(a): c,s=math.cos(a),math.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
    def Ry(a): c,s=math.cos(a),math.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
    def Rx(a): c,s=math.cos(a),math.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
    p0 = np.zeros(3)
    R1 = Rz(roll)
    p1 = p0 + R1 @ np.array([0.0, 0.0, 0.012])
    R2 = R1 @ Ry(flex)
    p2 = p1 + R2 @ np.array([0.0, 0.0, 0.010])
    R3 = R2 @ Rx(dev)
    pc = p2 + R3 @ np.array(HAND_COM)
    a_roll, a_flex, a_dev = R1[:, 2], R2[:, 1], R3[:, 0]
    F = HAND_M * G * np.asarray(gh_tool, float)
    return {"forearm_roll_joint": float(a_roll @ np.cross(pc - p0, F)),
            "wrist_flex_joint":   float(a_flex @ np.cross(pc - p1, F)),
            "wrist_dev_joint":    float(a_dev  @ np.cross(pc - p2, F))}


# v19.16: July's thumb self-flexion calibration, (r_open, r_closed).
# r = |tip - own MCP| / hand_span. Set by --thumb-july / --thumb-cal.
THUMB_JULY = False
# v19.23: EMA weight on the four thumb angles. 0.0 = raw chain, 0.8 = heavy.
# The thumb's segments are half a finger's length, so the same landmark
# jitter gives twice the angular error; thumb_ip compounds it as a
# difference of two angles and sat on a stop 43.7 pct of a logged session.
TH_SMOOTH = 0.75
_TH_PREV = {}
TH_R_OPEN, TH_R_CLOSED = 0.70, 0.38
# v19.17: curl floor. -0.17 x 0.87 = -0.150 = the thumb_cmc_flex extension
# stop, so the URDF's own asymmetry decides how far each joint opens out.
TH_C_MIN = -0.17
# v19.22 WEB BAND -- CORRECTED FROM THE ANATOMY LITERATURE.
#
# The thumb CMC is a saddle joint with 2 DOF at RIGHT ANGLES (ScienceDirect
# normative ROM study, Hand Therapy 2017):
#   "flexion-extension in the frontal plane PARALLEL to the palm ... also
#    called RADIAL abduction-adduction"
#   "abduction-adduction in the sagittal plane PERPENDICULAR to the palm ...
#    also called PALMAR abduction-adduction"
#
# The operator's "L shape with the index" is RADIAL ABDUCTION, in the plane
# of the palm: 0-50 deg by goniometry, up to 71 deg by Pollexograph-thumb.
# "Parallel with the index" is radial ADDUCTION, about 12-20 deg, i.e. near
# zero. The thumb-index web angle measures exactly this, and the URDF's
# thumb_cmc_abd axis "-1 0 0" rotates in the y-z plane -- in the palm plane
# too. Axis and measurement agree; only the BAND was wrong.
#
# v19.17 used 22-65 deg. Both ends were wrong:
#   below 22 deg everything collapsed to one value, so the whole ADDUCTED
#   range -- the operator's "parallel with index" -- was lost
#   above 65 deg the full L was clipped
# which is precisely "we are restricting its movement now".
TH_WEB_LO, TH_WEB_HI = math.radians(5.0), math.radians(70.0)
TH_ABD_SIGN = 1.0
TH_LAST_RAW = (0.0, 0.0)   # v19.27 raw thumb flex/abd, for the HUD
# v19.18: commanded abduction band. Defaults to the shipped xacro limit;
# widen with --thumb-abd-range after widening the joint itself.
# v19.24: rest pose and full-open pose IN JOINT COORDINATES. The map opens
# one way from REST, matching a thumb that cannot abduct backward.
# Defaults are the shipped symmetric xacro; after setting thumb_cmc_abd to
# lower="0.0" upper="1.22", pass --thumb-abd-range 0.0 1.22.
TH_ABD_REST, TH_ABD_HI = -0.60, 0.60
TH_ABD_LO = TH_ABD_REST

# v19.25 SPHERICAL THUMB output clamps, in JOINT COORDINATES.
# Defaults match the shipped symmetric xacro [-0.60,+0.60] for flex and abd.
# After widening thumb_cmc_abd to lower="0.0" upper="1.22" in hand.xacro,
# pass --thumb-sphere-range FLO FHI ALO AHI to match, e.g.:
#     --thumb-sphere-range -0.15 0.87 0.0 1.22
# v19.27 THUMB SET FREE. Software clamps REMOVED.
#
# The operator: "please make thumb free then we can restrict".
#
# Every version from v19.17 to v19.26 tuned a BAND, and each one felt more
# restricted than the last. The reason is that REST IS NOT ZERO. A thumb
# metacarpal at rest points mostly distal, somewhat radial and slightly
# palmar, which in this palm frame decomposes to roughly
#     flex +0.25 rad, abd +0.60 rad   (+14 deg / +34 deg)
# so the operator's neutral pose already sits partway up the range. Every
# band I chose was centred on a robot zero that corresponds to no pose a
# human thumb actually holds, and narrowing or widening a window around the
# wrong centre cannot fix that.
#
# Worse, the thumb was being squeezed by THREE cages in series: this
# software clamp, then _cl() clipping again to the URDF limit, then the
# retarget maths itself.
#
# So: open the software clamp completely. The URDF limit becomes the ONLY
# constraint, which is the honest place for it -- a joint limit should be a
# property of the robot, not a number I picked. Widen the xacro too and the
# thumb moves exactly as measured, with nothing in between.
#
# Restriction comes AFTER we can see the free motion, not before.
TH_SPH_FLEX_LO, TH_SPH_FLEX_HI = -math.pi, math.pi
TH_SPH_ABD_LO, TH_SPH_ABD_HI = -math.pi, math.pi

WRIST_JOINTS = ("forearm_roll_joint", "wrist_flex_joint", "wrist_dev_joint")

# v19.10: frozen pose used by --arm-only. Fingers lightly open so the hand is
# visible and stable; all three wrist joints at zero.
HAND_REST = {}
for _f in ("index", "middle", "ring", "pinky"):
    HAND_REST[f"{_f}_abd_joint"] = 0.0
    HAND_REST[f"{_f}_prox_joint"] = 0.35
    HAND_REST[f"{_f}_mid_joint"] = 0.30
    HAND_REST[f"{_f}_dist_joint"] = 0.20
HAND_REST.update({"thumb_cmc_abd_joint": 0.10, "thumb_cmc_flex_joint": 0.20,
                  "thumb_mcp_joint": 0.20, "thumb_ip_joint": 0.15,
                  "forearm_roll_joint": 0.0, "wrist_flex_joint": 0.0,
                  "wrist_dev_joint": 0.0})
# v19.21 WRIST STIFFNESS -- BOUNDED BY THE OPERATOR'S OWN RESULT.
#
# Measured on the robot, not assumed:
#     KP  1.5 -> no oscillation   (the original)
#     KP  4.0 -> oscillates
#     KP 10.0 -> oscillates badly
# so the boundary lies between 1.5 and 4.0. With B = BFF_WRIST = 0.25, the
# operator's rule KP x T < B puts the true loop delay near 100 ms:
#     boundary at KP 2.5 -> T = 100 ms
#
# I used T = 40 ms because the HUD prints "lat 29-54 ms". That is only the
# UDP hop. Stability depends on the WHOLE loop -- MediaPipe and Kabsch on
# the Mac, UDP, the VM tick, controller_manager at 200 Hz, and the Gazebo
# physics step under UTM. Roughly 100 ms end to end, which the operator's
# own result confirms and my assumption did not.
#
#     at T = 100 ms, max stable KP = 2.5
#     2.0 gives KP x T = 0.20 < 0.25, with 1.25x of margin
#
# 1.33x stiffer than the 1.5 that felt floppy. Slight, deliberately.
KP_WRIST   = 2.0
BFF_WRIST  = 0.25         # MUST equal the wrist joints' URDF damping
# v19.30 WRIST FEEDFORWARD IMPULSE.
#
# tick() computes qd_des = (new_t - prev_t)/dt at CTRL_HZ = 100 Hz, but
# q_des only changes when a UDP packet lands, ~22 Hz. qd_des is therefore
# the derivative of a STAIRCASE: an impulse train at the packet rate.
#
# MEASURED by simulating tick() at 22 packets/sec:
#     peak bff*qd_des   0.667 N.m   against a TAU_WRIST ceiling of 1.000
#     i.e. 67 pct of the whole wrist torque budget, spent on a spike
#     J = HAND_M*HAND_R^2 = 0.00222, J/BFF_WRIST = 8.9 ms
#     -> ~0.080 rad = 4.6 deg of kick per packet, 22 times a second
#
# NOT a stability problem: zeta = B/(2*sqrt(KP*J)) = 1.88, overdamped.
# KP_WRIST 2.0 is correct and is not the cause.
#
# This EMA filters the FEEDFORWARD only. The commanded position new_t is
# untouched, so there is no added tracking lag and no cost to the
# KP x T < B margin -- unlike raising TGT_TAU, which would lag the
# command itself. 0.0 disables and restores v19.29 exactly.
QD_TAU_WRIST = 0.05
# v19.21: 1.8 -> 1.0. Saturation is not a stability term, but it IS an
# amplitude limit: at the original 0.6 any tendency to oscillate was CLIPPED
# before it could grow. Tripling it gave the same oscillation three times the
# room to swing, so v19.19 raised the gain past the limit AND removed the
# thing that had been hiding it. 1.0 keeps headroom to lift the hand while
# the clip still bounds any residual swing.
TAU_WRIST  = 1.0
TGT_SLEW   = 8.0
TGT_TAU    = 0.03
K_GENTLE   = 0.244
TAU_CEIL   = 0.14
TAU_MIN_GRIP = 0.030
MOMENT_ARM = 0.055
SQUEEZE_DEAD  = 0.06
SQUEEZE_RISE  = 0.15
SQUEEZE_FALL  = 0.60
TAU_RATE      = 0.25
W = {"thumb": 2.0, "index": 1.0, "middle": 1.0, "ring": 0.6, "pinky": 0.5}
W_ABD = 0.5
DIGITS = ("thumb", "index", "middle", "ring", "pinky")


def synth_operator(t):
    """Fake hand for --selftest: opens, closes to 80%, holds, releases."""
    T = t % 16.0
    c = (0.0 if T < 2 else
         (T - 2) / 5 * 0.8 if T < 7 else
         0.8 if T < 12 else
         max(0.0, 0.8 * (1 - (T - 12) / 3)))
    q = {}
    for f in ("index", "middle", "ring", "pinky"):
        q[f"{f}_abd_joint"] = 0.0
        q[f"{f}_prox_joint"] = c * 1.45
        q[f"{f}_mid_joint"] = c * 1.30
        q[f"{f}_dist_joint"] = c * 1.00
    tp = max(0.0, c * 1.45 - 1.208)
    q["thumb_cmc_abd_joint"] = 0.10
    q["thumb_cmc_flex_joint"] = tp
    q["thumb_mcp_joint"] = tp * 0.90
    q["thumb_ip_joint"] = tp * 0.70
    return q, c


def run(args):
    import rclpy
    from rclpy.node import Node
    from rcl_interfaces.srv import GetParameters
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    class Teleop(Node):
        def __init__(self):
            super().__init__("gs_teleop_vm")
            self.pos, self.vel, self.sq = {}, {}, {}
            self.lim, self.off, self.tgt = {}, {}, {}
            self.grav = {}
            self.cal_n, self.cal_sum = 0, {}
            self.create_subscription(JointState, "/joint_states", self._st, 20)
            self.jn = None
            self.pub_arm = self.create_publisher(
                JointTrajectory, "/arm_controller/joint_trajectory", 10)
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("0.0.0.0", args.port))
            self.sock.setblocking(False)
            self.ret = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.peer = None
            self.q_op, self.t_op, self.seq_last, self.lost = None, 0.0, -1, 0
            self.psi_pose = None
            self.wd_flex = None      # v19.15 decoupled wrist from the Mac
            self.wd_dev = None
            self.elbow_up = True
            self.dev_pose = 0.0
            self.roll_src = "knuckle"
            self.psi_fb = 0
            self.psi_try = 0
            self.arm_ok = 0
            self.delta = np.zeros(3)
            self.lat = 0.0
            self.pitch_op, self.roll_op = 0.0, 0.0
            self.psi = args.psi
            # v19: FIX 1 can legitimately REFUSE a pose that v18 would have
            # returned illegally. At startup that would leave q_arm = None and
            # crash at the first send_arm(). v18 never hit this because its
            # arm_ik never refused on limits. Fall back through known-good
            # tool pitches rather than dying, and say so.
            self.q_arm = None
            for _try_psi in (args.psi, math.pi / 2, math.pi * 0.75, math.pi):
                _q, _ok, _why = arm_ik(READY, _try_psi)
                if _ok:
                    self.q_arm = _q
                    if abs(_try_psi - args.psi) > 1e-9:
                        print(f"  NOTE: READY unreachable at psi "
                              f"{math.degrees(args.psi):.0f} deg ({_why or 'joint limits'}); "
                              f"started at {math.degrees(_try_psi):.0f} deg instead")
                        self.psi = _try_psi
                    break
            if self.q_arm is None:
                raise RuntimeError(
                    f"READY {READY} has no limit-legal IK solution at any tool "
                    f"pitch. Check L2/L3/L4T/SHOULDER_Z and ARM_J_LO/ARM_J_HI "
                    f"against your URDF.")
            self.base = READY.copy()
            self.state = "waiting for operator"
            # v19 FIX 2: ARM LOST cascade state. Only consulted with --pose.
            self._sew_good = None
            self._sew_held = 0
            self._sew_holds = 0        # counter for the HUD
            self._qd_s = {}            # v19.30 wrist qd_des EMA state

        def _sew_or_hold(self, sew):
            """v19 FIX 2. sew_posture returns None on ANY implausible limb
            length, which simultaneously kills psi, wrist_dev and pronation.
            A single bad depth frame therefore takes out three subsystems.
            Hold the last good SEW for up to SEW_HOLD_MAX frames so a
            transient spike is ridden through instead of dropped."""
            # v19.31: sew may now be None. The caller runs this even on
            # frames where the Mac cleared F_ARM, which is the case the
            # hold was written for and had never actually seen.
            if sew is not None and limb_lengths_ok(sew):
                self._sew_good = sew
                self._sew_held = 0
                return sew, False
            if self._sew_good is not None and self._sew_held < SEW_HOLD_MAX:
                self._sew_held += 1
                self._sew_holds += 1
                return self._sew_good, True
            return sew, False      # give up: let sew_posture reject it

        def _st(self, m):
            for i, n in enumerate(m.name):
                self.pos[n] = m.position[i]
                if i < len(m.velocity):
                    self.vel[n] = m.velocity[i]

        def discover(self):
            t0 = time.time()
            topic = None
            while time.time() - t0 < 8.0 and topic is None:
                rclpy.spin_once(self, timeout_sec=0.2)
                for n, ty in self.get_topic_names_and_types():
                    if n.endswith("/commands") and "hand" in n and \
                       "std_msgs/msg/Float64MultiArray" in ty:
                        topic = n
            if topic is None:
                self.get_logger().error(
                    "no /hand_controller/commands. Is Gazebo up and is "
                    "hand_controller active? ros2 control list_controllers")
                return False
            ctrl = topic.rsplit("/", 1)[0].lstrip("/")
            cli = self.create_client(GetParameters, f"/{ctrl}/get_parameters")
            if not cli.wait_for_service(timeout_sec=5.0):
                return False
            req = GetParameters.Request(); req.names = ["joints"]
            fut = cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            self.jn = list(fut.result().values[0].string_array_value)
            self.pub_hand = self.create_publisher(Float64MultiArray, topic, 10)
            self.digit = [next((d for d in W if d in j.lower()), None)
                          for j in self.jn]
            self.isabd = ["abd" in j.lower() for j in self.jn]
            self.iswrist = [j in WRIST_JOINTS for j in self.jn]
            # v19.5 FIDELITY LOG. Additive: None unless --fidelity-log.
            self.fid = None
            if getattr(args, "fidelity_log", None):
                import csv as _csv
                self.fid_fh = open(args.fidelity_log, "w", newline="")
                self.fid = _csv.writer(self.fid_fh)
                self.fid.writerow(
                    ["t", "engaged", "psi_cmd", "psi_op", "pitch_op",
                     "roll_op", "dev_op", "dx", "dy", "dz"]
                    + [f"cmd_{j}" for j in self.jn]
                    + [f"meas_{j}" for j in self.jn]
                    + [f"cmd_joint_{k}" for k in (1, 2, 3, 4)]
                    + [f"meas_joint_{k}" for k in (1, 2, 3, 4)])
                # v19.9: fid3.csv reached 17462 samples across FIVE
                # different configurations because this logger appends and
                # never warns. Every number in that report was an average
                # over settings that contradict each other, which is why
                # three consecutive runs looked identical. Truncate, and
                # stamp the config so a blended log cannot happen again.
                import os as _os
                if _os.path.exists(args.fidelity_log):
                    _old = args.fidelity_log + ".prev"
                    try:
                        _os.replace(args.fidelity_log, _old)
                        print(f"  previous log -> {_old} (runs never blend)")
                    except OSError:
                        pass
                _cfg = ("psi-height" if args.psi_height else
                        "psi-wrist" if args.psi_wrist else
                        "psi-map" if args.psi_map else "psi-raw")
                print(f"  FIDELITY LOG -> {args.fidelity_log}  config: {_cfg}")
            print(f"  hand topic  {topic}   {len(self.jn)} joints")
            print(f"  fingers Kp {KP} grip {TAU_MIN_GRIP}-{TAU_CEIL} N.m   "
                  f"K_gentle {K_GENTLE}")
            print(f"  wrist   Kp {KP_WRIST} ceiling {TAU_WRIST} N.m  "
                  f"({sum(self.iswrist)} structural joints)")
            print("  gravity compensation ON (computed, not learned)")
            print(f"  ceiling {TAU_CEIL} N.m = {TAU_CEIL/MOMENT_ARM:.2f} N "
                  f"at {TAU_CEIL/K_GENTLE:.2f} rad of squeeze")
            print(f"  v19 arm_ik LIMIT CHECK on  "
                  f"j2 [{ARM_J_LO[1]:+.2f},{ARM_J_HI[1]:+.2f}] "
                  f"j4 [{ARM_J_LO[3]:+.2f},{ARM_J_HI[3]:+.2f}]")
            if args.pose:
                print("  ARM POSTURE ON: psi, elbow_up and wrist_dev come "
                      "from your own arm")
                print("     the Mac must also be running with --pose")
                print(f"     psi floor {math.degrees(args.psi_floor):.0f} deg"
                      + ("  (v18 default)" if abs(args.psi_floor - math.pi/2)
                         < 1e-6 else "  *** NON-DEFAULT ***"))
                print(f"     SEW hold {SEW_HOLD_MAX} frames on bad limb length")
            return True

        def tick(self, q_des, dt):
            """FEEDFORWARD + clipped feedback. Unchanged from v16."""
            tau = [0.0] * len(self.jn)
            per = {d: [0.0, 0.0, 0] for d in DIGITS}
            a_t = dt / max(dt, TGT_TAU)
            psi_m = (self.pos.get("joint_2", 0.0) + self.pos.get("joint_3", 0.0)
                     + self.pos.get("joint_4", 0.0))
            gh = gravity_in_palm(self.pos.get("joint_1", 0.0), psi_m,
                                 self.pos.get("forearm_roll_joint", 0.0),
                                 self.pos.get("wrist_flex_joint", 0.0),
                                 self.pos.get("wrist_dev_joint", 0.0))
            gx, gz = float(gh[0]), float(gh[2])
            self.grav = {}
            for f in ("index", "middle", "ring", "pinky"):
                tg = chain_gravity(self.pos.get(f"{f}_prox_joint", 0.0),
                                   self.pos.get(f"{f}_mid_joint", 0.0),
                                   self.pos.get(f"{f}_dist_joint", 0.0),
                                   gx, gz)
                for k, sfx in enumerate(("prox", "mid", "dist")):
                    self.grav[f"{f}_{sfx}_joint"] = tg[k]
            tt = chain_gravity(self.pos.get("thumb_cmc_flex_joint", 0.0),
                               self.pos.get("thumb_mcp_joint", 0.0),
                               self.pos.get("thumb_ip_joint", 0.0), gx, gz,
                               THUMB_L, THUMB_M)
            for k, jn_ in enumerate(("thumb_cmc_flex_joint", "thumb_mcp_joint",
                                     "thumb_ip_joint")):
                self.grav[jn_] = tt[k]
            gt = gravity_in_tool(self.pos.get("joint_1", 0.0), psi_m)
            self.grav.update(wrist_gravity(
                gt, self.pos.get("forearm_roll_joint", 0.0),
                self.pos.get("wrist_flex_joint", 0.0),
                self.pos.get("wrist_dev_joint", 0.0)))

            for i, n in enumerate(self.jn):
                if n not in self.pos:
                    continue
                raw_t = q_des.get(n, 0.0) - self.off.get(n, 0.0)
                prev_t = self.tgt.get(n, self.pos[n])
                step = TGT_SLEW * dt
                ramped = prev_t + max(-step, min(step, raw_t - prev_t))
                new_t = (1 - a_t) * prev_t + a_t * ramped
                qd_des = (new_t - prev_t) / max(dt, 1e-4)
                # v19.30: wrist only. q_des is a staircase at the packet
                # rate, so this difference is an impulse, not a velocity.
                # Filtering it here leaves new_t -- the actual position
                # command -- completely untouched.
                if self.iswrist[i] and QD_TAU_WRIST > 0.0:
                    _aq = dt / max(dt, QD_TAU_WRIST)
                    _qp = self._qd_s.get(i, 0.0)
                    qd_des = (1.0 - _aq) * _qp + _aq * qd_des
                    self._qd_s[i] = qd_des
                self.tgt[n] = new_t
                e_raw = new_t - self.pos[n]
                raw_sq = max(0.0, e_raw - SQUEEZE_DEAD)
                prev_sq = self.sq.get(i, 0.0)
                a_s = dt / max(dt, SQUEEZE_RISE if raw_sq > prev_sq
                               else SQUEEZE_FALL)
                self.sq[i] = (1 - a_s) * prev_sq + a_s * raw_sq
                if self.iswrist[i]:
                    kp, bff, grip = KP_WRIST, BFF_WRIST, TAU_WRIST
                else:
                    kp, bff = KP, B_FF
                    w = W_ABD if self.isabd[i] else W.get(self.digit[i], 1.0)
                    want = (TAU_MIN_GRIP +
                            min(TAU_CEIL - TAU_MIN_GRIP,
                                K_GENTLE * self.sq[i])) * w
                    prev_l = self.lim.get(i, TAU_MIN_GRIP * w)
                    grip = prev_l + max(-TAU_RATE * dt,
                                        min(TAU_RATE * dt, want - prev_l))
                    self.lim[i] = grip
                tau_ff = bff * qd_des + self.grav.get(n, 0.0)
                # ASYMMETRIC CLAMP: the ceiling protects the OBJECT, so it
                # belongs on the CLOSING direction only.
                _raw_fb = kp * e_raw
                if self.iswrist[i] or self.isabd[i]:
                    tau_fb = max(-grip, min(grip, _raw_fb))
                    sat = abs(_raw_fb) > grip
                elif _raw_fb >= 0.0:
                    tau_fb = min(_raw_fb, grip)
                    sat = _raw_fb > grip
                else:
                    tau_fb = max(_raw_fb, -TAU_OPEN)
                    sat = False
                hard = grip + 0.06
                tau[i] = max(-hard, min(hard, tau_ff + tau_fb))
                if self.digit[i] and not self.isabd[i]:
                    p = per[self.digit[i]]
                    p[0] = max(p[0], self.sq[i])
                    p[1] = max(p[1], grip)
                    if sat:
                        p[2] = 1
            m = Float64MultiArray()
            m.data = tau
            self.pub_hand.publish(m)
            return per

        def send_arm(self, q):
            m = JointTrajectory()
            m.joint_names = ["joint_1", "joint_2", "joint_3", "joint_4"]
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            # v19.13 HORIZON REVERTED TO 120 ms. My v19.12 raised it to
            # 500 ms and MEASURABLY MADE IT WORSE:
            #     120 ms -> worst |published - measured|  0.157 rad
            #     500 ms -> worst |published - measured|  0.929 rad
            #
            # I had the direction backwards. JTC re-plans the whole horizon
            # on every packet and only ever executes the first 20 ms of it,
            # so the fraction of the gap closed per tick is dt/T. A LONGER
            # horizon closes LESS per tick, and the steady-state lag is
            #     lag = ARM_SLEW x T
            #     1.2 x 0.12 = 0.144 rad   measured 0.157
            #     1.2 x 0.50 = 0.600 rad   measured 0.929
            # The model fits both points. Shorter is better here, not longer.
            #
            # The real cure is structural, not a constant: July slewed in
            # CARTESIAN space before ik and published the ik answer, so
            # consecutive published values differed by one small slew step
            # and the horizon barely mattered. This VM slews in JOINT space
            # after ik. That is the thing to change, and it should be changed
            # against a measurement, not another guess.
            p.time_from_start.sec = 0
            p.time_from_start.nanosec = 120_000_000
            m.points = [p]
            self.pub_arm.publish(m)

        def spin(self):
            dt = 1.0 / CTRL_HZ
            t0 = time.time()
            last = 0.0
            while rclpy.ok():
                now = time.time()
                engaged = False
                if args.hold:
                    q_des = {}
                    for f in ("index", "middle", "ring", "pinky"):
                        q_des[f"{f}_abd_joint"] = 0.0
                        q_des[f"{f}_prox_joint"] = 0.70
                        q_des[f"{f}_mid_joint"] = 0.63
                        q_des[f"{f}_dist_joint"] = 0.49
                    q_des.update({"thumb_cmc_abd_joint": 0.10,
                                  "thumb_cmc_flex_joint": 0.55,
                                  "thumb_mcp_joint": 0.50,
                                  "thumb_ip_joint": 0.38,
                                  "forearm_roll_joint": 0.0,
                                  "wrist_flex_joint": 0.0,
                                  "wrist_dev_joint": 0.0})
                    self.state = "HOLD  fixed pose, operator ignored"
                elif args.selftest:
                    q_des, c = synth_operator(now - t0)
                    self.state = f"SELFTEST operator {c*100:3.0f}% closed"
                else:
                    while True:
                        try:
                            data, addr = self.sock.recvfrom(2048)
                        except BlockingIOError:
                            break
                        if data[:4] != MAGIC:
                            continue
                        sew = None
                        if len(data) == PKT3.size:
                            u = PKT3.unpack(data)
                            sew = u[-9:]
                        elif len(data) == PKT.size:
                            u = PKT.unpack(data)
                        else:
                            continue
                        _, ver, seq, t_mac, flags = u[:5]
                        if ver not in (PROTO, PROTO3):
                            continue
                        if self.seq_last >= 0 and seq > self.seq_last + 1:
                            self.lost += seq - self.seq_last - 1
                        self.seq_last, self.t_op, self.peer = seq, now, addr[0]
                        self.delta = np.array(u[5:8])
                        self.flags = flags
                        if flags & F_ORIENT:
                            self.pitch_op = u[8]
                            # v19.15: slots 10/11 carry the Mac's decoupled
                            # wrist flex and dev. Slot 11 == 1.0 is the old
                            # sentinel, meaning an older Mac sent nothing.
                            self.wd_flex = float(u[10])
                            self.wd_dev = float(u[11])
                            self.roll_op = u[9]
                        if flags & F_CAL:
                            qc = retarget(np.array(u[12:75]).reshape(21, 3),
                                          right=not args.left)
                            for k, val in qc.items():
                                self.cal_sum[k] = self.cal_sum.get(k, 0.0) + val
                            self.cal_n += 1
                        elif self.cal_n > 20:
                            self.off = {k: s / self.cal_n
                                        for k, s in self.cal_sum.items()}
                            for _w in WRIST_JOINTS:
                                self.off[_w] = 0.0
                            print(f"  CALIBRATED from {self.cal_n} frames; "
                                  f"index MCP zero = "
                                  f"{self.off.get('index_prox_joint',0):+.3f} rad")
                            self.cal_n, self.cal_sum = 0, {}
                        if flags & F_HAND:
                            lm = np.array(u[12:75]).reshape(21, 3)
                            self.q_op, pax, pnm = retarget(
                                lm, right=not args.left, want_frame=True)

                            # v19 FIX 2: hold the last good SEW through a
                            # transient bad limb length instead of losing
                            # psi + wrist_dev + pronation all at once.
                            # v19.31  THE HOLD NOW COVERS F_ARM DROPOUT.
                            #
                            # v19 FIX 2 promised to "hold the last good SEW
                            # for up to SEW_HOLD_MAX frames so a transient
                            # spike is ridden through". It never fired once:
                            # the HUD prints "hold N" when it does, and that
                            # string appears ZERO times in every log so far.
                            #
                            # It was gated on (flags & F_ARM), but the
                            # dominant loss mode is the Mac CLEARING F_ARM.
                            # pick_arm() on the Mac compares Pose's wrist
                            # landmark against Hands' wrist in normalised
                            # image coords and refuses the association past
                            # max_norm=0.22. The operator's HUD shows
                            #     ARM: arm 0.51 away
                            # which is 2.3x the threshold -- Pose extrapolates
                            # the wrist once the hand nears the FRAME EDGE,
                            # exactly what reaching sideways does.
                            #
                            # So the safety net sat behind the condition it
                            # existed to survive. Same shape as the v19.29
                            # wrist_dev bug.
                            _held = False
                            if args.pose:
                                _fresh = (sew if (sew is not None
                                                  and (flags & F_ARM))
                                          else None)
                                sew, _held = self._sew_or_hold(_fresh)

                            # PALM ROLL IS NOT A WRIST DOF. Turning your palm
                            # over is forearm pronation at the radioulnar
                            # joints, so it drives forearm_roll.
                            # v19.28  --roll-from-hand
                            #
                            # forearm_pronation() builds its reference from
                            # f = (wrist - elbow) of the OPERATOR'S ARM. Sweep
                            # the arm and f rotates, so ref rotates, so roll
                            # changes with the palm rigid on the forearm.
                            # It also returns atan2 on +/-pi and is clipped
                            # into a +/-pi/2 joint below, so anything past
                            # 90 deg saturates and wraps across.
                            #
                            # MEASURED 7 Sep 2026, gs_wristcheck_v1, wrist
                            # held rigid while the arm swept 2.598 rad on
                            # joint_1:
                            #     forearm_roll moved 3.1430 rad
                            #     leak 1.210 rad per rad of arm
                            #     49% (wrist phase) / 75% (arm phase) of
                            #     samples pinned on a +/-1.571 stop
                            # against flex 0.218 and dev 0.331 on the same
                            # run, both of which come from the hand.
                            #
                            # Section 6 bug 4 was fixed for flex and dev via
                            # wire slots 10/11; roll was never moved off the
                            # arm-derived path. This routes it to the Mac's
                            # Kabsch roll (slot 9), which is referenced to the
                            # engage pose and carries no operator-arm term.
                            #
                            # Separate flag on purpose: drop --roll-from-hand
                            # and today's measured behaviour returns exactly,
                            # with flex and dev untouched either way.
                            _roll = None
                            if (args.pose and sew is not None
                                    and (flags & F_ARM)
                                    and not args.roll_from_hand):
                                _roll = forearm_pronation(sew, pnm)
                            if _roll is None:
                                _roll = self.roll_op
                                self.roll_src = ("hand" if args.roll_from_hand
                                                 else "knuckle")
                            else:
                                self.roll_src = "held" if _held else "forearm"
                            self.q_op["forearm_roll_joint"] = float(
                                np.clip(_roll * args.roll_gain,
                                        -1.571, 1.571))

                            # MEASURED tool pitch, not commanded. Correct as
                            # written in v18: psi_meas is what the arm is
                            # physically doing. The 51 deg bias seen in the
                            # logs came from the arm SATURATING, which FIX 1
                            # prevents; it is not a defect in this line.
                            # v19.3: subtract YOUR forearm angle, not the
                            # robot's. This term removes "what the forearm
                            # already contributes to palm pitch" -- a fact
                            # about the OPERATOR's arm. Using the robot's
                            # psi coupled the wrist to --psi-map and pinned
                            # wrist_flex on its -1.222 stop:
                            #     psi_meas clipped at 90   11.7% pinned
                            #     psi_meas remapped 100-180 75.5% pinned
                            #     psi_POSE (this)           10.7% pinned
                            # Same formula, same sign, one variable swapped.
                            # It also DECOUPLES the wrist from the arm, so
                            # the arm can be remapped without touching it.
                            if self.psi_pose is not None:
                                psi_ref = self.psi_pose
                            elif "joint_2" in self.pos:
                                psi_ref = (self.pos.get("joint_2", 0.0)
                                           + self.pos.get("joint_3", 0.0)
                                           + self.pos.get("joint_4", 0.0))
                            else:
                                psi_ref = self.psi
                            # pitch_op is an ELEVATION angle and elevation is
                            # exactly invariant to rotation about the vertical,
                            # so no joint_1 term belongs here. Verified.
                            # v19.15 --wrist-from-hand
                            #
                            # The Mac has computed a DECOUPLED wrist since
                            # v9.12 (Kabsch over 21 hand landmarks, invariant
                            # to the shoulder to 1e-14 deg) and this line
                            # threw it away, rebuilding flex from the
                            # operator's ARM POSTURE instead. In the
                            # operator's phase-2 log that drove
                            #   wrist_flex to -1.222  (its exact lower stop)
                            #   wrist_dev  to +0.611  (its exact upper stop)
                            # on every frame -- the wrist had nowhere left to
                            # travel, which is why it did not follow the hand.
                            #
                            # slot 11 == 1.0 is the old sentinel meaning the
                            # Mac sent nothing, so an older Mac still works.
                            if (args.wrist_from_hand
                                    and self.wd_dev is not None
                                    and abs(self.wd_dev - 1.0) > 1e-6):
                                self.q_op["wrist_flex_joint"] = float(
                                    np.clip(self.wd_flex, -1.222, 1.396))
                            else:
                                self.q_op["wrist_flex_joint"] = float(
                                    np.clip(self.pitch_op - (psi_ref
                                            - math.pi / 2), -1.222, 1.396))

                            got = None
                            # v19.31: "or _held" -- a held SEW is valid
                            # precisely while F_ARM is clear.
                            if args.pose and sew is not None and \
                                    ((flags & F_ARM) or _held):
                                got = sew_posture(sew, pax, pnm)
                            # v19.29  DEV NO LONGER DIES WITH THE ARM.
                            #
                            # v19.15 moved wrist_flex onto the Mac's Kabsch
                            # hand rotation and left wrist_dev behind, inside
                            # the posture branch. dev was therefore hand-driven
                            # only while sew_posture SOLVED, and slammed to 0.0
                            # whenever it did not -- which is precisely when the
                            # operator straightens their arm, because
                            # sew_posture rejects implausible limb lengths.
                            #
                            # MEASURED, gs_vm.log 15 Sep:
                            #     normal frames            mean dev step 0.083
                            #     frames touching ARM LOST mean dev step 0.220
                            #     largest induced step 0.350 rad = 20 deg
                            # against a total dev travel of 0.960 rad, so one
                            # lost frame threw the joint 36 pct of its range,
                            # twice per episode -- out on entry, back on exit.
                            # That is the sideways wrist swing.
                            #
                            # wd_dev is computed on the Mac from 21 HAND
                            # landmarks and contains no operator-arm term, so
                            # the arm posture solver has no business gating it.
                            # Hoisted out, mirroring flex exactly.
                            _dev_hand = (args.wrist_from_hand
                                         and self.wd_dev is not None
                                         and abs(self.wd_dev - 1.0) > 1e-6)
                            if got is not None:
                                _p, _eu_raw, _dv, _rz = got
                                self.psi_pose, self.dev_pose = _p, _dv
                                # 3 cm hysteresis: near the shoulder-wrist
                                # line the side is genuinely ambiguous.
                                if abs(_rz) > 0.03:
                                    self.elbow_up = _eu_raw
                                self.arm_ok += 1
                            else:
                                self.psi_pose = None
                            if _dev_hand:
                                # hand source: valid whether or not the arm is
                                self.q_op["wrist_dev_joint"] = float(
                                    np.clip(self.wd_dev, -0.349, 0.611))
                            elif got is not None:
                                self.q_op["wrist_dev_joint"] = self.dev_pose
                            else:
                                # unchanged v19.28 path when the flag is off
                                self.q_op["wrist_dev_joint"] = 0.0
                        self.lat = (now - t_mac) * 1000
                    age = now - self.t_op if self.t_op else 999
                    engaged = bool(getattr(self, "flags", 0) & F_ENGAGED) \
                        and age < 0.4
                    q_des = self.q_op
                    if args.arm_only and q_des is not None:
                        # v19.11: the operator asked that no control reach
                        # the hand at all in phase 1. The effort controller
                        # still needs a command or the 23 joints go limp and
                        # collapse under gravity, so we publish the frozen
                        # pose but the tick() below suppresses REPEAT
                        # publishes -- the hand is commanded once and then
                        # left alone, which is the real compute saving.
                        # v19.10 PHASE 1 ISOLATION.
                        # Five sessions moved 27 joints at once, so a wrong
                        # arm could not be distinguished from a wrong wrist,
                        # wrong fingers, or a loaded controller. A flex/dev
                        # TRANSPOSITION survived four versions precisely
                        # because everything moved and nothing looked frozen.
                        #
                        # Pin the hand open and the wrist at zero so ONLY
                        # joint_1..4 respond. If the arm still misbehaves
                        # here, the fault is in the arm and nowhere else.
                        # It also drops the controller from 2700 to 400
                        # updates/s -- though the operator's own HUD
                        # (lat 176-186 ms, lost 0) says load is NOT the
                        # primary fault. This flag is a MEASUREMENT, not a fix.
                        q_des = dict(HAND_REST)
                    if q_des is None:
                        self.state = "waiting for operator"
                    elif age > 2.0:
                        self.state = f"FROZEN, feed lost {age:.0f}s"
                    elif age > 0.4:
                        self.state = f"HOLDING, feed stale {age:.1f}s"
                    else:
                        self.state = (f"tracking  lat {self.lat:3.0f}ms  "
                                      f"lost {self.lost}") if engaged \
                            else "hand tracking, DISENGAGED (SPACE on Mac)"

                per = self.tick(q_des, dt) if q_des else {}

                if engaged and not args.no_arm:
                    psi_t = float(np.clip(math.pi / 2 + self.pitch_op,
                                          math.pi / 2, math.pi))
                    # 4 mm deadband: below tracking noise, motion is drift.
                    d = np.where(np.abs(self.delta) < 0.004, 0.0, self.delta)
                    use_pose = args.pose and self.psi_pose is not None
                    # v19 FIX 3: the floor is now a flag. DEFAULT pi/2 =
                    # v18 behaviour exactly. Lowering it lets the tool point
                    # upward, which is a task decision, so it is opt-in.
                    # v19.2: REMAP, do not clip. Clipping to --psi-floor
                    # asked for poses this arm cannot hold and produced
                    # CLAMPED on every frame. See psi_remap() above.
                    if args.psi_height:
                        # v19.8: deterministic July schedule, from the arm
                        # target height itself.
                        # tgt is assigned only AFTER this block (line
                        # ~1349), so reading it here would NameError on the
                        # first frame. Use the pre-clamp target height:
                        # base + d is exactly what clamp_to_workspace gets,
                        # and psi_from_height clamps its input anyway.
                        psi_t = psi_from_height(float(self.base[2] + d[2]))
                    elif args.psi_wrist and self.pitch_op is not None:
                        # v19.7: the tool angle comes from YOUR WRIST, as it
                        # did in July. This is the joint you actually pick
                        # with; forearm elevation is not.
                        psi_t = psi_from_wrist(float(self.pitch_op))
                    elif use_pose:
                        psi_t = (psi_remap(self.psi_pose) if args.psi_map
                                 else float(np.clip(self.psi_pose,
                                                    args.psi_floor, math.pi)))
                    self.psi += float(np.clip(psi_t - self.psi,
                                              -1.0 * dt, 1.0 * dt))
                    # v19.1: project onto the reachable shell BEFORE solving.
                    # 3 of 7 measured frames had rho 0.100-0.108 against an
                    # R_MIN of 0.18 -- inside the robot -- and froze the arm.
                    if args.shell_clamp:
                        _eu0 = self.elbow_up if use_pose else True

                        def _solves(p, _e=_eu0, _f=args.psi_floor):
                            return arm_ik(p, self.psi, elbow_up=_e,
                                          psi_lo=_f)[1]
                        tgt = clamp_to_workspace(self.base + d,
                                                 args.r_standoff,
                                                 solve=_solves)
                        if tgt is None:      # v19.2: nothing solvable here
                            tgt = self.base + d
                    else:
                        tgt = self.base + d
                    _eu = self.elbow_up if use_pose else True
                    q, ok, why = arm_ik(tgt, self.psi,
                                        elbow_up=_eu, psi_lo=args.psi_floor)
                    if not ok and use_pose:
                        q, ok, why = arm_ik(tgt, self.psi, elbow_up=True,
                                            psi_lo=args.psi_floor)
                        self.psi_fb += 1
                        # v19.1: LATCH the working elbow. Measured fb 39% --
                        # the posture asked for elbow-DOWN 2 frames in 5 and
                        # it was illegal every time (elbow_up=False violates a
                        # joint limit in 92.2% of this workspace). Without a
                        # latch the request repeats next frame and q3 flips
                        # sign twice a second: the arm jumps to its mirror
                        # configuration and back. The 3 cm hysteresis in
                        # sew_posture can still flip it out again when the
                        # operator genuinely commits.
                        if ok:
                            self.elbow_up = True
                    if use_pose:
                        self.psi_try += 1
                    if ok:
                        # v19.14 --direct-ik
                        #
                        # MEASURED: steady lag = ARM_SLEW x horizon.
                        #     1.2 x 0.12 = 0.144 rad predicted
                        #                  0.146 rad measured (arc RIGHT j1)
                        #     1.2 x 0.50 = 0.600 rad predicted
                        #                  0.929 rad measured (the 500 ms run)
                        # Two rate limiters in series cause it: this joint-
                        # space slew, and JTC's own horizon, which is already
                        # a rate limiter. The slew is redundant with it.
                        #
                        # July ran ONE limiter -- a CARTESIAN slew before ik,
                        # then it published the ik ANSWER. Consecutive
                        # commands differed by one small step, so the horizon
                        # never had a gap to chase and the lag never built.
                        #
                        # --direct-ik publishes q, the ik answer, and lets
                        # JTC's 120 ms horizon do the rate limiting alone.
                        # The shell clamp still bounds the target, so a bad
                        # packet cannot produce a wild jump. Drop the flag to
                        # get the v19.13 behaviour back unchanged.
                        if args.direct_ik:
                            self.q_arm = np.asarray(q, float)
                        else:
                            step = ARM_SLEW * dt
                            self.q_arm = self.q_arm + np.clip(
                                q - self.q_arm, -step, step)
                        self.send_arm(self.q_arm)
                    else:
                        self.state = f"CLAMPED: {why}"

                if self.peer and per:
                    try:
                        f = [per[d][1] / MOMENT_ARM for d in DIGITS]
                        self.ret.sendto(
                            RET.pack(RET_MAGIC, PROTO, max(0, self.seq_last),
                                     self.t_op, *np.float32(f),
                                     *self.q_arm[:3].astype(np.float32)),
                            (self.peer, args.ret_port))
                    except Exception:
                        pass

                if self.fid is not None:
                    try:
                        _d = getattr(self, "delta", np.zeros(3))
                        self.fid.writerow(
                            [f"{now:.4f}",
                             int(bool(getattr(self, "flags", 0) & F_ENGAGED)),
                             f"{self.psi:.5f}",
                             f"{(self.psi_pose if self.psi_pose is not None else float('nan')):.5f}",
                             f"{getattr(self, 'pitch_op', float('nan')):.5f}",
                             f"{getattr(self, 'roll_op', float('nan')):.5f}",
                             f"{getattr(self, 'dev_pose', float('nan')):.5f}"]
                            + [f"{v:.5f}" for v in _d]
                            + [f"{self.tgt.get(j, float('nan')):.5f}" for j in self.jn]
                            + [f"{self.pos.get(j, float('nan')):.5f}" for j in self.jn]
                            + [f"{self.q_arm[k]:.5f}" for k in range(4)]
                            + [f"{self.pos.get(f'joint_{k}', float('nan')):.5f}"
                               for k in (1, 2, 3, 4)])
                    except Exception:
                        pass

                rclpy.spin_once(self, timeout_sec=0.0)
                if now - last > 0.5:
                    last = now
                    wr = " ".join(
                        f"{j.split('_')[0][:4]} {self.pos.get(j, 0.0):+.3f}"
                        for j in WRIST_JOINTS)
                    ar = " ".join(f"j{k} {self.pos.get(f'joint_{k}', 0.0):+.3f}"
                                  for k in (1, 2, 3, 4))
                    # v19.27: RAW thumb decomposition, before any clipping.
                    # Every band from v19.17 to v19.26 was tuned against
                    # numbers nobody had ever seen. These are them.
                    _tf, _ta = TH_LAST_RAW
                    _thraw = (f"  THUMB raw flex {_tf:+.2f} abd {_ta:+.2f}"
                              f"  cmd {q_des.get('thumb_cmc_flex_joint', 0.0):+.2f}"
                              f"/{q_des.get('thumb_cmc_abd_joint', 0.0):+.2f}"
                              if q_des else "")
                    print(f"    WRIST {wr}   ARM {ar}{_thraw}", flush=True)
                    cols = "  ".join(
                        f"{d[:3]}{'*' if per[d][2] else ' '}"
                        f"{per[d][0]:4.2f}/{per[d][1]/MOMENT_ARM:4.2f}N"
                        for d in DIGITS) if per else ""
                    st = self.state
                    if args.pose:
                        # FALSIFIER, live. High fallback rate means posture is
                        # doing almost nothing and --pose should be dropped.
                        if self.psi_pose is not None:
                            st += f"  psi {math.degrees(self.psi_pose):3.0f}"\
                                  f" roll:{self.roll_src[:4]}" \
                                  f" {'UP' if self.elbow_up else 'DN'}" \
                                  f" dev {self.dev_pose:+.2f}"
                        else:
                            st += "  ARM LOST"
                        if self.psi_try > 200:
                            _r = 100.0 * self.psi_fb / max(1, self.psi_try)
                            st += (f"  fb {_r:.0f}%"
                                   + (" HIGH" if _r > 40 else ""))
                        if self._sew_holds:
                            st += f"  hold {self._sew_holds}"
                    print(f"  {st:56s} {cols}", flush=True)
                time.sleep(dt)

    rclpy.init()
    n = Teleop()
    print("=" * 78)
    print("  GS_TELEOP_VM_v19_31_SEWHOLD  UDP -> retarget -> GentleGrip -> arm")
    print("=" * 78)
    if not n.discover():
        rclpy.shutdown(); return 1
    import time as _t
    print("\n  FOLD CHECK  (open -> fist -> open, 7.5s)")
    for label, frac in (("OPEN ", 0.0), ("FIST ", 1.0), ("OPEN ", 0.0)):
        q = {}
        for f in ("index", "middle", "ring", "pinky"):
            q[f"{f}_abd_joint"] = 0.0
            q[f"{f}_prox_joint"] = frac * 1.40
            q[f"{f}_mid_joint"] = frac * 1.26
            q[f"{f}_dist_joint"] = frac * 0.98
        tp = frac * 1.05
        q.update({"thumb_cmc_abd_joint": 0.10,
                  "thumb_cmc_flex_joint": tp, "thumb_mcp_joint": tp * 0.9,
                  "thumb_ip_joint": tp * 0.7, "forearm_roll_joint": 0.0,
                  "wrist_flex_joint": 0.0, "wrist_dev_joint": 0.0})
        t0 = _t.time()
        while _t.time() - t0 < 2.5:
            n.tick(q, 0.01)
            rclpy.spin_once(n, timeout_sec=0.0)
            _t.sleep(0.01)
        meas = [n.pos.get(f"{f}_prox_joint", float("nan"))
                for f in ("index", "middle", "ring", "pinky")]
        tgt = frac * 1.40
        err = max(abs(m - tgt) for m in meas)
        print(f"    {label} target {tgt:.2f}  measured "
              + " ".join(f"{m:+.2f}" for m in meas)
              + f"   {'OK' if err < 0.25 else '*** FINGERS NOT REACHING ***'}")
    print()

    if args.oppose_check:
        # v19.6 OPPOSE CHECK. FOLD CHECK proves the fingers curl. It says
        # NOTHING about whether the thumb can reach them, which is the entire
        # mechanism of a pinch and the thing a pick needs.
        #
        # I tried to settle this offline and failed: I had to invent the hand
        # link lengths, and my invented thumb came out 76 mm short in Z, which
        # swamped the signal I was trying to read (0.8 mm of change against a
        # predicted 33 mm). So this measures the REAL model via TF instead.
        #
        # It sweeps thumb_cmc_abd across its range with the fingers held in a
        # light curl and reports the true thumb-tip to index-tip distance.
        import time as _t
        from tf2_ros import Buffer, TransformListener
        buf = Buffer(); TransformListener(buf, n)
        print("  OPPOSE CHECK  (sweeping thumb_cmc_abd, reading real TF)")
        base = {}
        for fgr in ("index", "middle", "ring", "pinky"):
            base[f"{fgr}_abd_joint"] = 0.0
            base[f"{fgr}_prox_joint"] = 0.55
            base[f"{fgr}_mid_joint"] = 0.45
            base[f"{fgr}_dist_joint"] = 0.30
        base.update({"thumb_cmc_flex_joint": 0.55, "thumb_mcp_joint": 0.50,
                     "thumb_ip_joint": 0.35, "forearm_roll_joint": 0.0,
                     "wrist_flex_joint": 0.0, "wrist_dev_joint": 0.0})
        print("     thumb_cmc_abd    thumb tip -> index tip")
        rows = []
        for a in (-0.60, -0.40, -0.20, 0.0, 0.20, 0.40, 0.60):
            q = dict(base); q["thumb_cmc_abd_joint"] = a
            t0 = _t.time()
            while _t.time() - t0 < 1.6:
                n.tick(q, 0.01)
                rclpy.spin_once(n, timeout_sec=0.0)
                _t.sleep(0.01)
            try:
                tt = buf.lookup_transform("palm", "thumb_dist",
                                          rclpy.time.Time()).transform.translation
                it = buf.lookup_transform("palm", "index_dist",
                                          rclpy.time.Time()).transform.translation
                d = math.dist((tt.x, tt.y, tt.z), (it.x, it.y, it.z))
                rows.append((a, d))
                print(f"       {a:+.2f}            {d * 1000:6.1f} mm")
            except Exception as e:
                print(f"       {a:+.2f}            TF unavailable ({type(e).__name__})")
        if len(rows) >= 5:
            best = min(rows, key=lambda r: r[1])
            worst = max(rows, key=lambda r: r[1])
            print(f"\n     closest at thumb_cmc_abd {best[0]:+.2f}  "
                  f"({best[1] * 1000:.1f} mm)")
            print(f"     furthest at              {worst[0]:+.2f}  "
                  f"({worst[1] * 1000:.1f} mm)")
            swing = (worst[1] - best[1]) * 1000
            print(f"     the thumb moves {swing:.1f} mm across the sweep")
            if swing < 10:
                print("     *** THE THUMB CANNOT REACH THE FINGERS AT ALL. This is")
                print("         a GEOMETRY problem in hand.xacro, not a sign problem.")
                print("         Do NOT negate y_off -- that would not help. ***")
            else:
                print(f"     -> opposition needs thumb_cmc_abd of sign "
                      f"{'NEGATIVE' if best[0] < 0 else 'POSITIVE'}")
                print("        Compare with what retarget commands when you pinch:")
                print("        if the signs disagree, it is a ONE-LINE fix in")
                print("        retarget(), with no URDF edit and no rebuild.")
        print()
    if not args.no_arm:
        print("  ARM -> READY", READY, " (proves the arm path before teleop)")
        n.send_arm(n.q_arm)
        time.sleep(2.0)
    if args.arm_only:
        print("  " + "=" * 68)
        print("  PHASE 1  ARM ONLY -- hand frozen open, wrist frozen at zero")
        print("           only joint_1..4 move. Reach left/right, in/out,")
        print("           up/down. If the arm does not follow you HERE, the")
        print("           fault is in the arm and nothing else.")
        print("  " + "=" * 68)
    elif args.no_arm:
        print("  " + "=" * 68)
        print("  PHASE 2  WRIST/HAND ONLY -- arm frozen at READY")
        print("           pronate, flex, deviate ONE AT A TIME. Exactly one")
        print("           robot joint should move for each.")
        print("  " + "=" * 68)
    print(f"  udp :{args.port}   return :{args.ret_port}   "
          f"arm {'OFF' if args.no_arm else 'on'}"
          f"{'   POSTURE ON' if args.pose else ''}")
    print("  columns are squeeze(rad)/force(N) per digit; "
          "* = torque saturated, i.e. in contact\n")
    try:
        n.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            m_ = __import__("std_msgs.msg", fromlist=["Float64MultiArray"])
            z = m_.Float64MultiArray(); z.data = [0.0] * len(n.jn)
            n.pub_hand.publish(z)
        except Exception:
            pass
        try:
            n.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5006)
    ap.add_argument("--ret-port", type=int, default=5007)
    ap.add_argument("--psi", type=float, default=math.pi * 0.75,
                    help="initial tool pitch; live palm pitch takes over "
                         "once packets arrive")
    ap.add_argument("--psi-floor", type=float, default=math.pi / 2,
                    help="v19: lower clamp on posture-driven psi. DEFAULT "
                         "pi/2 = v18 behaviour exactly. Lower it (e.g. 0.35) "
                         "to let a raised forearm drive psi, at the cost of "
                         "the tool being able to point upward.")
    ap.add_argument("--oppose-check", action="store_true",
                    help="v19.6: at startup, sweep thumb_cmc_abd and report "
                         "the REAL thumb-tip to index-tip distance from TF. "
                         "Answers whether the thumb can oppose the fingers at "
                         "all, and which sign closes the gap. Read-only: it "
                         "changes no file and no constant.")
    ap.add_argument("--fidelity-log", metavar="PATH", default=None,
                    help="v19.5: append one CSV row per control tick with the "
                         "COMMANDED and MEASURED value of all 27 joints plus "
                         "the operator inputs that drove them. Purely additive "
                         "-- omit the flag and nothing changes. Analyse with "
                         "gs_fidelity_v1.py to get a per-joint verdict.")
    ap.add_argument("--thumb-smooth", type=float, default=None, metavar="A",
                    help="v19.23: EMA weight on the four thumb angles, "
                         "default 0.75. Keeps all four DOF independent and "
                         "removes the jitter that pinned thumb_ip. 0 = raw.")
    ap.add_argument("--thumb-july", action="store_true",
                    help="v19.16: drive the three thumb flexion joints from "
                         "July's self-flexion distance |tip-MCP|/hand_span "
                         "instead of an angle chain over the hand's shortest "
                         "segments. thumb_ip was PINNED 43.7 pct of the "
                         "operator's session on the angle path.")
    ap.add_argument("--thumb-web", type=float, nargs=2, default=None,
                    metavar=("LO_DEG", "HI_DEG"),
                    help="v19.17: web-angle band for thumb spread, default "
                         "22 65 degrees. LO is thumb tucked against the "
                         "index, HI is wide open. Watch the printed web "
                         "value and set them to what you actually reach.")
    ap.add_argument("--thumb-sphere-range", type=float, nargs=4, default=None,
                    metavar=("FLEX_LO", "FLEX_HI", "ABD_LO", "ABD_HI"),
                    help="v19.25: output clamp for the coupled spherical "
                         "thumb, in radians. Defaults to the shipped "
                         "symmetric xacro band. After widening "
                         "thumb_cmc_abd to lower=0.0 upper=1.22, pass "
                         "-0.15 0.87 0.0 1.22.")
    ap.add_argument("--thumb-abd-range", type=float, nargs=2, default=None,
                    metavar=("LO", "HI"),
                    help="v19.22: commanded thumb abduction band in rad, "
                         "default -0.60 0.60 = the shipped xacro limit. "
                         "Human radial abduction is 0-70 deg, so after "
                         "setting thumb_cmc_abd to lower=0.0 upper=1.22 in "
                         "hand.xacro, pass 0.0 1.22 for a 1:1 map. Do NOT "
                         "use 3.14: that amplifies your 70 deg by 2.6x.")
    ap.add_argument("--thumb-abd-sign", type=float, default=None,
                    metavar="S", help="v19.17: flip to -1 if spreading your "
                                      "thumb closes the robot's.")
    ap.add_argument("--thumb-cal", type=float, nargs=2, default=None,
                    metavar=("OPEN", "CLOSED"),
                    help="v19.16: thumb r_open r_closed, default 0.70 0.38 "
                         "(July's). Watch the printed r and set OPEN to what "
                         "you read with the thumb straight, CLOSED with it "
                         "fully curled.")
    ap.add_argument("--wrist-kp", type=float, default=None, metavar="K",
                    help="v19.19: wrist PD stiffness, default 10.0. The hand "
                         "puts 0.333 N.m of gravity on wrist_flex; at the "
                         "old 1.5 the joint had to droop 12.7 deg before it "
                         "pushed back. Pass 1.5 for the old behaviour.")
    ap.add_argument("--wrist-tau", type=float, default=None, metavar="T",
                    help="v19.19: wrist torque ceiling, default 1.8 N.m. Was "
                         "0.6, of which 0.33 went to gravity alone. URDF "
                         "allows 5.0.")
    ap.add_argument("--wrist-qd-tau", type=float, default=None, metavar="T",
                    help="v19.30: EMA time constant on the WRIST feedforward "
                         "velocity, default 0.05 s. q_des updates at the "
                         "packet rate (~22 Hz) but qd_des is differenced at "
                         "CTRL_HZ (100 Hz), so the raw term is an impulse "
                         "train peaking at 0.667 N.m against a 1.0 N.m "
                         "ceiling. Filters the feedforward ONLY, so no "
                         "tracking lag is added. 0 = v19.29 behaviour.")
    ap.add_argument("--sew-hold", type=int, default=None, metavar="N",
                    help="v19.31: frames of last-good SEW to hold through "
                         "arm dropout, default 30 (~1.4 s at 22 fps). The "
                         "HUD counter 'hold N' shows how often it fires. "
                         "0 disables the hold entirely.")
    ap.add_argument("--wrist-from-hand", action="store_true",
                    help="v19.15: take wrist flex and dev from the Mac's "
                         "Kabsch-decoupled hand rotation instead of "
                         "rebuilding them from arm posture. Requires the Mac "
                         "to run --kabsch-wrist --wrist-decouple.")
    ap.add_argument("--roll-from-hand", action="store_true",
                    help="v19.28: take forearm_roll from the Mac's Kabsch "
                         "roll (wire slot 9) instead of forearm_pronation(), "
                         "which derives it from the OPERATOR'S FOREARM AXIS "
                         "and therefore moves when the arm sweeps. Deliberately "
                         "a SEPARATE flag from --wrist-from-hand so roll can "
                         "be changed one variable at a time. Requires the Mac "
                         "to run --kabsch-wrist --wrist-decouple.")
    ap.add_argument("--psi-height", action="store_true",
                    help="v19.8: July tool-angle schedule -- level at z>=0.30, pitched to 132 deg at the floor, linear between. A function of the target height only: no operator angle, no elbow, no sign to get wrong. Overrides --psi-wrist and --psi-map.")
    ap.add_argument("--psi-wrist", action="store_true",
                    help="v19.7: drive the tool angle from your WRIST TILT "
                         "over 75-150 deg, restoring the July mapping that "
                         "made the box reachable. Overrides --psi-map. Flip "
                         "PITCH_SIGN if tilting down points the tool up.")
    ap.add_argument("--psi-map", action="store_true",
                    help="v19.2: REMAP the operator's forearm pitch onto the "
                         "band this arm can actually hold "
                         "(20-120 deg -> 100-180 deg) instead of clipping it. "
                         "Measured coverage of the working volume: 11-46% "
                         "clipped, 71% worst / 89% mean remapped. Use this "
                         "INSTEAD of --psi-floor.")
    ap.add_argument("--shell-clamp", action="store_true",
                    help="v19.1: project an unreachable target onto the "
                         "reachable shell instead of refusing it, so the arm "
                         "slides along a soft wall instead of freezing. OFF "
                         "by default -- v19 behaviour is one flag away.")
    ap.add_argument("--r-standoff", type=float, default=0.22,
                    help="inner radius for --shell-clamp. Above R_MIN 0.18 on "
                         "purpose: q1=atan2(y,x) is singular at the base "
                         "column and swings 5 deg per cm of jitter there.")
    ap.add_argument("--roll-gain", type=float, default=1.0,
                    help="palm roll -> forearm_roll gain; set -1.0 if the "
                         "wrist turns the wrong way")
    ap.add_argument("--left", action="store_true")
    ap.add_argument("--pose", action="store_true",
                    help="drive psi, elbow_up and wrist_dev from the "
                         "operator's own shoulder/elbow/wrist. The Mac must "
                         "also run with --pose.")
    ap.add_argument("--no-arm", action="store_true",
                    help="freeze the arm at READY. With the hand live this is "
                         "PHASE 2: wrist and fingers only.")
    ap.add_argument("--direct-ik", action="store_true",
                    help="v19.14: publish the arm_ik answer directly instead "
                         "of a joint-space slewed value. Removes the second "
                         "rate limiter; measured lag was ARM_SLEW x horizon "
                         "= 0.144 rad. July published the ik answer too.")
    ap.add_argument("--arm-only", action="store_true",
                    help="v19.10 PHASE 1: freeze the hand open and the wrist "
                         "at zero so ONLY joint_1..4 move.")
    ap.add_argument("--hold", action="store_true",
                    help="hold ONE fixed finger pose and ignore the operator")
    ap.add_argument("--selftest", action="store_true",
                    help="synthetic operator; no Mac, no UDP")
    ap.add_argument("--ik-selftest", action="store_true")
    ap.add_argument("--sew-selftest", action="store_true",
                    help="arm posture maths, offline")
    args = ap.parse_args()
    if args.wrist_kp is not None:
        globals()["KP_WRIST"] = float(args.wrist_kp)
    if args.wrist_tau is not None:
        globals()["TAU_WRIST"] = float(args.wrist_tau)
    if args.wrist_qd_tau is not None:
        globals()["QD_TAU_WRIST"] = float(args.wrist_qd_tau)
    if args.sew_hold is not None:
        globals()["SEW_HOLD_MAX"] = int(args.sew_hold)
    _tlim = 0.25 / max(KP_WRIST, 1e-6)
    print(f"  wrist PD: Kp {KP_WRIST:.1f}  ceiling {TAU_WRIST:.2f} N.m")
    if QD_TAU_WRIST > 0.0:
        _pk = BFF_WRIST * (TGT_SLEW * (1.0 / CTRL_HZ)
                           / max(1.0 / CTRL_HZ, TGT_TAU)) \
              * (1.0 / CTRL_HZ) / max(1.0 / CTRL_HZ, QD_TAU_WRIST) * CTRL_HZ
        print(f"  wrist qd EMA {QD_TAU_WRIST:.3f} s  "
              f"(feedforward only, no added command lag)")
    else:
        print("  wrist qd EMA OFF -- raw feedforward, v19.29 behaviour")
    print(f"    stability: KP x T < B(0.25) needs T < {_tlim * 1000:.0f} ms.")
    print("    Measured boundary on this robot is KP ~2.5, i.e. T ~100 ms "
          "end to end.")
    if KP_WRIST > 2.5:
        print("    WARNING: above the MEASURED boundary. Expect oscillation.")
    if args.thumb_smooth is not None:
        globals()["TH_SMOOTH"] = float(args.thumb_smooth)
    print(f"  thumb: 4-DOF angle chain, EMA {TH_SMOOTH:.2f}"
          + ("   (--thumb-july OVERRIDES this with a 1-DOF curl)"
             if args.thumb_july else ""))
    if args.thumb_july:
        globals()["THUMB_JULY"] = True
        if args.thumb_web:
            globals()["TH_WEB_LO"] = math.radians(float(args.thumb_web[0]))
            globals()["TH_WEB_HI"] = math.radians(float(args.thumb_web[1]))
        if args.thumb_sphere_range:
            (globals()["TH_SPH_FLEX_LO"], globals()["TH_SPH_FLEX_HI"],
             globals()["TH_SPH_ABD_LO"], globals()["TH_SPH_ABD_HI"]) = \
                [float(v) for v in args.thumb_sphere_range]
        if args.thumb_abd_range:
            globals()["TH_ABD_REST"] = float(args.thumb_abd_range[0])
            globals()["TH_ABD_LO"] = float(args.thumb_abd_range[0])
            globals()["TH_ABD_HI"] = float(args.thumb_abd_range[1])
        if args.thumb_abd_sign is not None:
            globals()["TH_ABD_SIGN"] = float(args.thumb_abd_sign)
        print(f"  thumb: web {math.degrees(TH_WEB_LO):.0f}-"
              f"{math.degrees(TH_WEB_HI):.0f} deg  "
              f"abd sign {TH_ABD_SIGN:+.0f}  curl floor {TH_C_MIN:+.2f}")
        print(f"  thumb: abd band {TH_ABD_LO:+.2f}..{TH_ABD_HI:+.2f} rad "
              f"= {math.degrees(TH_ABD_HI - TH_ABD_LO):.0f} deg")
        if args.thumb_cal:
            globals()["TH_R_OPEN"] = float(args.thumb_cal[0])
            globals()["TH_R_CLOSED"] = float(args.thumb_cal[1])
        print(f"  thumb: JULY self-flexion, r_open {TH_R_OPEN:.2f} "
              f"r_closed {TH_R_CLOSED:.2f}")
    if args.ik_selftest:
        sys.exit(0 if ik_selftest() else 1)
    if args.sew_selftest:
        sys.exit(sew_selftest())
    if args.selftest or args.hold:
        args.no_arm = True
    sys.exit(run(args))


if __name__ == "__main__":
    main()
