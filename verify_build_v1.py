#!/usr/bin/env python3
# =============================================================================
#  verify_build_v1.py        GentleStack :: WHAT IS ACTUALLY LOADED?
# =============================================================================
#  BANNER FINGERPRINT: VERIFY_BUILD_v1
#
#  WHY THIS EXISTS
#    `ros2 topic echo /robot_description --once | grep -c ...` returned 0 on a
#    session that definitely had a hand loaded. That is not a build problem --
#    it is a QoS problem, and it means the verification step everyone relies on
#    has been silently useless.
#
#    /robot_description is published with TRANSIENT_LOCAL durability (latched):
#    robot_state_publisher publishes it once at startup and the middleware
#    retains it for late subscribers. `ros2 topic echo` subscribes with the
#    DEFAULT durability, which is VOLATILE. A volatile subscriber never
#    receives a retained message from a transient-local publisher, so echo sits
#    there with nothing, and grep dutifully counts zero.
#
#    This is exactly the failure mode the version-fingerprint discipline was
#    invented to prevent, wearing a disguise: the check reports "not loaded"
#    whether the build is stale OR fresh.
#
#  WHAT IT CHECKS
#    1. The file on disk        (source of truth for what you edited)
#    2. xacro processes cleanly (catches an edit that broke the XML)
#    3. The LOADED description  (via the robot_state_publisher parameter, which
#                                needs no QoS matching at all)
#    4. Agreement between them  (the actual question)
#
#  USAGE
#    python3 verify_build_v1.py
#    python3 verify_build_v1.py --marker "0.031 0.024 0.026" --expect 1
# =============================================================================

import argparse
import os
import subprocess
import sys

XACRO_HAND = os.path.expanduser(
    "~/arm_ws/src/my_arm_description/urdf/hand.xacro")
XACRO_TOP = os.path.expanduser(
    "~/arm_ws/src/my_arm_description/urdf/my_arm.urdf.xacro")


def banner(t):
    print("\n" + "=" * 78 + f"\n  {t}\n" + "=" * 78)


def sh(cmd, timeout=60):
    try:
        r = subprocess.run(cmd, shell=True, capture_output=True,
                           text=True, timeout=timeout)
        return r.returncode, r.stdout, r.stderr
    except Exception as e:
        return 1, "", str(e)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--marker", default="0.031 0.024 0.026",
                    help="string to count; default = thenar block geometry")
    ap.add_argument("--expect", type=int, default=1,
                    help="expected count in the LOADED description "
                         "(1 = visual only, thenar collision removed)")
    args = ap.parse_args()

    banner("VERIFY_BUILD_v1")
    print(f"  marker : \"{args.marker}\"")
    print(f"  expect : {args.expect} occurrence(s) in the loaded description")

    ok = True

    # ---- 1. file on disk ----------------------------------------------------
    banner("1. FILE ON DISK")
    if not os.path.isfile(XACRO_HAND):
        print(f"  MISSING: {XACRO_HAND}")
        return 1
    src = open(XACRO_HAND).read()
    n_disk = src.count(args.marker)
    print(f"  {XACRO_HAND}")
    print(f"  occurrences: {n_disk}")
    if n_disk == args.expect:
        print("  OK -- the edit is on disk.")
    else:
        print(f"  MISMATCH -- expected {args.expect}. The edit did not apply,")
        print("  or applied twice, or you are looking at the wrong file.")
        ok = False

    # ---- 2. does xacro still process? --------------------------------------
    banner("2. XACRO PROCESSES")
    top = XACRO_TOP if os.path.isfile(XACRO_TOP) else None
    if top is None:
        print("  top-level xacro not found; skipping")
    else:
        rc, out, err = sh(f"xacro {top}")
        if rc != 0:
            if "PackageNotFoundError" in err and "my_arm_description" in err:
                print("  xacro can't find 'my_arm_description' on this shell's")
                print("  AMENT_PREFIX_PATH. That means the arm_ws overlay is")
                print("  not sourced in THIS terminal -- a different workspace")
                print("  is (ros2_ws, for the warehouse project). Run:")
                print("      source ~/arm_ws/install/setup.bash")
                print("  then re-run this script in the SAME terminal.")
                print("  (This step only checks the file parses; step 3 checks")
                print("  the running simulation directly and does not need")
                print("  arm_ws sourced to succeed -- if step 3 passes, the")
                print("  sim itself is fine regardless of this shell's overlay.)")
            else:
                print("  XACRO FAILED. The description will not load at all:")
                print("  " + err.strip()[:400])
            print("\n  Continuing to step 3 (the check that actually matters).")
            top = None
        n_proc = out.count(args.marker)
        print(f"  processed OK, {len(out)} chars")
        print(f"  occurrences after processing: {n_proc}")
        if n_proc != args.expect:
            print(f"  MISMATCH -- expected {args.expect}. Something in the")
            print("  xacro pipeline is substituting or dropping this element.")
            ok = False
        else:
            print("  OK -- survives xacro processing.")

    # ---- 3. what is LOADED --------------------------------------------------
    banner("3. LOADED DESCRIPTION")
    print("  NOTE: `ros2 topic echo /robot_description` does NOT work here.")
    print("  That topic is TRANSIENT_LOCAL (latched) and echo subscribes")
    print("  VOLATILE by default, so it receives nothing and grep counts 0")
    print("  whether the build is fresh or stale. Reading the parameter off")
    print("  robot_state_publisher avoids QoS entirely.\n")

    rc, out, err = sh("ros2 param get /robot_state_publisher robot_description",
                      timeout=30)
    if rc != 0 or not out.strip():
        print("  Could not read the parameter. Is robot_state_publisher up?")
        print("      ros2 node list | grep robot_state_publisher")
        print("\n  If you prefer the topic, the QoS-correct form is:")
        print("      ros2 topic echo /robot_description --once \\")
        print("           --qos-durability transient_local | grep -c '<marker>'")
        ok = False
    else:
        n_live = out.count(args.marker)
        print(f"  loaded description: {len(out)} chars")
        print(f"  occurrences: {n_live}")
        if n_live == args.expect:
            print("  OK -- the running simulation has the edited hand.")
        else:
            print(f"  MISMATCH -- expected {args.expect}, found {n_live}.")
            if n_live > args.expect:
                print("  The OLD build is still loaded. colcon build, source,")
                print("  and relaunch Gazebo. Nothing measured until then is")
                print("  about the hand you think you are testing.")
            ok = False

    banner("VERDICT")
    print("  ALL CHECKS PASSED" if ok else "  DO NOT PROCEED -- see above")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
