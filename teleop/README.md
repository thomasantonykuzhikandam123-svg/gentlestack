# teleop

These two scripts are the live half of the system. They are COPIES.

- `gs_teleop_vm.py`     runs on the simulation VM, reads UDP, drives the arm
- `gs_mac_teleop_v9.py` runs on the Mac, reads the iPhone, sends UDP

The originals live in each machine's home directory, which is where they are
actually launched from. That means this folder goes stale the moment either is
patched.

Before committing, re-sync:

    cp ~/gs_teleop_vm.py ~/arm_ws/teleop/

and from the Mac:

    scp ~/gs_mac_teleop_v9.py <vm>:~/arm_ws/teleop/

Each file's version banner is near the top. Check it matches what you ran.
