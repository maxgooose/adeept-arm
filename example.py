"""
Pick something up on the left and put it down on the right.

    py example.py            run it on the arm
    py example.py --sim      dry run, no arm needed

The angles are a starting point. Use "py arm.py jog" to find the ones that suit your table,
then put them here.
"""

import sys

from arm import Arm, ArmError

PICK = dict(base=135, shoulder=60, elbow=120, wrist=90)     # over the object
PLACE = dict(base=45, shoulder=60, elbow=120, wrist=90)     # over the drop-off
CARRY = dict(shoulder=90, elbow=90)                         # lifted, clear of the table


def main():
    with Arm(sim="--sim" in sys.argv) as arm:
        arm.home()
        arm.grip("open")

        arm.move(**PICK, seconds=2)
        arm.grip("close", seconds=0.8)
        arm.move(**CARRY, seconds=1.5)

        arm.move(base=PLACE["base"], seconds=2)
        arm.move(**PLACE, seconds=1.5)
        arm.grip("open", seconds=0.8)

        arm.move(**CARRY, seconds=1.5)
        arm.home()
        print("Done. Pose:", arm.pose())


if __name__ == "__main__":
    try:
        main()
    except ArmError as e:
        sys.exit(str(e))
