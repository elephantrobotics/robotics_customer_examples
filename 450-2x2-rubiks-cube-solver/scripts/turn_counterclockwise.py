"""turn_counterclockwise.py — Rotate the cube top layer 90° counterclockwise."""
import sys, os, time
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import get_robot, close_robot, gripper_open, gripper_close
from mycobot_config import TURN_SPEED, WAIT_AFTER_TURN, LAST_TURN_MARKER
from turn_j6_util import turn_j6


def turn_counterclockwise():
    print("\n" + "=" * 50)
    print("[turn_counterclockwise] top layer 90° counterclockwise")
    print("=" * 50)
    
    # Defensive close — make sure the cube is grasped
    print("  [defensive] gripper CLOSE — make sure the cube is grasped")
    gripper_close()
    time.sleep(0.3)
    
    # j6 -90°
    turn_j6(-90.0, speed=TURN_SPEED, wait_after=WAIT_AFTER_TURN)
    
    # OPEN — the top layer settles back into the fixture
    print("  gripper OPEN — the top layer settles back into the fixture")
    gripper_open()
    time.sleep(0.3)
    
    # Write the marker file — tell tilt_y the previous step was counterclockwise
    with open(LAST_TURN_MARKER, 'w') as f:
        f.write('ccw')
    print(f"  [marker] writing .last_turn = ccw")
    
    print("[turn_counterclockwise] Done.")


if __name__ == "__main__":
    turn_counterclockwise()
    close_robot()
else:
    turn_counterclockwise()
