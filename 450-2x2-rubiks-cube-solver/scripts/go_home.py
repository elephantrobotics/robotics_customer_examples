"""go_home.py — Return to the HOME pose."""
import sys
import os
import time

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import get_robot, move_to, gripper_open, close_robot
from mycobot_config import HOME_POSE, MOVE_SPEED, WAIT_AFTER_MOVE


def go_home(y_axis=False, open_gripper=False):
    """Return to the HOME pose."""
    angles = list(HOME_POSE)
    if y_axis:
        angles[5] -= 90.0  # j6 -= 90° to match pick_y
    
    pose_label = "HOME-Y" if y_axis else "HOME"
    print(f"[go_home] Moviendo a {pose_label} (y_axis={y_axis}, open_gripper={open_gripper})...")
    
    if open_gripper:
        gripper_open()
    
    move_to(angles, speed=MOVE_SPEED, wait=WAIT_AFTER_MOVE, label=pose_label)
    
    print(f"[go_home] Llegado a {pose_label}.")
    return angles


if __name__ == "__main__":
    y_axis = "--y" in sys.argv
    open_gripper = "--open" in sys.argv
    go_home(y_axis=y_axis, open_gripper=open_gripper)
    close_robot()
elif __name__ == "scripts.go_home":
    go_home()
