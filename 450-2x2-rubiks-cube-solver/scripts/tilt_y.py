"""tilt_y.py — Flip the cube around the Y axis."""
import sys, os, time
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import get_robot, move_to, gripper_open, gripper_close, close_robot, require_angles
from mycobot_config import (
    TILT_Y_POSE, TILT_Y_POSE_DEFAULT, TILT_Y_POSE_AFTER_CW, TILT_Y_POSE_AFTER_CCW,
    HOME_POSE,
    MOVE_SPEED, TILT_SPEED,
    WAIT_AFTER_MOVE, WAIT_AFTER_TILT,
    LAST_TURN_MARKER,
)


def _select_tilt_y_pose():
    """Read the marker file and select the correct TILT_Y_POSE."""
    last_turn = None
    try:
        if os.path.exists(LAST_TURN_MARKER):
            with open(LAST_TURN_MARKER, 'r') as f:
                last_turn = f.read().strip()
    except Exception:
        last_turn = None
    
    if last_turn == 'cw':
        pose = TILT_Y_POSE_AFTER_CW
        reason = "previous step was turn_clockwise → special j6=10°"
    else:
        pose = TILT_Y_POSE_DEFAULT
        reason = f"default (previous step={last_turn or 'none'}) → j6=-165°"
    
    return pose, last_turn, reason


def tilt_y():
    print("\n" + "=" * 50)
    print("[tilt_y] Flip around the Y axis")
    print("=" * 50)
    
    tilt_pose, last_turn, reason = _select_tilt_y_pose()
    target_j6 = tilt_pose[5]
    
    print(f"  [select POSE] {reason}")
    print(f"  TILT_Y_POSE = {[round(a,1) for a in tilt_pose]}")
    
    current = require_angles("tilt_y")
    mc = get_robot()
    
    print(f"  Current j6 = {current[5]:.1f}° → target j6 = {target_j6:.1f}°")
    
    # Paso 0: defensive CLOSE
    print("\n[tilt_y] Paso 0: gripper CLOSE — grasp the cube")
    gripper_close()
    time.sleep(0.5)
    
    # Paso 1: HOME_POSE arm-lift transition
    print(f"\n[tilt_y] Paso 1: SAFE_POSE = HOME_POSE")
    print(f"  SAFE: {[round(a,1) for a in HOME_POSE]}")
    move_to(HOME_POSE, speed=MOVE_SPEED, wait=WAIT_AFTER_MOVE, label="tilt_y_safe")

    # Paso 2: TILT_Y_POSE
    print(f"\n[tilt_y] Paso 2: TILT_Y_POSE (flip to the taught pose)")
    print(f"  TILT: {[round(a,1) for a in tilt_pose]}")
    move_to(tilt_pose, speed=TILT_SPEED, wait=WAIT_AFTER_TILT, label="tilt_y_flip")
    
    # Paso 3: Open
    print("\n[tilt_y] Release the cube; the new top face settles into the fixture")
    gripper_open()
    time.sleep(0.5)
    
    final = mc.get_angles()
    if final and isinstance(final, list) and len(final) == 6:
        print(f"\n[tilt_y] Done. Final position = {[round(a,1) for a in final]}")
        print(f"  j6 final = {final[5]:.1f}° (target = {target_j6:.1f}°, deviation = {final[5]-target_j6:+.1f}°)")
    else:
        print("[tilt_y] Done (j6 verification failed)")
    
    try:
        if os.path.exists(LAST_TURN_MARKER):
            os.remove(LAST_TURN_MARKER)
            print("  [clear marker] removing .last_turn")
    except Exception:
        pass


if __name__ == "__main__":
    tilt_y()
    close_robot()
else:
    tilt_y()
