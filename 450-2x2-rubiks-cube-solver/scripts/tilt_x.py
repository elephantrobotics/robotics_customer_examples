"""tilt_x.py — Flip the cube around the X axis."""
import sys, os, time
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import get_robot, move_to, gripper_open, gripper_close, close_robot, require_angles
from mycobot_config import (
    TILT_X_POSE, HOME_POSE,
    MOVE_SPEED, TILT_SPEED,
    WAIT_AFTER_MOVE, WAIT_AFTER_TILT,
    LAST_TURN_MARKER,
)


def _clear_last_turn_marker():
    """Clear the .last_turn marker — tilt consumed the cube, so the marker is invalid"""
    try:
        if os.path.exists(LAST_TURN_MARKER):
            os.remove(LAST_TURN_MARKER)
    except Exception:
        pass


def tilt_x():
    print("\n" + "=" * 50)
    print("[tilt_x] Flip around the X axis")
    print("=" * 50)
    
    current = require_angles("tilt_x")
    mc = get_robot()
    
    target_j6 = TILT_X_POSE[5]
    print(f"  Current j6 = {current[5]:.1f}°")
    print(f"  TILT_X_POSE built-in j6 = {target_j6:.1f}° — this angle must be reached exactly!")
    
    # Paso 0: defensive CLOSE
    print("\n[tilt_x] Paso 0: gripper CLOSE — grasp the cube")
    gripper_close()
    time.sleep(0.5)
    
    # Paso 1: HOME_POSE arm-lift transition
    print(f"\n[tilt_x] Paso 1: SAFE_POSE = HOME_POSE (lift the arm upward)")
    print(f"  SAFE: {[round(a,1) for a in HOME_POSE]}")
    move_to(HOME_POSE, speed=MOVE_SPEED, wait=WAIT_AFTER_MOVE, label="tilt_x_safe")

    # Paso 2: full 6-joint TILT_X_POSE
    print(f"\n[tilt_x] Paso 2: TILT_X_POSE (flip to the taught pose)")
    print(f"  TILT: {[round(a,1) for a in TILT_X_POSE]}")
    move_to(TILT_X_POSE, speed=TILT_SPEED, wait=WAIT_AFTER_TILT, label="tilt_x_flip")
    
    # Paso 3: Open
    print("\n[tilt_x] Release the cube; the new top face settles into the fixture")
    gripper_open()
    time.sleep(0.5)
    
    final = mc.get_angles()
    if final and isinstance(final, list) and len(final) == 6:
        print(f"\n[tilt_x] Done. Final position = {[round(a,1) for a in final]}")
        print(f"  j6 final = {final[5]:.1f}° (target TILT j6 = {target_j6:.1f}°, deviation = {final[5]-target_j6:+.1f}°)")
    else:
        print("[tilt_x] Done (j6 verification failed)")
    
    _clear_last_turn_marker()
    print("  [clear marker] removing .last_turn")


if __name__ == "__main__":
    tilt_x()
    close_robot()
else:
    tilt_x()
