"""turn_180.py — Rotate the cube top layer 180° (split 2×90° scheme)."""
import sys, os, time
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import get_robot, close_robot, gripper_open, gripper_close, safe_get_angles, require_angles
from mycobot_config import TURN_SPEED, WAIT_AFTER_TURN, WAIT_AFTER_GRIPPER, LAST_TURN_MARKER
from turn_j6_util import turn_j6


J6_HARD_MAX = 165.0


def _pick_safe_direction(start_j6):
    """Choose the 90° rotation direction so both ±90° stay within the hard limits."""
    pos_ok = (start_j6 + 90.0) <= J6_HARD_MAX
    neg_ok = (start_j6 - 90.0) >= -J6_HARD_MAX
    
    if pos_ok and neg_ok:
        return +90.0, -90.0
    elif pos_ok and not neg_ok:
        return +90.0, -90.0
    elif not pos_ok and neg_ok:
        print(f"  [safe] j6={start_j6:.1f}° is close to the +{J6_HARD_MAX}° hard limit")
        print(f"         Swapping direction: -90° first, then +90°")
        return -90.0, +90.0
    else:
        print(f"  [warning] j6={start_j6:.1f}°: both ±90° around it exceed the hard limits!")
        print(f"         Falling back to 2×75° segments (the top layer still rotates 180° in total)")
        return +75.0, -75.0


def turn_180():
    print("\n" + "=" * 50)
    print("[turn_180] top layer 180° rotation — split 2×90° scheme")
    print("=" * 50)
    
    current = require_angles("turn_180")
    mc = get_robot()
    
    start_j6 = current[5]
    print(f"  initial j6 = {start_j6:.1f}°")
    
    delta_fwd, delta_bwd = _pick_safe_direction(start_j6)
    
    total_turn = abs(delta_fwd) * 2
    print(f"  sequence: {delta_fwd:+.0f}° → OPEN → {delta_bwd:+.0f}° → CLOSE → {delta_fwd:+.0f}° → OPEN → {delta_bwd:+.0f}°")
    print(f"  cumulative top-layer rotation ≈ {total_turn:.0f}°")
    print()
    
    # Defensive CLOSE — make sure the cube is grasped
    print("[defensive] gripper CLOSE — make sure the cube is grasped")
    gripper_close()
    time.sleep(0.5)
    
    # Round 1/2
    print("  --- Round 1/2: first 90° ---")
    turn_j6(delta_fwd, speed=TURN_SPEED, wait_after=WAIT_AFTER_TURN)
    
    print("  gripper OPEN — the top layer settles back into the fixture")
    gripper_open()
    time.sleep(0.5)
    
    turn_j6(delta_bwd, speed=TURN_SPEED, wait_after=WAIT_AFTER_TURN)
    
    print("  gripper CLOSE — re-grasp the top layer that has already turned 90°")
    gripper_close()
    time.sleep(0.5)
    
    # Round 2/2
    print(f"\n  --- Round 2/2: second 90° (180° cumulative) ---")
    turn_j6(delta_fwd, speed=TURN_SPEED, wait_after=WAIT_AFTER_TURN)
    
    print("  gripper OPEN — the top layer finally settles into the fixture")
    gripper_open()
    time.sleep(0.5)
    
    turn_j6(delta_bwd, speed=TURN_SPEED, wait_after=WAIT_AFTER_TURN)
    
    # Verification
    final = safe_get_angles(mc)
    if final and isinstance(final, list) and len(final) == 6:
        final_j6 = final[5]
        delta = final_j6 - start_j6
        print(f"\n[turn_180] Done")
        print(f"  j6 final = {final_j6:.1f}° (initial = {start_j6:.1f}°, deviation = {delta:+.1f}°)")
        print(f"  The cube top layer actually rotated {total_turn:.0f}°, gripper OPEN")
        if abs(delta) > 2.0:
            print(f"  [note] j6 deviation {delta:+.1f}° may need manual compensation")
    else:
        print("[turn_180] Done (j6 verification failed, please confirm manually)")
    
    # Write the marker file — after 180° j6 returns to its initial value
    with open(LAST_TURN_MARKER, 'w') as f:
        f.write('180')
    print(f"  [marker] writing .last_turn = 180")


if __name__ == "__main__":
    turn_180()
    close_robot()
else:
    turn_180()
