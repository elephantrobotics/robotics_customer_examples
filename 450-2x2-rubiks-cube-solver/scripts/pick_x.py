"""pick_x.py — Pick the cube along the X axis."""
import sys, os, time
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import get_robot, move_to, gripper_open, gripper_close, close_robot, move_home
from mycobot_config import PICK_X_POSE, MOVE_SPEED, WAIT_AFTER_MOVE, LAST_TURN_MARKER


def _clear_last_turn_marker():
    """Clear .last_turn — the gripper orientation info is stale after re-picking."""
    try:
        if os.path.exists(LAST_TURN_MARKER):
            os.remove(LAST_TURN_MARKER)
            print("  [clear marker] removing .last_turn")
    except Exception:
        pass


def pick_x():
    print("\n" + "=" * 50)
    print("[pick_x] AGARRAR CUBO — EJE X (quedando sobre fixture)")
    print("=" * 50)
    
    mc = get_robot()
    
    # HOME first to align the joints
    gripper_open()
    move_home()
    time.sleep(0.5)
    
    # Descend to the pick_x pose
    print("[pick_x] Bajando a PICK_X_POSE...")
    move_to(PICK_X_POSE, speed=MOVE_SPEED, wait=WAIT_AFTER_MOVE, label="pick_x_descend")
    
    gripper_close()
    time.sleep(0.3)
    
    # Do not lift back to HOME; stay above the fixture so the following turn/tilt can operate directly
    print("[pick_x]  Cubo agarrado por eje X. Quedamos sobre fixture.")
    print("[pick_x]  Listo para turn j6 o tilt_x.")
    _clear_last_turn_marker()


if __name__ == "__main__":
    pick_x()
    close_robot()
else:
    pick_x()
