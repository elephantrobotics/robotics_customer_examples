"""pick_y.py — Pick the cube along the Y axis."""
import sys, os, time
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import get_robot, move_to, gripper_open, gripper_close, close_robot, move_home
from mycobot_config import PICK_Y_POSE, MOVE_SPEED, WAIT_AFTER_MOVE, LAST_TURN_MARKER


def _clear_last_turn_marker():
    """Clear .last_turn — the gripper orientation info is stale after re-picking."""
    try:
        if os.path.exists(LAST_TURN_MARKER):
            os.remove(LAST_TURN_MARKER)
            print("  [clear marker] removing .last_turn")
    except Exception:
        pass


def pick_y():
    print("\n" + "=" * 50)
    print("[pick_y] AGARRAR CUBO — EJE Y (quedando sobre fixture)")
    print("=" * 50)
    
    mc = get_robot()
    
    gripper_open()
    move_home()
    time.sleep(0.5)
    
    print("[pick_y] Bajando a PICK_Y_POSE...")
    move_to(PICK_Y_POSE, speed=MOVE_SPEED, wait=WAIT_AFTER_MOVE, label="pick_y_descend")
    
    gripper_close()
    time.sleep(0.3)
    
    print("[pick_y]  Cubo agarrado por eje Y. Quedamos sobre fixture.")
    print("[pick_y]  Listo para turn j6 o tilt_y.")
    _clear_last_turn_marker()


if __name__ == "__main__":
    pick_y()
    close_robot()
else:
    pick_y()
