"""place.py — Place the cube and return to HOME."""
import sys
import os

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_helper import gripper_open, close_robot
from mycobot_config import LAST_TURN_MARKER
import go_home


def _clear_last_turn_marker():
    """Clear .last_turn — after place it is a brand new cycle."""
    try:
        if os.path.exists(LAST_TURN_MARKER):
            os.remove(LAST_TURN_MARKER)
            print("  [clear marker] removing .last_turn")
    except Exception:
        pass


def place():
    """Place the cube."""
    print("\n" + "=" * 50)
    print("[place] SOLTAR CUBO EN FIXTURE")
    print("=" * 50)
    
    print("[place] Abriendo gripper...")
    gripper_open()
    
    print("[place] Yendo a HOME...")
    go_home.go_home(y_axis=False, open_gripper=False)
    
    print("[place]  Cubo soltado, robot en HOME.")
    _clear_last_turn_marker()


if __name__ == "__main__":
    place()
    close_robot()
else:
    place()
