"""mycobot_helper.py — myCobot Pro 450 + myGripper F100 controller."""

import sys
import os
import time

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from mycobot_config import (
    ROBOT_IP, ROBOT_PORT,
    HOME_POSE,
    MOVE_SPEED, TILT_SPEED, TURN_SPEED, GRIPPER_SPEED,
    GRIPPER_ID, GRIPPER_OPEN_ANGLE, GRIPPER_HOLD_ANGLE,
    GRIPPER_RELEASE_ANGLE, GRIPPER_TORQUE,
    WAIT_AFTER_MOVE, WAIT_AFTER_TILT, WAIT_AFTER_GRIPPER, WAIT_AFTER_TURN,
    USE_POWER_ON,
)


# Singleton connection
_robot = None

def get_robot():
    """Return a connected Pro450Client singleton."""
    global _robot
    if _robot is not None:
        return _robot
    
    try:
        from pymycobot import Pro450Client
    except ImportError:
        raise RuntimeError("[ERROR] pymycobot not installed: pip install pymycobot==4.0.7b7+p1")
    
    print(f"[myCobot] Conectando Pro450Client TCP {ROBOT_IP}:{ROBOT_PORT}...")
    _robot = Pro450Client(ROBOT_IP, ROBOT_PORT)
    
    # Power on
    if USE_POWER_ON:
        try:
            if _robot.is_power_on() != 1:
                print("[myCobot] Power ON...")
                _robot.power_on()
                time.sleep(1.0)
            else:
                print("[myCobot] Ya esta encendido.")
        except Exception as e:
            print(f"[WARN] power_on fallo: {e}")

    # After a TCP rebuild the motors need warm-up, otherwise the first steps are dropped by the firmware
    print("[myCobot] Warm-up TCP nuevo...")
    time.sleep(2.5)

    angles = safe_get_angles(_robot, retries=8)
    if angles is None:
        _robot = None
        raise RuntimeError(
            "[ERROR] No pude leer angulos tras warm-up.\n"
            "  - Pro 450 encendido?\n"
            f"  - IP {ROBOT_IP} correcta?\n"
            "  - PC y Pro 450 en misma red?"
        )
    print(f"[myCobot] Conectado OK. Angulos actuales: {angles}")
    
    return _robot


def close_robot():
    global _robot
    if _robot is not None:
        try:
            _robot.close()
        except Exception:
            pass
        _robot = None
        print("[myCobot] Conexion cerrada.")


def reconnect_robot(reason=""):
    """Discard the current TCP socket and open a new one."""
    global _robot, _gripper_ready
    print(f"[myCobot] RECONNECT{' — ' + reason if reason else ''}")
    try:
        if _robot is not None:
            _robot.close()
    except Exception:
        pass
    _robot = None
    _gripper_ready = False          # Reset to False after reconnect; speed/torque must be re-sent
    try:
        from turn_j6_util import reset_warm_up
        reset_warm_up()
    except Exception:
        pass
    return get_robot()


# myGripper F100 — pymycobot API
#
#   set_pro_gripper_speed(speed, gripper_id=14)
#   set_pro_gripper_angle(angle, gripper_id=14)   # 2nd parameter is id, not speed
#   set_pro_gripper_open(gripper_id=14)
#   set_pro_gripper_close(gripper_id=14)

_gripper_ready = False

GRIPPER_MOVE_EPS = 3.0     # Minimum angle change meaning the gripper "really moved"
GRIPPER_AT_TARGET_TOL = 15.0  # Already at that position -> no further action needed
GRIPPER_MAX_ATTEMPTS = 3


def gripper_ensure_ready():
    """Set gripper speed + torque and read back to confirm (flag set only on success)."""
    global _gripper_ready
    if _gripper_ready:
        return
    mc = get_robot()

    for _ in range(8):
        if _read_gripper_angle(mc, retries=1) is not None:
            break
        time.sleep(0.3)

    for i in range(1, 4):
        try:
            mc.set_pro_gripper_speed(GRIPPER_SPEED, GRIPPER_ID)
        except Exception:
            pass
        try:
            mc.set_pro_gripper_torque(GRIPPER_TORQUE, GRIPPER_ID)
        except Exception:
            pass
        time.sleep(0.2)
        try:
            tq = mc.get_pro_gripper_torque(GRIPPER_ID)
        except Exception:
            tq = None
        if isinstance(tq, (int, float)) and tq != 0:
            _gripper_ready = True
            return
        if tq is None:
            _gripper_ready = True
            return
        print(f"  [WARN] gripper torque readback={tq} (target {GRIPPER_TORQUE}) — setting {i}/3 dropped")
    _gripper_ready = False


def _read_gripper_angle(mc, retries=3):
    """Read the gripper angle; return None on failure."""
    for _ in range(retries):
        try:
            a = mc.get_pro_gripper_angle(GRIPPER_ID)
            if isinstance(a, (int, float)) and a >= 0:
                return float(a)
        except Exception:
            pass
        time.sleep(0.2)
    return None


def _wait_gripper_settle(mc, before, timeout=4.5, poll=0.4,
                         settle_delta=1.0, settle_samples=2,
                         drop_after=1.6):
    """Wait until the gripper has moved + settled."""
    if before is None:
        return False, None, 0
    t0 = time.time()
    deadline = t0 + timeout
    prev = before
    cur = before
    moved = False
    stable = 0
    valid = 0
    while time.time() < deadline:
        time.sleep(poll)
        a = _read_gripper_angle(mc, retries=1)
        if a is None:
            continue          # Skip when unreadable; do not overwrite the last valid reading with None
        valid += 1
        cur = a
        if abs(cur - before) >= GRIPPER_MOVE_EPS:
            moved = True
        if abs(cur - prev) <= settle_delta:
            stable += 1
            if moved and stable >= settle_samples:
                return True, cur, valid
        else:
            stable = 0
        prev = cur
        # Fast drop detection: if several readbacks still show no change, the command was dropped
        if not moved and valid >= 2 and time.time() - t0 >= drop_after:
            return False, cur, valid
    return moved, cur, valid


def _gripper_act(label, apply_fn, nominal, attempts=GRIPPER_MAX_ATTEMPTS):
    """Execute the gripper action and verify it really moved and settled; resend if it did not move, raise after 3 failures."""
    mc = get_robot()
    gripper_ensure_ready()
    before = _read_gripper_angle(mc)
    if before is None:
        before = _read_gripper_angle(mc, retries=8)

    if before is not None and nominal is not None and abs(before - nominal) <= GRIPPER_AT_TARGET_TOL:
        print(f"  [F100] {label}: already at {before:.0f}° (target {nominal}°), skipped")
        return

    print(f"  [F100] {label} (current {before if before is not None else 'read failed'})")

    for i in range(1, attempts + 1):
        apply_fn()
        moved, cur, valid = _wait_gripper_settle(mc, before)
        if moved:
            shown = f"{cur:.0f}°" if cur is not None else "angle read failed"
            if cur is not None and nominal == GRIPPER_HOLD_ANGLE and abs(cur - nominal) <= 2.0:
                shown += "  <- closed fully, most likely grabbed nothing"
            if i > 1:
                print(f"  [RETRY OK] {label}: took effect only on attempt {i}/{attempts} (->{shown})")
            else:
                print(f"  [F100] {label}: done (->{shown})")
            return
        if before is None:
            time.sleep(1.0)
            print(f"  [WARN] {label}: gripper angle unreadable, cannot verify — attempt {i}/{attempts} re-sent")
            continue
        if valid == 0:
            time.sleep(WAIT_AFTER_GRIPPER)
            print(f"  [WARN] {label}: not a single angle read during the verification window, cannot confirm movement "
                  f"(waited {WAIT_AFTER_GRIPPER}s, not resending)")
            return
        print(f"  [WARN] {label}: gripper did not move ({valid} readbacks, stuck at {cur:.0f}°) "
              f"— attempt {i}/{attempts} dropped by firmware")
        time.sleep(0.4)          # Let the TCP buffer drain

    # Retry once after re-setting torque
    global _gripper_ready
    _gripper_ready = False
    print(f"  [RETRY] {label}: resend gripper speed+torque, then retry")
    gripper_ensure_ready()
    apply_fn()
    moved, cur, valid = _wait_gripper_settle(mc, before)
    if moved:
        shown = f"{cur:.0f}°" if cur is not None else "angle read failed"
        if cur is not None and nominal == GRIPPER_HOLD_ANGLE and abs(cur - nominal) <= 2.0:
            shown += "  <- closed fully, most likely grabbed nothing"
        print(f"  [RETRY OK] {label}: took effect only after re-setting torque (->{shown})")
        return
    if valid == 0:
        time.sleep(WAIT_AFTER_GRIPPER)
        print(f"  [WARN] {label}: not a single angle read during the verification window, cannot confirm movement "
              f"(waited {WAIT_AFTER_GRIPPER}s, not resending)")
        return

    slow = _read_gripper_angle(mc, retries=6)
    if slow is not None and (
        (nominal is not None and abs(slow - nominal) <= GRIPPER_AT_TARGET_TOL)
        or (before is not None and abs(slow - before) >= GRIPPER_MOVE_EPS)
    ):
        print(f"  [RETRY OK] {label}: slow read confirms it moved (->{slow:.0f}°)")
        return

    got = f"{slow:.0f}°" if slow is not None else "read failed"
    raise RuntimeError(
        f"gripper[{label}]: no movement after {attempts} sends + torque reset (confirmed angle {got})."
        f"Check gripper power/CAN connection and torque setting (torque may reset to zero after Power ON)"
    )


def gripper_open(nominal=None):
    """Fully open."""
    _gripper_act(
        "Abrir",
        lambda: get_robot().set_pro_gripper_open(GRIPPER_ID),
        GRIPPER_OPEN_ANGLE if nominal is None else nominal,
    )


def gripper_close():
    """Grip to the HOLD angle (used when grabbing)."""
    _gripper_act(
        f"Hold {GRIPPER_HOLD_ANGLE}°",
        lambda: get_robot().set_pro_gripper_angle(GRIPPER_HOLD_ANGLE, GRIPPER_ID),
        GRIPPER_HOLD_ANGLE,
    )


def gripper_release():
    """Release to the RELEASE angle (used when placing)."""
    _gripper_act(
        f"Soltar {GRIPPER_RELEASE_ANGLE}°",
        lambda: get_robot().set_pro_gripper_angle(GRIPPER_RELEASE_ANGLE, GRIPPER_ID),
        GRIPPER_RELEASE_ANGLE,
    )


def gripper_set(angle):
    """Generic: set angle directly (0=fully closed, 100=fully open)."""
    _gripper_act(
        f"angle={angle}",
        lambda: get_robot().set_pro_gripper_angle(angle, GRIPPER_ID),
        angle,
    )


def gripper_read():
    """Read back angle/torque/status and return a dict."""
    mc = get_robot()
    out = {}
    for name, fn in (
        ("angle", mc.get_pro_gripper_angle),
        ("torque", mc.get_pro_gripper_torque),
        ("status", mc.get_pro_gripper_status),
    ):
        try:
            out[name] = fn(GRIPPER_ID)
        except Exception as e:
            out[name] = f"err: {e}"
    return out


# Joint motion

def safe_get_angles(mc=None, retries=8):
    """Retry get_angles — the firmware occasionally returns -1."""
    if mc is None:
        mc = get_robot()
    for _ in range(retries):
        try:
            a = mc.get_angles()
            if a and isinstance(a, list) and len(a) == 6:
                return a
        except Exception:
            pass
        time.sleep(0.25)
    return None


def require_angles(label="step", retries=8):
    """Read angles before a motion; on failure rebuild TCP and read again."""
    mc = get_robot()
    a = safe_get_angles(mc, retries=retries)
    if a is not None:
        return a
    print(f"[myCobot] {label}: get_angles failed {retries} times — socket state probably desynced, rebuilding connection and retrying")
    mc = reconnect_robot(f"{label} initial angle read failed")
    a = safe_get_angles(mc, retries=retries)
    if a is not None:
        print(f"[myCobot] {label}: angle read OK after reconnect = {[round(x,1) for x in a]}")
        return a
    raise RuntimeError(
        f"{label}: get_angles() failed {retries*2} times in a row (including one TCP reconnect) — "
        f"Pro 450 really is not responding: check WiFi/network cable, robot power and IP {ROBOT_IP}"
    )


ANGLE_TOL = 3.0     # Joint in-position tolerance (degrees)
MOVE_TIMEOUT_PAD = 15.0


def _angles_reached(current, target, tol=ANGLE_TOL):
    if not current or len(current) < 6:
        return False
    for c, t in zip(current[:6], target[:6]):
        if abs(c - t) > tol:
            return False
    return True


def _poll_until_reached(mc, target, timeout, tol=ANGLE_TOL, poll=0.25,
                        start=None, drop_after=2.0):
    """Poll until all joints are within tolerance."""
    t0 = time.time()
    deadline = t0 + timeout
    while time.time() < deadline:
        time.sleep(poll)
        cur = safe_get_angles(mc, retries=2)
        if _angles_reached(cur, target, tol):
            return True
        if start is not None and cur is not None and time.time() - t0 >= drop_after:
            if not any(abs(c - s) > 1.5 for c, s in zip(cur[:6], start[:6])):
                return False      # No movement at all -> treat as dropped
            start = None          # Motion has started, keep waiting for in-position normally
    return False


MAX_MOVE_ATTEMPTS = 3


def move_to(angles, speed=MOVE_SPEED, wait=WAIT_AFTER_MOVE, label="", tolerance=ANGLE_TOL):
    """send_angles and block until really in position (not a blind sleep of wait seconds)."""
    mc = get_robot()
    tag = f"[{label}] " if label else ""
    target = list(angles)
    cur = None
    for attempt in range(1, MAX_MOVE_ATTEMPTS + 1):
        suffix = "" if attempt == 1 else f"  (resend {attempt}/{MAX_MOVE_ATTEMPTS})"
        print(f"  {tag}send_angles([{', '.join(f'{a:.1f}' for a in target)}], "
              f"speed={speed}){suffix}")
        mc.send_angles(target, speed)
        time.sleep(min(wait, 0.5))
        start = safe_get_angles(mc)
        if _poll_until_reached(mc, target, timeout=wait + MOVE_TIMEOUT_PAD, tol=tolerance,
                               start=start):
            if attempt > 1:
                print(f"  [RETRY OK] {tag}only send {attempt} took effect")
            return
        cur = safe_get_angles(mc)
        print(f"  [WARN] {tag}not in position: current={[round(a, 1) for a in cur] if cur else None}"
              f" — attempt {attempt}/{MAX_MOVE_ATTEMPTS} dropped by firmware")
    raise RuntimeError(
        f"move_to[{label}]: target not reached ({MAX_MOVE_ATTEMPTS} resends all failed), "
        f"current={cur}, target={[round(a, 1) for a in target]}"
    )


def move_joint(joint_id, angle, speed=MOVE_SPEED, wait=WAIT_AFTER_TURN, label=""):
    """send_angle a un solo eje. joint_id is 1-indexado (J1=1, J6=6)."""
    mc = get_robot()
    tag = f"[{label}] " if label else ""
    print(f"  {tag}send_angle(joint={joint_id}, angle={angle}, speed={speed})")
    mc.send_angle(joint_id, angle, speed)
    time.sleep(wait)


def move_home():
    """Return to HOME_POSE (taught pose from the config file)."""
    move_to(HOME_POSE, speed=MOVE_SPEED, wait=3.5, label="HOME_POSE")


# Teachable 

def teach_mode():
    mc = get_robot()
    print("\n" + "=" * 60)
    print("  MODO CALIBRACION — lee angulos cada 2s")
    print("=" * 60)
    print("  Drag Teach manualmente el robot a cada pose.")
    print("  Copia la linea de angles y pega en mycobot_config.py.\n")
    try:
        while True:
            angles = mc.get_angles()
            if angles and len(angles) == 6:
                a = [round(x, 1) for x in angles]
                print(f"  angles = [{a[0]}, {a[1]}, {a[2]}, {a[3]}, {a[4]}, {a[5]}]")
            else:
                print(f"  (sin datos) angles = {angles}")
            time.sleep(2)
    except KeyboardInterrupt:
        print("\n  Salida.")
    finally:
        close_robot()


# Test rapido 

def quick_test():
    mc = get_robot()
    print("\n" + "=" * 60)
    print("  TEST RAPIDO")
    print("=" * 60)
    
    angles = mc.get_angles()
    print(f"  Angulos: {angles}")
    
    # F100 info (read firmware version + angle first)
    try:
        print(f"  F100 firmware: {mc.get_pro_gripper_firmware_version(GRIPPER_ID)}")
        print(f"  F100 angle:    {mc.get_pro_gripper_angle(GRIPPER_ID)}")
        print(f"  F100 speed:    {mc.get_pro_gripper_speed(GRIPPER_ID)}")
        print(f"  F100 status:   {mc.get_pro_gripper_status(GRIPPER_ID)}")
    except Exception as e:
        print(f"  F100 info no disponible: {e}")
        print("  Verifica F100 conectado por CAN al Tool port.")
    
    print("\n  [Test] Abriendo F100...")
    gripper_open()
    print("  [Test] Cerrando F100...")
    gripper_close()
    print("\n  Test OK.")


# Entry 

if __name__ == "__main__":
    if "--teach" in sys.argv:
        teach_mode()
    elif "--test" in sys.argv:
        quick_test()
        close_robot()
    elif "--home" in sys.argv:
        move_home()
        close_robot()
    else:
        print("Uso:")
        print("  python3 mycobot_helper.py --teach   # Modo calibracion")
        print("  python3 mycobot_helper.py --test    # Test conexion + F100")
        print("  python3 mycobot_helper.py --home    # Ir a HOME")
