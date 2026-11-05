"""turn_j6_util.py — j6 (wrist) rotation utility."""
import time

J6_HARD_MIN = -165.0
J6_HARD_MAX = 165.0
WALL_THRESHOLD = 160.0


def _safe_get_angles(mc, retries=8):
    """Retry get_angles — the firmware occasionally returns -1."""
    for _ in range(retries):
        try:
            a = mc.get_angles()
            if a and isinstance(a, list) and len(a) == 6:
                return a
        except Exception:
            pass
        time.sleep(0.25)
    return None


_WARMED_UP = False


def _ensure_warm_up(mc):
    """Poll get_angles until the firmware returns real values (motors need warm-up after a new TCP connection)."""
    global _WARMED_UP
    if _WARMED_UP:
        return True
    for _ in range(20):
        a = _safe_get_angles(mc, retries=1)
        if a is not None:
            _WARMED_UP = True
            return True
        time.sleep(0.3)
    return False


def reset_warm_up():
    """Call after a TCP reconnect: the new socket needs a fresh warm-up."""
    global _WARMED_UP
    _WARMED_UP = False


def _wait_for_stabilization(delta_degrees):
    """Deprecated: compatibility layer, internally replaced by _poll_j6."""
    abs_delta = abs(delta_degrees)
    wait = abs_delta / 90.0 * 1.5 + 1.5
    time.sleep(max(2.0, wait))


def _poll_j6(mc, target, timeout=12.0, tol=2.0, poll=0.25, start_j6=None, drop_after=2.0):
    """Poll until j6 reaches target; if there is no movement within 2s the command is considered dropped."""
    t0 = time.time()
    deadline = t0 + timeout
    while time.time() < deadline:
        time.sleep(poll)
        a = _safe_get_angles(mc, retries=1)
        if not a:
            continue
        if abs(a[5] - target) <= tol:
            return True
        if start_j6 is not None and time.time() - t0 >= drop_after:
            if abs(a[5] - start_j6) < 1.0:
                return False          # no movement at all → considered dropped
            start_j6 = None           # already started moving
    return False


MAX_SEND_ATTEMPTS = 3


def _send_j6_and_wait(mc, target, speed, label="", attempts=MAX_SEND_ATTEMPTS, start_j6=None):
    """Send send_angle and verify j6 reached the target; resend if it did not."""
    for i in range(1, attempts + 1):
        mc.send_angle(6, target, speed)
        time.sleep(0.4)          # give the firmware time to start
        if _poll_j6(mc, target, start_j6=start_j6):
            if i > 1:
                print(f"  [RETRY OK] {label}: only attempt {i}/{attempts} took effect")
            return True
        a = _safe_get_angles(mc, retries=2)
        got = f"{a[5]:.1f}°" if a else "read failed"
        print(f"  [WARN] {label}: j6 did not reach {target:.1f}° (current {got}) — attempt {i}/{attempts} dropped by firmware")
    return False


def _rotate_j6(delta_degrees, speed):
    """Convert a relative delta → absolute target, then send_angle and verify."""
    from mycobot_helper import get_robot, require_angles
    mc = get_robot()
    
    before = require_angles("turn_j6")
    if not before:
        raise RuntimeError("turn_j6: cannot read current angles, unable to compute target")
    before_j6 = before[5]
    
    target = before_j6 + delta_degrees
    target_clamped = max(J6_HARD_MIN, min(J6_HARD_MAX, target))
    
    print(f"  j6 actual={before_j6:.1f}°, delta={delta_degrees:+.0f}°, target={target_clamped:.1f}°")
    
    if abs(target) > J6_HARD_MAX + 0.5:
        # Wall detour: go to 0° first, then to target
        print(f"  [WALL DETOUR] target {target:.1f}° fuera de ±{J6_HARD_MAX}°")
        print(f"    Paso 1: send_angle(6, 0, {speed})")
        if not _send_j6_and_wait(mc, 0.0, speed, label="wall detour paso 1", start_j6=before_j6):
            raise RuntimeError(f"turn_j6: j6 failed to reach 0° (wall detour step 1)")
        mid = _safe_get_angles(mc)
        mid_j6 = mid[5] if mid else 0.0
        
        print(f"    Paso 2: send_angle(6, {target_clamped:.1f}, {speed})")
        if not _send_j6_and_wait(mc, target_clamped, speed, label="wall detour paso 2", start_j6=mid_j6):
            raise RuntimeError(f"turn_j6: j6 failed to reach {target_clamped:.1f}° (wall detour step 2)")
    else:
        if not _send_j6_and_wait(mc, target_clamped, speed, label="direct", start_j6=before_j6):
            raise RuntimeError(f"turn_j6: j6 failed to reach {target_clamped:.1f}° (all 3 resends were dropped by the firmware)")
    
    after = _safe_get_angles(mc)
    if after and isinstance(after, list) and len(after) == 6:
        after_j6 = after[5]
    else:
        after_j6 = target_clamped
        print(f"  [WARN] No se puedo verificar j6 final, usamos prediccion {after_j6:.1f}")
    
    actual_delta = after_j6 - before_j6
    print(f"  j6 final={after_j6:.1f}°, delta real={actual_delta:+.1f}° (esperado {delta_degrees:+.1f}°)")
    
    return after_j6, actual_delta


def turn_j6(delta_degrees, speed, wait_after=None, label=""):
    """Public API — rotate j6, ensuring the motor is warmed up first."""
    from mycobot_helper import get_robot
    mc = get_robot()
    
    if not _ensure_warm_up(mc):
        raise RuntimeError("turn_j6: motor warm-up failed (angles still unreadable after 20 polls)")
    
    after, actual = _rotate_j6(delta_degrees, speed)
    
    return abs(actual) > 0.5
