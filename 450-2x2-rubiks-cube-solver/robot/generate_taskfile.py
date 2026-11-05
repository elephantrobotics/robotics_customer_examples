#!/usr/bin/env python3
"""PDDL physics planner for myCobot Pro 450 (2x2 cube manipulation)."""

import sys
import os
import subprocess
import shutil

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _SCRIPT_DIR)
from solver import scramble, bfs_solve, ROBOT_MOVES, SOLVED_STATE

_REPO_ROOT = os.path.dirname(_SCRIPT_DIR)


def generate_manipulation_problem(solution, filename=None):
    """Generates a PDDL manipulation problem file for the given solution sequence.

    Args:
        solution: list of BFS moves, e.g. ['B2', 'R_PRIME', 'B']
        filename: output path. None → <repo>/robot/manipulation_problem.pddl
    """
    if filename is None:
        filename = os.path.join(_REPO_ROOT, "robot", "manipulation_problem.pddl")

    steps = [f"step{i+1}" for i in range(len(solution) + 1)]
    lines = []
    lines.append("(define (problem solve-manipulation-sequence)")
    lines.append("  (:domain robot-manipulation)")
    lines.append("  (:objects")
    lines.append("    " + " ".join(steps) + " - step")
    lines.append("  )")
    lines.append("  (:init")
    lines.append("    (cube-on-fixture)")
    lines.append("    (not (robot-holding))")
    lines.append("    (top-face face_u)")
    lines.append("    (bottom-face face_d)")
    lines.append("    (front-face face_f)")
    lines.append("    (back-face face_b)")
    lines.append("    (left-face face_l)")
    lines.append("    (right-face face_r)")
    lines.append("    (current-step step1)")
    lines.append("")
    for i, action in enumerate(solution):
        lines.append(f"    (next-step step{i+1} step{i+2})")
        act_pddl = action.replace("_PRIME", "-prime")
        lines.append(f"    (step-type-{act_pddl} step{i+1})")
    lines.append("  )")
    lines.append("  (:goal (and")
    for i in range(len(solution)):
        lines.append(f"    (step-completed step{i+1})")
    lines.append("  ))")
    lines.append(")")

    with open(filename, 'w', encoding='utf-8') as f:
        f.write("\n".join(lines))
    print(f"[generate_taskfile] PDDL problem written → {filename}")


# Face permutation maps for each tilt (verified on real hardware)
_TILT_X_MAP = {'top': 'back', 'front': 'top', 'bottom': 'front', 'back': 'bottom', 'left': 'left', 'right': 'right'}
_TILT_Y_MAP = {'top': 'left', 'right': 'top', 'bottom': 'right', 'left': 'bottom', 'front': 'front', 'back': 'back'}


def _apply_tilt(orientation, tilt_type):
    """Applies tilt_x or tilt_y to the cube orientation and returns the new one."""
    m = _TILT_X_MAP if tilt_type == 'x' else _TILT_Y_MAP
    new_orient = orientation.copy()
    for direction, face in orientation.items():
        if direction in m:
            new_orient[direction] = orientation[m[direction]]
    return new_orient


def _find_tilt_path(current_orientation, target_face):
    """BFS — shortest tilt sequence that brings target_face to top."""
    from collections import deque

    if current_orientation['top'] == target_face:
        return []

    queue = deque([(current_orientation.copy(), [])])
    visited = set([tuple(sorted(current_orientation.items()))])

    while queue:
        orient, path = queue.popleft()
        for tilt_type in ['x', 'y']:
            new_orient = _apply_tilt(orient, tilt_type)
            new_path = path + [tilt_type]

            if new_orient['top'] == target_face:
                return new_path

            key = tuple(sorted(new_orient.items()))
            if key not in visited:
                visited.add(key)
                queue.append((new_orient, new_path))

    return None


def _parse_bfs_move(move_str):
    """Parses 'R_PRIME'/'B2'/'F' → (face, direction)."""
    s = move_str.upper().strip()
    face = s[0].lower()
    if '2' in s:
        direction = '180'
    elif 'PRIME' in s or '\'' in s or '-' in s:
        direction = 'ccw'
    else:
        direction = 'cw'
    return face, direction


def run_python_planner(solution):
    """Pure-Python PDDL planner (deterministic greedy).

    Args:
        solution: list of BFS moves, e.g. ['B2', 'R_PRIME', 'B']

    Returns:
        list of physical actions, e.g. ['place', 'pick_x', 'tilt_x', ...]
        or None if planning fails.
    """
    print("  [planner] Fallback: planificador Python integrado...")

    orientation = {'top': 'u', 'bottom': 'd', 'front': 'f', 'back': 'b', 'left': 'l', 'right': 'r'}
    holding = None
    cube_on_fixture = True

    plan = []

    def do(action):
        nonlocal holding, cube_on_fixture, orientation
        action_lower = action.lower()
        plan.append(action_lower)

        if action_lower == 'pick_x':
            cube_on_fixture = False
            holding = 'x'
        elif action_lower == 'pick_y':
            cube_on_fixture = False
            holding = 'y'
        elif action_lower == 'place':
            cube_on_fixture = True
            holding = None
        elif action_lower == 'tilt_x':
            orientation = _apply_tilt(orientation, 'x')
            cube_on_fixture = True
            holding = None
        elif action_lower == 'tilt_y':
            orientation = _apply_tilt(orientation, 'y')
            cube_on_fixture = True
            holding = None
        elif action_lower.startswith('execute_'):
            clean = action_lower.replace('execute_', '')
            is_180 = '2' in clean
            if not is_180:
                holding = 'y' if holding == 'x' else 'x'

    for bfs_move in solution:
        face, direction = _parse_bfs_move(bfs_move)
        target_face = face

        # Phase 1: tilts to bring target face to top
        if orientation['top'] != target_face:
            tilt_path = _find_tilt_path(orientation, target_face)
            if tilt_path is None:
                print(f"  ERROR: No se puede llevar '{target_face}' a top.")
                return None

            for tilt_type in tilt_path:
                needed_holding = tilt_type
                if holding is None:
                    do(f'pick_{needed_holding}')
                elif holding != needed_holding:
                    do('place')
                    do(f'pick_{needed_holding}')
                do(f'tilt_{tilt_type}')

        # Phase 2: pick for execution
        do('pick_x')

        # Phase 3: execute_*
        if direction == 'cw':
            exec_action = f'execute_{face}'
        elif direction == 'ccw':
            exec_action = f'execute_{face}_prime'
        else:
            exec_action = f'execute_{face}2'
        do(exec_action)

    # Final place if holding
    if holding is not None and not cube_on_fixture:
        do('place')

    print(f"  [planner] Python plan → {len(plan)} acciones fisicas.")
    return plan


def run_fast_downward(domain_path=None, problem_path=None, solution=None):
    """Runs Fast Downward planner. Falls back to run_python_planner() if unavailable.

    Args:
        domain_path: path to manipulation_domain.pddl. None → <repo>/robot/
        problem_path: path to manipulation_problem.pddl. None → <repo>/robot/
        solution: BFS solution (required for fallback)
    """
    if domain_path is None:
        domain_path = os.path.join(_REPO_ROOT, "robot", "manipulation_domain.pddl")
    if problem_path is None:
        problem_path = os.path.join(_REPO_ROOT, "robot", "manipulation_problem.pddl")

    fd_exec = shutil.which("fast-downward") or shutil.which("fd")
    if fd_exec is None:
        candidatos = [
            "/usr/bin/fast-downward",
            "/usr/local/bin/fast-downward",
            "/opt/fast-downward/fast-downward.py",
            os.path.expanduser("~/.local/bin/fast-downward"),
            r"C:\Program Files\FastDownward\fast-downward.py",
        ]
        for c in candidatos:
            if os.path.exists(c):
                fd_exec = c
                break

    if fd_exec is None:
        if solution is not None:
            return run_python_planner(solution)
        return None

    print(f"  [planner] Fast Downward encontrado: {fd_exec}")
    try:
        cmd = [sys.executable, fd_exec] if fd_exec.endswith(".py") else [fd_exec]
        cmd += [domain_path, problem_path, "--search", "astar(blind())"]
        subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       text=True, timeout=60)
    except (subprocess.TimeoutExpired, FileNotFoundError) as e:
        print(f"  [planner] Fast Downward falló ({e}) → fallback Python")
        if solution is not None:
            return run_python_planner(solution)
        return None

    plan_file = "sas_plan"
    if os.path.exists(plan_file):
        actions = []
        with open(plan_file, "r") as f:
            for line in f:
                line = line.strip()
                if line.startswith(";"):
                    break
                name = line.replace("(", "").replace(")", "").split()[0]
                if name:
                    actions.append(name)
        os.remove(plan_file)
        return actions

    print("  [planner] Fast Downward no generó plan → fallback Python")
    if solution is not None:
        return run_python_planner(solution)
    return None


if __name__ == "__main__":
    print("=" * 60)
    print("  generate_taskfile — PDDL planner self-test")
    print("=" * 60)

    scramble_seq = sys.argv[1:] if len(sys.argv) > 1 \
        else ['tilt_x_pos', 'rotate_top_cw', 'tilt_y_pos', 'rotate_top_ccw']

    for m in scramble_seq:
        if m not in ROBOT_MOVES:
            print(f"ERROR: move '{m}' desconocido. Válidos: {list(ROBOT_MOVES.keys())}")
            sys.exit(1)

    init_state = scramble(scramble_seq)
    if init_state == SOLVED_STATE:
        print("Cubo ya resuelto.")
        sys.exit(0)

    print(f"\nScramble ({len(scramble_seq)} movs): {scramble_seq}")
    solution = bfs_solve(init_state)
    if solution is None:
        print("ERROR: BFS no encontró solución.")
        sys.exit(1)
    print(f"BFS solution ({len(solution)} movs): {solution}")

    generate_manipulation_problem(solution)
    plan = run_fast_downward(solution=solution)
    if plan is None:
        print("ERROR: Planificación física falló.")
        sys.exit(1)

    print(f"\nPlan físico ({len(plan)} acciones):")
    for i, act in enumerate(plan):
        print(f"  {i+1:2d}. {act}")
