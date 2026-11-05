#!/usr/bin/env python3
"""Web server: scan a 2x2 cube and serve an MJPEG video stream on port 8000."""

import http.server
import socketserver
import json
import sys
import time
import threading
import io
import os
import tempfile
import multiprocessing as mp
from pathlib import Path

# Windows requires spawn (fork is not supported on Windows)
try:
    mp.set_start_method("spawn", force=True)
except RuntimeError:
    pass

# Project root directory
workspace_root = Path(__file__).resolve().parent.parent
if str(workspace_root) not in sys.path:
    sys.path.insert(0, str(workspace_root))

import subprocess

#  D435 configuration (matches camera_test.py) 
D435_SERIAL    = "244222070576"
VIDEO_WIDTH    = 640
VIDEO_HEIGHT   = 480
VIDEO_FPS      = 30
FALLBACK_CAMERA_INDEX = 0   # Camera index to fall back to when RealSense is unavailable (0=system default)

#  Import the robot module 
try:
    from robot.solver import COLOR_IDX, bfs_solve, print_cube
    from robot.generate_taskfile import (
        generate_manipulation_problem, run_fast_downward
    )
    from robot import orchestrator
    SOLVER_AVAILABLE = True
except ImportError as e:
    SOLVER_AVAILABLE = False
    print(f"Warning: robot modules not available. Error: {e}")

PORT = 8000
FACE_ORDER = ["U", "F", "R", "B", "L", "D"]
SOLVER_TIMEOUT_SECONDS = 12


# Video stream management: prefer D435, fall back to system camera when unavailable (global singleton, thread-safe)
class D435Stream:
    """Background thread grabs frames (D435 or system camera) and caches the latest frame for HTTP handlers."""
    
    def __init__(self):
        self._pipeline = None
        self._config = None
        self._running = False
        self._thread = None
        self._lock = threading.Lock()
        self._latest_frame_jpeg = None      # bytes (JPEG)
        self._latest_frame_bgr = None       # numpy array (OpenCV)
        self._frame_count = 0
        self._error = None
        self._subscribers = []              # List of MJPEG subscriber queues
        self._cap = None                    # System camera (OpenCV VideoCapture)
        self._backend = None                # "realsense" or "uvc"
        
    def _start_realsense(self):
        """Try to start RealSense; returns True on success."""
        if self._running:
            return True
        
        try:
            import pyrealsense2 as rs
        except ImportError:
            self._error = "pyrealsense2 no esta instalado"
            print(f"[D435] ERROR: {self._error}")
            return False
        
        self._config = rs.config()
        try:
            self._config.enable_device(D435_SERIAL)
        except Exception as e:
            # Incorrect serial number or D435 not plugged in → try the default device
            print(f"[D435] Serial {D435_SERIAL} no encontrado, intentando dispositivo por defecto...")
            self._config = rs.config()
        
        self._config.enable_stream(
            rs.stream.color, VIDEO_WIDTH, VIDEO_HEIGHT, rs.format.bgr8, VIDEO_FPS
        )
        
        try:
            self._pipeline = rs.pipeline()
            self._pipeline.start(self._config)
            # Warm up 100 frames (≈3s) — RealSense AE/AWB needs time to stabilize
            print("[D435] Pre-calentamiento (100 frames, ~3s)...")
            for _ in range(100):
                self._pipeline.wait_for_frames()
            time.sleep(0.5)  # Extra buffer to ensure AE/AWB converge
        except Exception as e:
            self._error = str(e)
            print(f"[D435] ERROR al iniciar pipeline: {e}")
            self._pipeline = None
            return False
        
        return True
    
    def _start_uvc(self):
        """Open the system camera when RealSense is unavailable; returns True on success."""
        import cv2
        candidates = []
        for idx in [FALLBACK_CAMERA_INDEX, 0, 1, 2, 3]:
            if idx not in candidates:
                candidates.append(idx)
        for idx in candidates:
            for backend_name, api in (("DSHOW", getattr(cv2, "CAP_DSHOW", 0)), ("ANY", 0)):
                cap = None
                try:
                    cap = cv2.VideoCapture(idx, api)
                    if not cap.isOpened():
                        cap.release()
                        continue
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, VIDEO_WIDTH)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, VIDEO_HEIGHT)
                    cap.set(cv2.CAP_PROP_FPS, VIDEO_FPS)
                    ok = False
                    for _ in range(20):
                        ret, frame = cap.read()
                        if ret and frame is not None:
                            ok = True
                    if not ok:
                        cap.release()
                        continue
                    self._cap = cap
                    print(f"[Cam] Using system camera index={idx} ({backend_name}, {VIDEO_WIDTH}x{VIDEO_HEIGHT})")
                    return True
                except Exception as e:
                    print(f"[Cam] index={idx} {backend_name} failed to open: {e}")
                    if cap is not None:
                        try:
                            cap.release()
                        except Exception:
                            pass
        return False

    def start(self):
        """Start RealSense first, falling back to the system camera when unavailable."""
        if self._running:
            return True

        realsense_error = None
        if self._start_realsense():
            self._backend = "realsense"
        else:
            realsense_error = self._error
            print(f"[Cam] RealSense unavailable ({realsense_error}), trying to open system camera...")
            if not self._start_uvc():
                self._error = f"RealSense: {realsense_error}; system camera: no device available"
                print(f"[Cam] ERROR: {self._error}")
                return False
            self._backend = "uvc"

        self._error = None
        self._running = True
        target = self._grab_loop if self._backend == "realsense" else self._grab_loop_uvc
        self._thread = threading.Thread(target=target, daemon=True)
        self._thread.start()
        print(f"[Cam] Iniciado OK (backend={self._backend})")
        return True

    def _grab_loop_uvc(self):
        """Frame grab loop for the system camera; interface matches the RealSense path."""
        import cv2
        consecutive_errors = 0
        MAX_CONSECUTIVE_ERRORS = 5

        while self._running:
            try:
                if self._cap is None:
                    time.sleep(0.2)
                    continue

                ret, bgr = self._cap.read()
                if not ret or bgr is None:
                    raise RuntimeError("cap.read() failed")

                with self._lock:
                    self._latest_frame_bgr = bgr
                    ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        self._latest_frame_jpeg = jpeg.tobytes()
                        self._frame_count += 1

                consecutive_errors = 0

                for q in list(self._subscribers):
                    try:
                        q.put_nowait(self._latest_frame_jpeg)
                    except Exception:
                        pass

            except Exception as e:
                self._error = str(e)
                consecutive_errors += 1
                time.sleep(0.1)

                if consecutive_errors >= MAX_CONSECUTIVE_ERRORS:
                    print(f"[Cam] Camera failed to read frames {consecutive_errors} times in a row, reconnecting...")
                    try:
                        self._cap.release()
                    except Exception:
                        pass
                    self._cap = None
                    time.sleep(1.0)
                    if self._start_uvc():
                        consecutive_errors = 0
                        print("[Cam] Camera reconnected OK.")
                    else:
                        consecutive_errors = MAX_CONSECUTIVE_ERRORS - 2
                        time.sleep(3.0)

    def _grab_loop(self):
        """Background grab loop that encodes JPEG and pushes it to subscribers, auto-restarting the pipeline on repeated errors."""
        import cv2
        import numpy as np
        
        consecutive_errors = 0
        MAX_CONSECUTIVE_ERRORS = 5
        
        while self._running:
            try:
                if self._pipeline is None:
                    # Pipeline set to None on rebuild → wait for start() to call again
                    time.sleep(0.2)
                    continue
                
                frames = self._pipeline.wait_for_frames(timeout_ms=1000)
                color_frame = frames.get_color_frame()
                if not color_frame:
                    continue
                
                bgr = np.asanyarray(color_frame.get_data())
                
                with self._lock:
                    self._latest_frame_bgr = bgr
                    ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if ok:
                        self._latest_frame_jpeg = jpeg.tobytes()
                        self._frame_count += 1
                
                # Success: reset the error counter
                consecutive_errors = 0
                
                # Notify MJPEG subscribers (non-blocking put)
                for q in list(self._subscribers):
                    try:
                        q.put_nowait(self._latest_frame_jpeg)
                    except Exception:
                        pass
                        
            except Exception as e:
                self._error = str(e)
                consecutive_errors += 1
                time.sleep(0.1)
                
                # Too many consecutive errors → pipeline is definitely dead, auto-restart
                if consecutive_errors >= MAX_CONSECUTIVE_ERRORS:
                    print(f"[D435] Pipeline roto ({consecutive_errors} errores seguidos). Reiniciando...")
                    try:
                        self._pipeline.stop()
                    except Exception:
                        pass
                    self._pipeline = None
                    
                    # Wait for USB re-enumeration
                    time.sleep(1.0)
                    
                    try:
                        import pyrealsense2 as rs
                        self._pipeline = rs.pipeline()
                        self._pipeline.start(self._config)
                        # Warm up
                        for _ in range(10):
                            self._pipeline.wait_for_frames(timeout_ms=2000)
                        consecutive_errors = 0
                        print("[D435] Pipeline reiniciado OK.")
                    except Exception as re:
                        print(f"[D435] Reinicio fallo: {re}. Reintentando en 3s...")
                        self._pipeline = None
                        consecutive_errors = MAX_CONSECUTIVE_ERRORS - 2   # Let the loop retry
                        time.sleep(3.0)
    
    def stop(self):
        self._running = False
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except Exception:
                pass
            try:
                self._pipeline.close()
            except Exception:
                pass
            self._pipeline = None
        print("[D435] Detenido.")
    
    def get_latest_jpeg(self):
        with self._lock:
            return self._latest_frame_jpeg
    
    def get_status(self):
        return {
            "running": self._running,
            "frame_count": self._frame_count,
            "error": self._error,
            "backend": self._backend,
            "serial": D435_SERIAL,
            "resolution": f"{VIDEO_WIDTH}x{VIDEO_HEIGHT}",
            "fps": VIDEO_FPS,
        }


# Global singleton
d435 = D435Stream()


# MJPEG video stream generator
def generate_mjpeg():
    """Generate an MJPEG multipart/x-mixed-replace stream for the browser."""
    boundary = b"--frameboundary"
    
    # Create a dedicated queue for this connection, fed by D435Stream
    import queue
    my_queue = queue.Queue(maxsize=2)  # Buffer at most 2 frames to avoid slow clients
    d435._subscribers.append(my_queue)
    
    try:
        while True:
            try:
                # Wait up to 2 seconds; if D435 is not running, use a placeholder image
                jpeg_data = my_queue.get(timeout=2.0)
            except queue.Empty:
                jpeg_data = d435.get_latest_jpeg()
            
            if jpeg_data is None:
                # Placeholder: a gray JPEG (lets the frontend know the camera is not ready)
                import cv2, numpy as np
                placeholder = np.zeros((VIDEO_HEIGHT, VIDEO_WIDTH, 3), dtype=np.uint8)
                placeholder[:] = (40, 40, 40)
                cv2.putText(placeholder, "Camera loading...",
                            (VIDEO_WIDTH//2-120, VIDEO_HEIGHT//2),
                            cv2.FONT_HERSHEY_SIMPLEX, 1, (200, 200, 200), 2)
                _, jpeg = cv2.imencode(".jpg", placeholder)
                jpeg_data = jpeg.tobytes()
            
            # MJPEG multipart
            yield boundary + b"\r\n"
            yield b"Content-Type: image/jpeg\r\n"
            yield b"Content-Length: " + str(len(jpeg_data)).encode() + b"\r\n\r\n"
            yield jpeg_data + b"\r\n"
            
    finally:
        # Remove the queue on disconnect
        if my_queue in d435._subscribers:
            d435._subscribers.remove(my_queue)


# State builder
def build_solver_state(face_data):
    if not SOLVER_AVAILABLE:
        return None

    color_to_idx = {
        "W": COLOR_IDX["white"],
        "Y": COLOR_IDX["yellow"],
        "R": COLOR_IDX["red"],
        "O": COLOR_IDX["orange"],
        "B": COLOR_IDX["blue"],
        "G": COLOR_IDX["green"],
    }

    state = [0] * 24
    state[0] = color_to_idx[face_data["U"][3]]
    state[1] = color_to_idx[face_data["U"][2]]
    state[2] = color_to_idx[face_data["U"][1]]
    state[3] = color_to_idx[face_data["U"][0]]
    state[4] = color_to_idx[face_data["D"][1]]
    state[5] = color_to_idx[face_data["D"][0]]
    state[6] = color_to_idx[face_data["D"][3]]
    state[7] = color_to_idx[face_data["D"][2]]
    state[8] = color_to_idx[face_data["F"][1]]
    state[9] = color_to_idx[face_data["F"][0]]
    state[10] = color_to_idx[face_data["F"][3]]
    state[11] = color_to_idx[face_data["F"][2]]
    state[12] = color_to_idx[face_data["B"][0]]
    state[13] = color_to_idx[face_data["B"][1]]
    state[14] = color_to_idx[face_data["B"][2]]
    state[15] = color_to_idx[face_data["B"][3]]
    state[16] = color_to_idx[face_data["L"][1]]
    state[17] = color_to_idx[face_data["L"][0]]
    state[18] = color_to_idx[face_data["L"][3]]
    state[19] = color_to_idx[face_data["L"][2]]
    state[20] = color_to_idx[face_data["R"][0]]
    state[21] = color_to_idx[face_data["R"][1]]
    state[22] = color_to_idx[face_data["R"][2]]
    state[23] = color_to_idx[face_data["R"][3]]

    return tuple(state)


def _bfs_worker(state, queue):
    try:
        queue.put({"solution": bfs_solve(state), "error": None})
    except Exception as e:
        queue.put({"solution": None, "error": str(e)})


def solve_with_timeout(state, timeout_seconds=SOLVER_TIMEOUT_SECONDS):
    """Run BFS in-process with a threading watchdog for timeout control (avoids the overhead and hangs of Windows multiprocessing spawn)."""
    import threading
    result_holder = {}

    def _worker():
        try:
            result_holder["solution"] = bfs_solve(state)
            result_holder["error"] = None
        except Exception as e:
            result_holder["solution"] = None
            result_holder["error"] = str(e)

    t = threading.Thread(target=_worker, daemon=True)
    t.start()
    t.join(timeout_seconds)

    if t.is_alive():
        return None, "timeout"
    if "solution" not in result_holder:
        return None, "empty"
    return result_holder["solution"], result_holder["error"]


# HTTP Handler
class ScannerHTTPHandler(http.server.BaseHTTPRequestHandler):
    
    def do_GET(self):
        path = self.path.split("?", 1)[0]
        
        #  MJPEG video stream (D435) 
        if path == "/video":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frameboundary")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            
            try:
                for chunk in generate_mjpeg():
                    self.wfile.write(chunk)
            except (BrokenPipeError, ConnectionResetError):
                pass
            return
        
        #  Single-frame JPEG snapshot 
        if path == "/snapshot":
            jpeg = d435.get_latest_jpeg()
            if jpeg is None:
                self.send_error(404, "No frame available yet")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpeg)))
            self.end_headers()
            self.wfile.write(jpeg)
            return
        
        #  Camera status info 
        if path == "/camera-info":
            self.send_json_response(d435.get_status())
            return
        
        #  HTML/JS/CSS static assets 
        static_map = {
            "/":                  ("index.html", "text/html; charset=utf-8"),
            "/index.html":        ("index.html", "text/html; charset=utf-8"),
            "/calibrate.html":    ("calibrate.html", "text/html; charset=utf-8"),
            "/cube-interp.js":    ("cube-interp.js", "application/javascript; charset=utf-8"),
        }
        
        if path in static_map:
            fname, ctype = static_map[path]
            file_path = Path(__file__).resolve().parent / fname
            self._serve_file(file_path, ctype)
            return
        
        if path.startswith("/icons/"):
            from urllib.parse import unquote
            req_path = unquote(path.split("?", 1)[0])
            icon_path = Path(__file__).resolve().parent / req_path.lstrip("/")
            icons_dir = Path(__file__).resolve().parent / "icons"
            try:
                icon_path = icon_path.resolve()
                if not str(icon_path).startswith(str(icons_dir.resolve())):
                    self.send_error(403, "Forbidden")
                    return
                if not icon_path.is_file():
                    self.send_error(404, "Not Found")
                    return
                ext = icon_path.suffix.lower()
                ctype = {".jpg": "image/jpeg", ".jpeg": "image/jpeg",
                         ".svg": "image/svg+xml", ".png": "image/png"
                         }.get(ext, "application/octet-stream")
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.end_headers()
                self.wfile.write(icon_path.read_bytes())
            except OSError:
                self.send_error(404, "Not Found")
            return
        
        self.send_error(404, "Not Found")
    
    def _serve_file(self, file_path, content_type):
        try:
            with open(file_path, "r", encoding="utf-8") as f:
                content = f.read()
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.end_headers()
            self.wfile.write(content.encode("utf-8"))
        except FileNotFoundError:
            self.send_error(404, f"{file_path.name} not found")
    
    def do_POST(self):
        content_length = int(self.headers["Content-Length"])
        post_data = self.rfile.read(content_length)
        
        try:
            if self.path == "/solve":
                self._handle_solve(post_data)
            elif self.path == "/execute":
                self._handle_execute()
            elif self.path == "/calibrate-log":
                self._handle_calibrate_log(post_data)
            elif self.path == "/camera-restart":
                self._handle_camera_restart()
            else:
                self.send_error(404, "Not Found")
        except Exception as e:
            self.send_json_response({"status": "error", "message": f"Server error: {str(e)}"})
    
    def _handle_solve(self, post_data):
        try:
            face_data = json.loads(post_data.decode("utf-8"))
        except Exception:
            self.send_json_response({"status": "error", "message": "JSON invalido"})
            return

        stale_script = workspace_root / "robot" / "execute_plan.py"
        try:
            if stale_script.exists():
                stale_script.unlink()
                print(f"[solve] Borrado plan anterior: {stale_script}")
        except Exception as e:
            print(f"[solve] No se pudo borrar plan anterior: {e}")

        if not all(f in face_data for f in FACE_ORDER):
            self.send_json_response({"status": "error", "message": "Faltan caras"})
            return
        
        state_tuple = build_solver_state(face_data)
        if not SOLVER_AVAILABLE or not state_tuple:
            self.send_json_response({"status": "error", "message": "Solver no disponible"})
            return
        
        print("\n" + "-" * 50)
        print("  Cubo recibido")
        print("-" * 50)
        print_cube(state_tuple)
        
        # Nivel 1: BFS
        print("Resolviendo BFS...")
        t0 = time.perf_counter()
        solution, solver_error = solve_with_timeout(state_tuple)
        solve_seconds = time.perf_counter() - t0
        
        if solution is None:
            msg = {
                "timeout": f"Solver timeout ({SOLVER_TIMEOUT_SECONDS}s)",
                "empty":   "Sin solucion generada",
            }.get(solver_error, solver_error or "Cubo invalido")
            self.send_json_response({"status": "error", "message": msg})
            return
        
        # Cubo ya resuelto: saltar PDDL, no hay nada que el robot tenga que hacer
        if len(solution) == 0:
            print("Cubo ya resuelto (0 movimientos abstractos). Sin plan fisico.")
            self.send_json_response({
                "status": "solved",
                "solution": [],
                "cube_solution": [],
                "solver": "robot.solver.bfs_solve",
                "solve_seconds": round(solve_seconds, 3),
                "message": "El cubo ya esta resuelto. No necesita acciones mecanicas.",
            })
            return
        
        # Nivel 2: Fast Downward (con fallback Python)
        print(f"BFS OK ({len(solution)} movs). Planificando manipulacion...")
        prob_file = workspace_root / "robot" / "manipulation_problem.pddl"
        dom_file  = workspace_root / "robot" / "manipulation_domain.pddl"
        
        t0_fd = time.perf_counter()
        generate_manipulation_problem(solution, filename=str(prob_file))
        manipulation_plan = run_fast_downward(
            domain_path=str(dom_file),
            problem_path=str(prob_file),
            solution=solution,
        )
        solve_seconds += (time.perf_counter() - t0_fd)
        
        if manipulation_plan is None:
            self.send_json_response({
                "status": "error",
                "message": "Planificacion fisica fallo (Fast Downward + Python fallback ambos)",
                "solve_seconds": round(solve_seconds, 3),
            })
            return
        
        print(f"Plan OK: {len(manipulation_plan)} acciones en {solve_seconds:.3f}s")

        # Generar execute_plan.py — failures must be blocked, stale files must not be reused
        try:
            orchestrator.generate_execution_script(manipulation_plan)
            if not stale_script.exists():
                raise RuntimeError("orchestrator no escribio execute_plan.py")
        except Exception as ex:
            print(f"[ERROR] orchestrator fallo: {ex}")
            # Delete once more as a fallback, ensuring the stale file is gone
            try:
                if stale_script.exists():
                    stale_script.unlink()
            except Exception:
                pass
            self.send_json_response({
                "status": "error",
                "message": f"Generacion de plan de ejecucion fallo: {ex}",
                "solve_seconds": round(solve_seconds, 3),
            })
            return
        
        self.send_json_response({
            "status": "success",
            "solution": manipulation_plan,
            "cube_solution": solution,
            "solver": "robot.solver.bfs_solve + PDDL (Python fallback)",
            "solve_seconds": round(solve_seconds, 3),
        })
    
    def _handle_execute(self):
        script_path = workspace_root / "robot" / "execute_plan.py"
        if not script_path.exists():
            self.send_json_response({"status": "error", "message": "No hay plan guardado. Resuelve primero."})
            return
        
        print(f"\n[Web] Ejecutando: {script_path}")
        t0 = time.perf_counter()
        
        try:
            result = subprocess.run(
                [sys.executable, str(script_path)],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
            duration = time.perf_counter() - t0
            
            if result.returncode == 0:
                self.send_json_response({
                    "status": "success",
                    "log": result.stdout,
                    "duration": round(duration, 2),
                })
            else:
                self.send_json_response({
                    "status": "error",
                    "message": f"Execute fallo (exit {result.returncode})",
                    "log": result.stdout,
                })
        except subprocess.TimeoutExpired as te:
            out = te.stdout or ""
            if isinstance(out, bytes):
                out = out.decode("utf-8", errors="ignore")
            self.send_json_response({"status": "error", "message": "Timeout (5min)", "log": out})
    
    def _handle_calibrate_log(self, post_data):
        try:
            payload = json.loads(post_data.decode("utf-8"))
            log_dir = Path(__file__).resolve().parent / "calibrate_logs"
            log_dir.mkdir(exist_ok=True)
            from datetime import datetime
            fname = f"calibration_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
            log_path = log_dir / fname
            with open(log_path, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=2, ensure_ascii=False)
            self.send_json_response({"status": "success"})
        except Exception as e:
            self.send_json_response({"status": "error", "message": str(e)})
    
    def _handle_camera_restart(self):
        """Restart the D435 pipeline — release USB resources + warm up again for more stable color recognition."""
        print("\n[API] /camera-restart — Deteniendo pipeline D435...")
        d435.stop()
        import time as _time
        _time.sleep(1.0)  # Allow time for USB release
        print("[API] /camera-restart — Reiniciando pipeline D435...")
        ok = d435.start()
        if ok:
            self.send_json_response({"status": "success", "message": f"Camera restarted OK (backend={d435._backend})"})
        else:
            self.send_json_response({"status": "error", "message": f"Camera restart failed: {d435._error}"})
    
    def send_json_response(self, data):
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(json.dumps(data).encode("utf-8"))
    
    def log_message(self, format, *args):
        pass  # quiet


# Main
def main():
    print("\n" + "=" * 60)
    print("  myCobot Pro 450 — 2x2 Cube Solver Web Server")
    print("  Camara: Intel RealSense D435, falls back to system camera when unavailable (MJPEG /video)")
    print("=" * 60)
    
    # Start the D435 video stream
    d435_ok = d435.start()
    if d435_ok:
        print(f"  Camera: OK ({VIDEO_WIDTH}x{VIDEO_HEIGHT}, backend={d435._backend})")
    else:
        print(f"  Camera: NO DISPONIBLE — {d435._error}")
        print("  El servidor sigue levantando, pero /video dara frame placeholder.")
    
    # HTTP server — ThreadingTCPServer: cada conexion en su propio thread.
    # Crítico: /video MJPEG es persistente y NO puede bloquear /solve ni /execute.
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    httpd = socketserver.ThreadingTCPServer(("", PORT), ScannerHTTPHandler)
    # Daemon threads para que Ctrl+C mate todo incluso si hay MJPEG colgando
    httpd.daemon_threads = True
    
    print(f"\n  Server en http://localhost:{PORT}")
    print(f"  Video MJPEG:  http://localhost:{PORT}/video")
    print(f"  Camera info:  http://localhost:{PORT}/camera-info")
    print("=" * 60 + "\n")
    
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[Ctrl+C] Apagando...")
    finally:
        d435.stop()
        httpd.server_close()
        print("Bye.")


if __name__ == "__main__":
    main()
