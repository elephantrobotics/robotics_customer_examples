"""
一键手眼标定（眼在手上）

硬件：D435 + myCobot Pro 450
标定板：5x7 ChArUco（方格 30mm，标记 22mm，DICT_4X4_50，内角点 4x6=24）
单位：mm、度

用法：python calibrate_handeye.py
运行前：D435 已固定在末端；标定板固定在桌面且整块可见；机械臂通电（脚本自动上电）

采样：脚本不主动移动机械臂。手动摆出不同姿态（绕不同轴倾斜、旋转、改变距离），
每摆好一个按 SPACE 记录一组，按 q 结束，建议 15 组以上。
"""

import cv2
import numpy as np
import time
import os
import re

from pymycobot import Pro450Client
from scipy.spatial.transform import Rotation as R
import pyrealsense2 as rs


# ================================================================
#  标定板参数（charuco_A4_5x7_30mm，A4 100% 打印）
# ================================================================
# 5 列 x 7 行方格，成品 150 x 210 mm，内角点 4 x 6 = 24 个
CHARUCO_SQUARES_X = 5       # 方格列数（横向）
CHARUCO_SQUARES_Y = 7       # 方格行数（纵向）
SQUARE_LENGTH   = 30.0      # 方格边长  mm
MARKER_LENGTH   = 22.0      # ArUco 边长  mm
ARUCO_DICT      = cv2.aruco.DICT_4X4_50

# ================================================================
#  采样参数（手动采集，脚本不会主动移动机械臂）
# ================================================================
MIN_SAMPLES      = 15              # 最少采集组数：旋转不足会解出退化解
MAX_DROP_RATIO   = 0.30            # 最多剔除 30%，剔太多会只剩单一姿态
MIN_RX_SPREAD    = 40.0            # 绕 X 环形跨度下限（度）
MIN_RY_SPREAD    = 40.0            # 绕 Y 环形跨度下限（度）
TOOL_REF         = [0, 0, 170, 0, 0, -90]   # Pro450 的 get_coords() 返回法兰位姿，此项不影响读数

# ================================================================
#  D435 参数
# ================================================================
COLOR_W, COLOR_H, COLOR_FPS = 848, 480, 30

# ================================================================
#  输出文件
# ================================================================
TARGET_FILE = "aruco_demo.py"          # 结果自动回填到这个文件
BACKUP_FILE = "aruco_demo.py.bak"
SAMPLES_FILE = "handeye_samples.npz"   # 样本缓存，下次可直接复用


# ----------------------------------------------------------------
#  D435 初始化
# ----------------------------------------------------------------
def init_d435():
    pipeline = rs.pipeline()
    config = rs.config()
    ctx = rs.context()
    if len(ctx.query_devices()) == 0:
        print("未检测到 RealSense 相机")
        exit(1)
    config.enable_stream(rs.stream.color, COLOR_W, COLOR_H, rs.format.bgr8, COLOR_FPS)
    try:
        pipeline.start(config)
    except Exception as e:
        print(f"D435 启动失败：{e}")
        exit(1)
    # 丢掉前 30 帧等曝光稳定
    for _ in range(30):
        pipeline.wait_for_frames()
    print(f"D435 已启动 {COLOR_W}×{COLOR_H}@{COLOR_FPS}")
    return pipeline


def get_color_frame(pipeline):
    """取一帧彩色图，5 帧内取不到返回 None"""
    for _ in range(5):
        frames = pipeline.wait_for_frames()
        f = frames.get_color_frame()
        if f:
            return np.asanyarray(f.get_data())
    return None


# ----------------------------------------------------------------
#  myCobot 初始化
# ----------------------------------------------------------------
def init_robot():
    mc = Pro450Client()
    if mc.is_power_on() != 1:
        mc.power_on()
    mc.set_tool_reference(TOOL_REF)
    mc.set_end_type(0)                  # 0 = 法兰/夹爪，1 = 吸泵
    time.sleep(0.5)
    print("myCobot Pro 450 已连接")
    return mc


# ----------------------------------------------------------------
#  工具函数
# ----------------------------------------------------------------
def pose_to_base_tcp(xyzrpy):
    """get_coords() 的 [x,y,z,rx,ry,rz] 转成 4x4 的 T_base_tcp"""
    t = np.array(xyzrpy[:3])
    r = R.from_euler('xyz', xyzrpy[3:], degrees=True).as_matrix()
    T = np.eye(4)
    T[:3, :3] = r
    T[:3, 3] = t
    return T


def as_rotmat(x):
    """3 维旋转向量或 3x3 矩阵统一成 3x3 旋转矩阵"""
    a = np.asarray(x, dtype=np.float64)
    if a.size == 3:
        return cv2.Rodrigues(a.reshape(3, 1))[0]
    return a.reshape(3, 3)


def circular_spread_deg(angles_deg):
    """环形跨度：排序后取最大间隙，360 减之，自动处理 ±180 跳变"""
    angles = np.asarray(angles_deg, dtype=np.float64) % 360.0
    n = len(angles)
    if n <= 1:
        return 0.0
    angles = np.sort(angles)
    # 环形间隙：相邻点差 + 首尾环绕差
    gaps = np.diff(angles)
    wrap_gap = 360.0 - angles[-1] + angles[0]
    gaps = np.append(gaps, wrap_gap)
    spread = 360.0 - gaps.max()
    return spread


def max_angular_distance(rotmats):
    """各旋转相对第一个旋转的最大角距离（度），直接用旋转矩阵算，无欧拉角跳变"""
    n = len(rotmats)
    if n <= 1:
        return 0.0
    R0 = as_rotmat(rotmats[0])
    max_ang = 0.0
    for i in range(1, n):
        d = R0.T @ as_rotmat(rotmats[i])
        cos_a = (np.trace(d) - 1.0) / 2.0
        cos_a = np.clip(cos_a, -1.0, 1.0)
        ang = np.degrees(np.arccos(cos_a))
        if ang > max_ang:
            max_ang = ang
    return max_ang


def spread_summary(rotmats):
    """汇总各轴环形跨度、角间距与范围"""
    eul = np.array([R.from_matrix(as_rotmat(r)).as_euler("xyz", degrees=True)
                    for r in rotmats])
    # 归一化到 [-180, 180] 再算环形跨度和边界
    rx = (eul[:, 0] + 180) % 360 - 180
    ry = (eul[:, 1] + 180) % 360 - 180
    rz = (eul[:, 2] + 180) % 360 - 180
    return dict(
        rx_spread=circular_spread_deg(rx),
        ry_spread=circular_spread_deg(ry),
        rz_spread=circular_spread_deg(rz),
        max_ang=max_angular_distance(rotmats),
        rx_min=rx.min(), rx_max=rx.max(),
        ry_min=ry.min(), ry_max=ry.max(),
    )


def print_spread_hint(s, rx_ok, ry_ok):
    """格式化跨度提示；角间距仅作参考，不参与拦截"""
    lines = []
    rx_tip = "OK" if rx_ok else f"需≥{MIN_RX_SPREAD:.0f}°"
    ry_tip = "OK" if ry_ok else f"需≥{MIN_RY_SPREAD:.0f}°"
    lines.append(f"  rx 环形跨度 {s['rx_spread']:.0f}°  "
                 f"范围 [{s['rx_min']:+.0f}, {s['rx_max']:+.0f}]  {rx_tip}")
    lines.append(f"  ry 环形跨度 {s['ry_spread']:.0f}°  "
                 f"范围 [{s['ry_min']:+.0f}, {s['ry_max']:+.0f}]  {ry_tip}")
    lines.append(f"  最大角间距 {s['max_ang']:.0f}°（参考）")
    return "\n".join(lines)


def find_charuco_pose(board, dict_, camera_matrix, dist_coeffs, gray):
    """在灰度图里检测 ChArUco 板，返回 (rvec, tvec, charuco_corners) 或 None"""
    corners, ids, _ = cv2.aruco.detectMarkers(gray, dict_)
    if ids is None or len(ids) == 0:
        return None
    ret, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
        corners, ids, gray, board)
    if ret is None or ret < 4:
        return None
    ok, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
        charuco_corners, charuco_ids, board, camera_matrix, dist_coeffs,
        rvec=None, tvec=None, useExtrinsicGuess=False)
    if not ok:
        return None
    return rvec, tvec, charuco_corners


# ----------------------------------------------------------------
#  主流程
# ----------------------------------------------------------------
def main():
    print("=" * 60)
    print("  myCobot Pro 450 + D435 一键手眼标定")
    print("=" * 60)

    # 1. 初始化
    pipeline = init_d435()
    mc = init_robot()

    # finally 保证任何退出路径都释放资源
    def cleanup():
        try:
            pipeline.stop()
        except Exception:
            pass
        try:
            mc.stop()
        except Exception:
            pass

    try:
        _main_body(pipeline, mc)
    finally:
        cleanup()


def _main_body(pipeline, mc):

    # 2. 读 D435 内参（原厂标定）
    color_profile = pipeline.get_active_profile().get_stream(rs.stream.color)
    intr = color_profile.as_video_stream_profile().get_intrinsics()
    camera_matrix = np.array([
        [intr.fx, 0.0, intr.ppx],
        [0.0, intr.fy, intr.ppy],
        [0.0, 0.0, 1.0]])
    dist_coeffs = np.array([intr.coeffs])
    print(f"D435 内参：fx={intr.fx:.1f} fy={intr.fy:.1f} 畸变={intr.coeffs}")

    # 3. 建 Charuco 板 & ArUco 字典
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    charuco_board = cv2.aruco.CharucoBoard(
        (CHARUCO_SQUARES_X, CHARUCO_SQUARES_Y),
        squareLength=SQUARE_LENGTH,
        markerLength=MARKER_LENGTH,
        dictionary=aruco_dict)

    # 4. 手动采集：脚本不移动机械臂，由用户自己摆姿态
    print("\n请确保：Charuco 板已固定在桌面上、D435 能看到整块板")
    print("   采样要求：姿态要有变化（绕不同轴倾斜/旋转、距离远近），不要只做平移")
    print("   操作方式（在弹出的预览窗口里按键，先点一下窗口让它获得焦点）：")
    print("     SPACE = 记录当前姿态    q / ESC = 结束采集")

    # 样本缓存：gripper2base = TCP 在基座下，target2cam = 板在相机下；
    # R_* 存 Rodrigues(3,1)，as_rotmat() 会统一转成旋转矩阵
    R_gripper2base_list = []   # Rodrigues(3,1)，TCP@base 的旋转
    t_gripper2base_list = []   # (3,1)，TCP@base 的平移（mm）
    R_target2cam_list   = []   # Rodrigues(3,1)，board@cam 的旋转
    t_target2cam_list   = []   # (3,1)，board@cam 的平移（mm）

    collected = 0
    reused = False

    # 有缓存时可直接复用，不必重新摆姿态
    if os.path.exists(SAMPLES_FILE):
        ans = input(f"\n发现样本缓存 {SAMPLES_FILE}，复用它直接跑标定？(y/n): ").strip().lower()
        if ans.startswith('y'):
            data = np.load(SAMPLES_FILE)
            R_gripper2base_list = [np.array(x, np.float64) for x in data['Rg']]
            t_gripper2base_list = [np.array(x, np.float64).reshape(3, 1) for x in data['tg']]
            R_target2cam_list   = [np.array(x, np.float64) for x in data['Rt']]
            t_target2cam_list   = [np.array(x, np.float64).reshape(3, 1) for x in data['tt']]
            collected = len(R_gripper2base_list)
            reused = True
            print(f"已载入 {collected} 组样本，跳过采集")

    WIN = "Calibration Preview"
    if not reused:
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WIN, COLOR_W, COLOR_H)

    status = "Move to a pose, then press SPACE"
    status_color = (0, 255, 255)

    while not reused:
        frame = get_color_frame(pipeline)
        if frame is None:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        det = find_charuco_pose(charuco_board, aruco_dict,
                                camera_matrix, dist_coeffs, gray)

        view = frame.copy()
        if det is None:
            # 没检测到：红字提示，画面照常显示，方便对准与调光
            cv2.putText(view, "NO CHARUCO BOARD", (10, 32),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            n_corner = 0
            dist_mm = 0.0
        else:
            rvec, tvec, charuco_corners = det
            n_corner = len(charuco_corners)
            dist_mm = float(np.ravel(tvec)[2])
            cv2.aruco.drawDetectedCornersCharuco(view, charuco_corners, None, (0, 255, 0))
            cv2.drawFrameAxes(view, camera_matrix, dist_coeffs, rvec, tvec, 40)
            cv2.putText(view, f"corner {n_corner}/{4 * 6}   dist {dist_mm:.0f}mm",
                        (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        # 底部状态条
        h, w = view.shape[:2]
        cv2.rectangle(view, (0, h - 62), (w, h), (0, 0, 0), -1)
        cv2.putText(view, f"collected {collected}/{MIN_SAMPLES}",
                    (10, h - 38), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.putText(view, status, (10, h - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, status_color, 1)

        cv2.imshow(WIN, view)
        key = cv2.waitKey(1) & 0xFF

        if key in (27, ord('q')):
            if collected < MIN_SAMPLES:
                status = f"Need at least {MIN_SAMPLES} samples - keep collecting"
                status_color = (0, 0, 255)
                continue
            # 结束时检查跨度，不够直接拦截
            s = spread_summary(R_gripper2base_list)
            rx_ok = s['rx_spread'] >= MIN_RX_SPREAD
            ry_ok = s['ry_spread'] >= MIN_RY_SPREAD
            if not (rx_ok and ry_ok):
                cv2.destroyAllWindows()
                print(f"\n姿态变化不足，拒绝标定（采集 {collected} 组）")
                print(print_spread_hint(s, rx_ok, ry_ok))
                print("   请在当前安装姿态附近，向不同方向倾斜、旋转并改变距离；"
                      "无需让 rx 达到某个固定数值。")
                print("   已采集样本不会被缓存（避免下次误复用）\n")
                return
            break

        if key == 32:   # SPACE
            if det is None:
                status = "No ChArUco board - adjust angle, distance or lighting"
                status_color = (0, 0, 255)
                continue
            coords = mc.get_coords()
            if coords is None or len(coords) != 6:
                status = "Cannot read robot pose - try again"
                status_color = (0, 0, 255)
                continue

            T_base_tcp = pose_to_base_tcp(coords)
            R_g2b, _ = cv2.Rodrigues(T_base_tcp[:3, :3])
            t_g2b = T_base_tcp[:3, 3].reshape(3, 1)

            rvec_t2c, tvec_t2c = det[0], det[1]
            R_t2c, _ = cv2.Rodrigues(rvec_t2c)
            t_t2c = tvec_t2c.reshape(3, 1)

            R_gripper2base_list.append(R_g2b)
            t_gripper2base_list.append(t_g2b)
            R_target2cam_list.append(R_t2c)
            t_target2cam_list.append(t_t2c)

            collected += 1
            # 实时算跨度，采集过程中就能知道够不够
            s = spread_summary(R_gripper2base_list)
            cur_rx_ok = s['rx_spread'] >= MIN_RX_SPREAD
            cur_ry_ok = s['ry_spread'] >= MIN_RY_SPREAD
            cur_all_ok = cur_rx_ok and cur_ry_ok

            # 底部状态条显示简洁信息
            status = (f"#{collected}/{MIN_SAMPLES}  "
                      f"rx {s['rx_spread']:.0f}{'OK' if cur_rx_ok else '<'+str(int(MIN_RX_SPREAD))}  "
                      f"ry {s['ry_spread']:.0f}{'OK' if cur_ry_ok else '<'+str(int(MIN_RY_SPREAD))}  "
                      f"ang {s['max_ang']:.0f}")
            status_color = (0, 255, 0) if cur_all_ok else (0, 200, 255)

            # 终端详细输出
            print(f"  #{collected}  X={coords[0]:7.1f} Y={coords[1]:7.1f} "
                  f"Z={coords[2]:7.1f}mm")
            print(f"     {print_spread_hint(s, cur_rx_ok, cur_ry_ok)}")
            if not cur_all_ok and collected >= MIN_SAMPLES:
                missing = []
                if not cur_rx_ok:
                    missing.append(f"rx 还差 {MIN_RX_SPREAD - s['rx_spread']:.0f}°"
                                   f"（当前范围 [{s['rx_min']:+.0f}, {s['rx_max']:+.0f}]）")
                if not cur_ry_ok:
                    missing.append(f"ry 还差 {MIN_RY_SPREAD - s['ry_spread']:.0f}°")
                print(f"     还需：{'，'.join(missing)}")

    cv2.destroyAllWindows()
    if not reused and collected > 0:
        np.savez(SAMPLES_FILE,
                 Rg=np.array(R_gripper2base_list),
                 tg=np.array(t_gripper2base_list),
                 Rt=np.array(R_target2cam_list),
                 tt=np.array(t_target2cam_list))
        print(f"样本已缓存到 {SAMPLES_FILE}（下次运行可直接复用）")
    print(f"\n采集完成，共 {collected} 组")

    # 复跑场景才会走到这里（新采集按 q 时已拦截）
    if reused:
        s = spread_summary(R_gripper2base_list)
        rx_ok = s['rx_spread'] >= MIN_RX_SPREAD
        ry_ok = s['ry_spread'] >= MIN_RY_SPREAD
        print("   缓存样本姿态跨度:")
        print(print_spread_hint(s, rx_ok, ry_ok))
        if not (rx_ok and ry_ok):
            print("缓存样本姿态变化不足，拒绝标定")
            print("   请删除 handeye_samples.npz 后重采（不要复用旧缓存）\n")
            return

    # 6. 手眼标定 —— TSAI 方法
    # 闭环模型：T_base_board = T_base_tcp @ T_tcp_cam @ T_cam_board
    def compute_residuals(T_tcp_cam_try, idx):
        res = []
        for i in idx:
            # R 存的是 Rodrigues 向量，先用 as_rotmat 统一成矩阵
            T_base_tcp_i = np.eye(4)
            T_base_tcp_i[:3, :3] = as_rotmat(R_gripper2base_list[i])
            T_base_tcp_i[:3, 3]  = np.ravel(t_gripper2base_list[i])

            # rvec/tvec 即 target2cam（板在相机下）
            T_cam_board = np.eye(4)
            T_cam_board[:3, :3] = as_rotmat(R_target2cam_list[i])
            T_cam_board[:3, 3]  = np.ravel(t_target2cam_list[i])

            res.append((T_base_tcp_i @ T_tcp_cam_try @ T_cam_board)[:3, 3])
        return np.array(res)

    def solve_handeye(idx):
        Rg = [cv2.Rodrigues(as_rotmat(R_gripper2base_list[i]))[0] for i in idx]
        tg = [np.ravel(t_gripper2base_list[i]).reshape(3, 1) for i in idx]
        Rt = [cv2.Rodrigues(as_rotmat(R_target2cam_list[i]))[0] for i in idx]
        tt = [np.ravel(t_target2cam_list[i]).reshape(3, 1) for i in idx]
        Rc, tc = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=cv2.CALIB_HAND_EYE_TSAI)
        T = np.eye(4)
        T[:3, :3] = Rc
        T[:3, 3]  = tc.flatten()
        return T

    idx = list(range(collected))
    T_tcp_cam = solve_handeye(idx)
    residuals = compute_residuals(T_tcp_cam, idx)

    # 迭代剔除离群样本；剔除不能过量，否则只剩单一姿态，残差小而解错
    max_drop = int(collected * MAX_DROP_RATIO)
    for _ in range(6):
        dev = np.linalg.norm(residuals - residuals.mean(axis=0), axis=1)
        thr = max(2.5 * dev.std(), 5.0)
        keep = [k for k, d in enumerate(dev) if d <= thr]
        if len(keep) == len(dev):
            break
        if len(keep) < MIN_SAMPLES or len(keep) < collected - max_drop:
            print(f"   剔除会只剩 {len(keep)} 组（下限 {max(MIN_SAMPLES, collected - max_drop)} 组），超出上限，停止剔除")
            break
        idx = [idx[k] for k in keep]
        T_tcp_cam = solve_handeye(idx)
        residuals = compute_residuals(T_tcp_cam, idx)

    if len(idx) < collected:
        print(f"   已剔除 {collected - len(idx)} 组离群样本，用剩下 {len(idx)} 组解算")

    print("\n手眼矩阵 T_tcp_cam（眼在手上，后续代码要的就是它）：")
    print(T_tcp_cam)

    mean_center = residuals.mean(axis=0)
    std_center  = residuals.std(axis=0)
    err_3d = np.linalg.norm(residuals - mean_center, axis=1).mean()

    print(f"\n闭环验证（推算出的 board 在 base 下的位置）：")
    print(f"   中心均值 (mm): X={mean_center[0]:7.2f} Y={mean_center[1]:7.2f} Z={mean_center[2]:7.2f}")
    print(f"   中心标准差 (mm): X={std_center[0]:6.2f}  Y={std_center[1]:6.2f}  Z={std_center[2]:6.2f}")
    quality = "优秀" if err_3d <= 2 else ("可用" if err_3d <= 5 else "较大，建议多采几组")
    print(f"   平均 3D 误差: {err_3d:.2f} mm  （≤2mm 优秀，≤5mm 可用）→ {quality}")
    print("   注意：这个数字只反映样本之间的自洽性，不等于抓取精度。"
          "若姿态跨度不足，它同样会很小但解是错的")

    per = np.linalg.norm(residuals - mean_center, axis=1)
    print("   逐组偏差(mm): " + "  ".join(f"#{i + 1}:{e:.1f}" for i, e in zip(idx, per)))

    # 8. 自动回填到 aruco_demo.py
    if os.path.exists(TARGET_FILE):
        # 先备份
        if not os.path.exists(BACKUP_FILE):
            import shutil
            shutil.copy2(TARGET_FILE, BACKUP_FILE)
            print(f"\n已备份原文件 -> {BACKUP_FILE}")

        content = open(TARGET_FILE, "r", encoding="utf-8").read()

        # 匹配 Robot.__init__ 里 EyesInHand_matrix 的硬编码块
        matrix_text = (
            f"self.EyesInHand_matrix= np.array([\n"
            f"        [{T_tcp_cam[0,0]:.16e}, {T_tcp_cam[0,1]:.16e}, {T_tcp_cam[0,2]:.16e}, {T_tcp_cam[0,3]:.16e}],\n"
            f"        [{T_tcp_cam[1,0]:.16e}, {T_tcp_cam[1,1]:.16e}, {T_tcp_cam[1,2]:.16e}, {T_tcp_cam[1,3]:.16e}], \n"
            f"        [{T_tcp_cam[2,0]:.16e}, {T_tcp_cam[2,1]:.16e}, {T_tcp_cam[2,2]:.16e}, {T_tcp_cam[2,3]:.16e}], \n"
            f"        [0.0, 0.0, 0.0, 1.0]])"
        )

        pattern = re.compile(
            r"self\.EyesInHand_matrix\s*=\s*np\.array\(\["
            r"[\s\S]*?"
            r"\[0\.0,\s*0\.0,\s*0\.0,\s*1\.0\]\]\)"
        )
        if pattern.search(content):
            content_new = pattern.sub(matrix_text, content)
            open(TARGET_FILE, "w", encoding="utf-8").write(content_new)
            print(f"已把新手眼矩阵回填到 {TARGET_FILE}")
        else:
            print("没在文件里找到 EyesInHand_matrix 的硬编码块，请手动替换")
    else:
        print(f"没找到 {TARGET_FILE}，请手动把下面矩阵粘贴到 Robot.__init__：")

    # 9. 结束
    print("\n标定完成！")
    print("运行 `python aruco_demo.py` 前请确认 D435 安装牢固、工具坐标系已对准")


if __name__ == "__main__":
    main()
