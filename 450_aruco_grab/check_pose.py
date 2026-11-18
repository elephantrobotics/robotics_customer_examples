"""
抓取位姿核对工具（只读，不动机械臂）

实时预览画面，把算出的抓取点叠加到画面上，用来核对抓取参数是否准确。
用法：python check_pose.py，窗口里 SPACE 打印数据，q / ESC 退出

相机、字典、标记边长、手眼矩阵都复用 aruco_demo.py，看到的就是实际抓取的值。
机械臂只读当前位姿，不发运动指令，夹爪也不动作。
"""

import re
import numpy as np
import cv2
from scipy.spatial.transform import Rotation as R
from pymycobot import Pro450Client

from aruco_demo import Aruco_Detect, Z_OFFSET, TOOL_LENGTH

# ---------- 与 aruco_demo.py 保持一致的参数 ----------
TOOL_REF    = [0, 0, 170, 0, 0, -90]   # 与 aruco_demo.py 的 set_tool_reference 保持一致
BLOCK_SIZE  = 30.0
HALF_BLOCK  = BLOCK_SIZE / 2
PRE_LIFT    = 50.0
TARGET_IDS  = list(range(0, 17))


def load_handeye(path="aruco_demo.py"):
    """从 aruco_demo.py 读取手眼矩阵，避免两处数值不一致"""
    text = open(path, encoding="utf-8").read()
    m = re.search(r"EyesInHand_matrix\s*=\s*np\.array\(\[([\s\S]*?)\]\s*\]\)", text)
    if not m:
        raise RuntimeError("没在 aruco_demo.py 里找到 EyesInHand_matrix")
    values = [float(x) for x in re.findall(r"-?\d+\.?\d*(?:[eE][-+]?\d+)?", m.group(1))]
    return np.array(values).reshape(4, 4)


def raise_along_z(pose, dz):
    """沿工具 Z 轴平移，与 aruco_demo.py 一致"""
    x, y, z, rx, ry, rz = pose
    R_mat = R.from_euler("xyz", [rx, ry, rz], degrees=True).as_matrix()
    new_pos = np.array([x, y, z]) + R_mat @ np.array([0, 0, -dz])
    return [new_pos[0], new_pos[1], new_pos[2], rx, ry, rz]


def marker_to_pose(cam, tid, rvec, tvec, T_base_tcp, T_tcp_cam):
    """换算基座下的位姿，返回 (顶面, 抓取点, 相机下坐标, 未补偿顶面, 未补偿抓取点)"""
    T_cam_marker = np.eye(4)
    T_cam_marker[:3, :3] = cv2.Rodrigues(np.asarray(rvec).reshape(3, 1))[0]
    T_cam_marker[:3, 3] = np.asarray(tvec).flatten()

    T_base_marker = T_base_tcp @ T_tcp_cam @ T_cam_marker
    pose = list(T_base_marker[:3, 3]) + list(
        R.from_matrix(T_base_marker[:3, :3]).as_euler("xyz", degrees=True))

    # 与 aruco_demo.py 相同：姿态沿用当前法兰姿态，视觉只决定 XYZ
    pose[3], pose[4], pose[5] = R.from_matrix(
        T_base_tcp[:3, :3]).as_euler("xyz", degrees=True)

    pose_raw = list(pose)          # 未加补偿，仅用于对比显示
    pose[2] += Z_OFFSET

    grasp = raise_along_z(pose, dz=-HALF_BLOCK)          # 顶面 -> 积木中心
    grasp_raw = raise_along_z(pose_raw, dz=-HALF_BLOCK)
    return pose, grasp, T_cam_marker, pose_raw, grasp_raw


def main():
    T_tcp_cam = load_handeye()
    print("手眼矩阵 T_tcp_cam（读取自 aruco_demo.py）：")
    print(np.round(T_tcp_cam, 3))

    mc = Pro450Client()
    if mc.is_power_on() != 1:
        mc.power_on()
    mc.set_tool_reference(TOOL_REF)
    mc.set_end_type(0)
    print(f"机械臂已连接，工具坐标系 {TOOL_REF}（只读，不会运动）")

    cam = Aruco_Detect()
    cv2.namedWindow("check_pose", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("check_pose", 848, 480)
    cv2.moveWindow("check_pose", 60, 60)
    print("窗口已打开，按 SPACE 打印数据，q/ESC 退出")

    T_base_tcp = None
    frame_idx = 0

    try:
        while True:
            frames = cam.pipeline.wait_for_frames()
            color = frames.get_color_frame()
            if not color:
                continue
            frame = np.asanyarray(color.get_data())
            frame_idx += 1

            # 每 15 帧读一次机械臂位姿，避免串口读取拖慢画面
            if frame_idx % 15 == 1:
                coords = mc.get_coords()
                if coords and len(coords) == 6:
                    T_base_tcp = np.eye(4)
                    T_base_tcp[:3, :3] = R.from_euler(
                        "xyz", coords[3:], degrees=True).as_matrix()
                    T_base_tcp[:3, 3] = coords[:3]

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, cam.ARUCO_DICT, parameters=cam.detector_params)

            info_lines = []
            if ids is not None and T_base_tcp is not None:
                for i in range(len(ids)):
                    marker_id = int(ids[i][0])
                    if marker_id not in TARGET_IDS:
                        continue

                    rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(
                        corners[i], cam.mark_size, cam.camera_matrix, cam.dist_coeffs)
                    rvec = np.asarray(rvec).reshape(3, 1)
                    tvec = np.asarray(tvec).reshape(3, 1)

                    # 与 aruco_demo.py 相同的姿态修正
                    rot = R.from_matrix(cv2.Rodrigues(rvec)[0])
                    rot_flip = rot * R.from_euler("x", 180, degrees=True)
                    yaw = rot_flip.as_euler("xyz", degrees=True)[2]
                    final_rvec = rot_flip.as_rotvec().reshape(3, 1)
                    if -140 <= yaw <= -50:
                        final_rvec = cam.adjust_yaw_for_problematic_range(final_rvec)

                    pose, grasp, T_cam_marker, pose_raw, grasp_raw = marker_to_pose(
                        cam, marker_id, final_rvec, tvec, T_base_tcp, T_tcp_cam)

                    cv2.aruco.drawDetectedMarkers(frame, [corners[i]], ids[i])
                    cv2.drawFrameAxes(frame, cam.camera_matrix, cam.dist_coeffs,
                                      final_rvec, tvec, 30)

                    x0, y0 = int(corners[i][0][0][0]), int(corners[i][0][0][1])
                    cv2.putText(frame, f"id={marker_id} d={np.linalg.norm(tvec):.0f}mm",
                                (x0, max(y0 - 40, 15)), cv2.FONT_HERSHEY_SIMPLEX,
                                0.5, (0, 255, 0), 1)
                    cv2.putText(frame, f"grasp X={grasp[0]:.0f} Y={grasp[1]:.0f} Z={grasp[2]:.0f}",
                                (x0, max(y0 - 20, 30)), cv2.FONT_HERSHEY_SIMPLEX,
                                0.5, (0, 255, 255), 1)

                    flange = raise_along_z(grasp, dz=TOOL_LENGTH)   # 夹持中心 -> 法兰（下发用）
                    flange_raw = raise_along_z(grasp_raw, dz=TOOL_LENGTH)
                    info_lines.append(
                        f"  --- 标记 id={marker_id} ---\n"
                        f"  相机下坐标     x={T_cam_marker[0, 3]:7.1f} "
                        f"y={T_cam_marker[1, 3]:7.1f} z={T_cam_marker[2, 3]:7.1f} mm"
                        f"   距离={np.linalg.norm(tvec):.0f} mm\n"
                        f"  积木顶面(基座) X={pose[0]:7.1f} Y={pose[1]:7.1f} Z={pose[2]:7.1f} "
                        f"rx={pose[3]:6.1f} ry={pose[4]:6.1f} rz={pose[5]:7.1f}\n"
                        f"  抓取点(夹持中心) X={grasp[0]:7.1f} Y={grasp[1]:7.1f} Z={grasp[2]:7.1f}\n"
                        f"  法兰目标(下发)   X={flange[0]:7.1f} Y={flange[1]:7.1f} Z={flange[2]:7.1f}"
                        f"   (已含 Z{Z_OFFSET:+.1f})\n"
                        f"  [未补偿] 夹持中心 X={grasp_raw[0]:7.1f} Y={grasp_raw[1]:7.1f} "
                        f"Z={grasp_raw[2]:7.1f}\n"
                        f"  [未补偿] 法兰目标 X={flange_raw[0]:7.1f} Y={flange_raw[1]:7.1f} "
                        f"Z={flange_raw[2]:7.1f}")

            if ids is None or len(info_lines) == 0:
                cv2.putText(frame, "NO MARKER", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

            cv2.imshow("check_pose", frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord(" "):
                if not info_lines:
                    print("没识别到标记")
                else:
                    print()
                    for line in info_lines:
                        print(line)
                    print("   参考：木块 30mm 高平放在桌面时，顶面 Z≈30、夹持中心 Z≈15；"
                          "真正下发给机械臂的是“法兰目标”那行")
    finally:
        cam.close_cam()


if __name__ == "__main__":
    main()
