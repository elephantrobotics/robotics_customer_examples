"""
竖直堆叠：固定拍照位识别 -> ENTER 确认 -> 按左上到右下顺序抓取，逐层堆到同一个点

流程：
  1. 回拍照位停稳，相机实时预览，并标出每块的抓取顺序 #1、#2 ...
  2. 按 ENTER 开始，依次执行：回拍照位 -> 抓取 -> 回拍照位 -> 过渡点 -> 下降放料 -> 抬回过渡点
  3. 全部放完后再回拍照位待命
  预览窗口里 q / ESC 可随时中止

运行：python stack_demo.py
"""

import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

from aruco_demo import Aruco_Detect, Robot


# ---------------- 堆叠参数 ----------------
PHOTO_ANGLE = [0.0, 0.0, -90.0, 0.0, 0.0, -45.0]   # 固定拍照位关节角

# 第 0 层放料时的法兰位姿（实测），send_coords 直接下发
STACK_POSE = [85.3, 301.7, 185.6, 176.5, 3.5, 44.9]

# 堆叠点上方的过渡点，下降放料前先到这里
TRANSIT_POSE = [85.4, 238.4, 459.1, -172.9, -7, 44.6]

BLOCK_COUNT = 5                   # 一次任务要堆几块
BLOCK_ID_RANGE = range(0, 50)     # 参与抓取的 ArUco id 范围

ROW_THRESHOLD = 40.0              # 同一行判定阈值：相机 y 方向间距小于它算同行

LAYER_HEIGHT = 60.0               # 每叠一块，放置高度向上叠加多少 mm


def _sort_top_left_to_bottom_right(found, row_threshold=ROW_THRESHOLD):
    """按画面"左上到右下"排序：相机 +x 朝右、+y 朝下，
    先按 tvec[1] 分行，行内再按 tvec[0] 从左到右。"""
    if len(found) <= 1:
        return list(found)
    rows = sorted(found, key=lambda m: float(np.ravel(m[2])[1]))
    clusters = [[rows[0]]]
    for m in rows[1:]:
        y_curr = float(np.ravel(m[2])[1])
        y_last = float(np.ravel(clusters[-1][-1][2])[1])
        if abs(y_curr - y_last) > row_threshold:
            clusters.append([m])
        else:
            clusters[-1].append(m)
    ordered = []
    for row in clusters:
        ordered.extend(sorted(row, key=lambda m: float(np.ravel(m[2])[0])))
    return ordered


def detect_grid_picker(cam, target_ids, block_count=BLOCK_COUNT):
    """预览识别并标出抓取顺序；按 ENTER 返回排序后的前 block_count 个，q/ESC 返回空列表。"""
    win = "stack_detect"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)
    cv2.moveWindow(win, 60, 60)

    params = cv2.aruco.DetectorParameters()
    params.minMarkerPerimeterRate = 0.01
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    while True:
        frames = cam.pipeline.wait_for_frames()
        color = frames.get_color_frame()
        if not color:
            continue
        frame = np.asanyarray(color.get_data())

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, cam.ARUCO_DICT, parameters=params)

        found = []
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for i in range(len(ids)):
                marker_id = int(ids[i][0])
                if marker_id not in target_ids:
                    continue

                rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(
                    corners[i], cam.mark_size, cam.camera_matrix, cam.dist_coeffs)
                rvec = np.asarray(rvec).reshape(3, 1)
                tvec = np.asarray(tvec).reshape(3, 1)

                rot = R.from_matrix(cv2.Rodrigues(rvec)[0])
                rot_flip = rot * R.from_euler("x", 180, degrees=True)
                yaw = rot_flip.as_euler("xyz", degrees=True)[2]
                final_rvec = rot_flip.as_rotvec().reshape(3, 1)
                if -140 <= yaw <= -50:
                    final_rvec = cam.adjust_yaw_for_problematic_range(final_rvec)

                found.append([marker_id, final_rvec, tvec])

        # 按"左上到右下"排好，画序号
        ordered = _sort_top_left_to_bottom_right(found)
        for idx, entry in enumerate(ordered):
            marker_id = int(entry[0])
            tvec = np.ravel(entry[2])
            # 从 tvec 反投影到像素坐标，得到标记中心
            u, v, _ = cam.camera_matrix @ tvec
            u = int(round(u / tvec[2]))
            v = int(round(v / tvec[2]))
            label = f"#{idx + 1} id={marker_id}"
            cv2.putText(frame, label, (u - 40, v - 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            cv2.circle(frame, (u, v), 6, (0, 255, 255), -1)

        n = len(ordered)
        top = (f"ENTER = start stacking ({n}/{block_count})   q/ESC = quit   "
               "order: top-left -> right")
        cv2.putText(frame, top, (10, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)

        cv2.imshow(win, frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            cv2.destroyWindow(win)
            return []
        if key in (13, 10):                  # ENTER / 回车
            cv2.destroyWindow(win)
            return ordered[:block_count]


class StackRobot(Robot):
    """在 aruco_demo.Robot 基础上，把放置改成单点逐层堆叠"""

    def __init__(self):
        super().__init__()
        self.photo_angle = PHOTO_ANGLE      # 覆盖父类默认拍照位

    def go_photho(self):
        """回到拍照位并等到位后再返回，避免臂还在动就识别导致漏检"""
        self.mc.send_angles(self.photo_angle, self.robot_speed)
        deadline = time.time() + 25.0
        angles = None
        while time.time() < deadline:
            time.sleep(0.3)
            angles = self.mc.get_angles()
            if angles and len(angles) == 6 and max(
                    abs(a - b) for a, b in zip(angles, self.photo_angle)) < 1.0:
                time.sleep(1.2)          # 再等机身完全停稳，避免图像拖影
                return True
        print(f"未在 25 秒内回到拍照位，当前关节角度 {angles}，继续识别")
        return False

    def place_stack(self, layer):
        """放到堆叠点第 layer 层（从 0 开始）：拍照位 -> 过渡点 -> 下降放料 -> 抬回过渡点"""
        pose = list(STACK_POSE)
        pose[2] += layer * LAYER_HEIGHT

        # 夹着积木先回到固定识别位
        self.go_photho()

        # 再到堆叠点上方的过渡点
        self.mc.send_coords(TRANSIT_POSE, self.robot_speed)
        time.sleep(1.5)

        # 竖直下降到该层高度
        self.mc.send_coords(pose, self.robot_speed)
        time.sleep(1.5)

        # 松开积木
        self.mc.set_pro_gripper_open()
        time.sleep(1.0)

        # 竖直抬起，离开刚放下的积木
        self.mc.send_coords(TRANSIT_POSE, self.robot_speed)
        time.sleep(1.0)


def main():
    # 720p 采图，标记像素更足，减少漏检
    cam = Aruco_Detect(width=1280, height=720)
    robot = StackRobot()

    try:
        print(f"机械臂先去固定识别位（{PHOTO_ANGLE}）")
        robot.go_photho()

        print(f"预览识别窗口已打开，把 {BLOCK_COUNT} 块积木摆好后按 ENTER 开始堆叠")
        ordered = detect_grid_picker(cam, BLOCK_ID_RANGE, BLOCK_COUNT)
        if not ordered:
            print("未按 ENTER 就退出了")
            return

        if len(ordered) < BLOCK_COUNT:
            print(f"警告：只识别到 {len(ordered)} 块，需要 {BLOCK_COUNT} 块")

        print(f"确认：按左上到右下的顺序，依次抓取 {len(ordered)} 块")
        for i, e in enumerate(ordered):
            print(f"  #{i + 1}  id={int(e[0])}  tvec={np.ravel(e[2]).round(1)}")

        # 逐块：回拍照位 -> 抓取 -> 放到第 i 层
        for i, entry in enumerate(ordered):
            marker_id = int(entry[0])
            print(f"\n--- 第 {i + 1}/{len(ordered)} 层，抓 id={marker_id} ---")
            robot.go_photho()
            robot.grasp([entry])                  # grasp 每次只处理 result[0]
            robot.place_stack(i)

        print(f"\n全部完成，共堆叠 {len(ordered)} 层")
        print("机械臂回到固定识别位")
        robot.go_photho()
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        cam.close_cam()
        robot.mc.stop()
        robot.mc.set_pro_gripper_open()


if __name__ == "__main__":
    main()
