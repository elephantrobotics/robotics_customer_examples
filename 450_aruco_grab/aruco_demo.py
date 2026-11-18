import cv2
import numpy as np
import os
from pymycobot import Pro450Client
import time
from scipy.spatial.transform import Rotation as R
import pyrealsense2 as rs


# 手眼标定 Z 方向的系统偏差补偿（mm）：视觉顶部 Z=18.1，实际 30.0，差 11.9
Z_OFFSET = 11.9

# 法兰面到夹爪两指夹持中心的距离（mm）：法兰 Z=179.4 时夹持中心 Z=15.0
# send_coords 下发的是法兰坐标，夹持中心必须沿工具轴退回这个距离
TOOL_LENGTH = 164.4


class Aruco_Detect():
    """RealSense D435 封装：取流、内参、ArUco 检测。"""
    def __init__(self, mark_size=22, width=848, height=480, fps=30):
        self.mark_size = mark_size
        self.ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector_params = cv2.aruco.DetectorParameters()

        # ---------- 枚举 D435 并选择可用分辨率 ----------
        self.pipeline = rs.pipeline()
        self.config = rs.config()

        # 枚举连接的设备
        ctx = rs.context()
        devices = ctx.query_devices()
        if len(devices) == 0:
            print("错误：未检测到 RealSense 相机，请检查 USB 连接")
            exit(1)
        dev = devices[0]
        print(f"已连接相机：{dev.get_info(rs.camera_info.name)} (SN: {dev.get_info(rs.camera_info.serial_number)})")

        # 收集彩色流支持的 (width, height, fps) 组合
        color_sensor = dev.query_sensors()[1]  # D435 的 sensors[0]=Depth, [1]=Color
        color_profiles = [
            (p.as_video_stream_profile().width(),
             p.as_video_stream_profile().height(),
             p.fps())
            for p in color_sensor.get_stream_profiles()
            if p.stream_type() == rs.stream.color and p.format() == rs.format.bgr8
        ]
        print(f"彩色流可用 profile: {sorted(set(color_profiles))}")

        # 选分辨率：优先用传入参数，不可用则回退到常见组合
        wanted = (width, height, fps)
        if wanted in color_profiles:
            chosen = wanted
        else:
            for fallback in [(848, 480, 30), (640, 480, 30), (1280, 720, 30), (640, 480, 15)]:
                if fallback in color_profiles:
                    chosen = fallback
                    print(f"  请求 {wanted} 不可用，回退到 {chosen}")
                    break
            else:
                chosen = color_profiles[0]
                print(f"  回退到唯一可用 {chosen}")

        self.config.enable_stream(rs.stream.color, chosen[0], chosen[1], rs.format.bgr8, chosen[2])

        # ---------- 启动 pipeline 并读取内参 ----------
        try:
            self.pipeline.start(self.config)
        except Exception as e:
            print(f"错误：D435 启动失败 ({e})，请确认已安装 RealSense 驱动")
            exit(1)

        # 等几帧让自动曝光/白平衡稳定
        for _ in range(30):
            frames = self.pipeline.wait_for_frames()
            if frames.get_color_frame():
                break

        # 从 SDK 读 D435 原厂标定内参
        color_profile = self.pipeline.get_active_profile().get_stream(rs.stream.color)
        intr = color_profile.as_video_stream_profile().get_intrinsics()

        self.camera_matrix = np.array([
            [intr.fx, 0.0, intr.ppx],
            [0.0, intr.fy, intr.ppy],
            [0.0, 0.0, 1.0]
        ])
        self.dist_coeffs = np.array([intr.coeffs])  # [k1, k2, p1, p2, k3]

        print(f"D435 内参已加载（{chosen[0]}x{chosen[1]}）：")
        print(f"  fx={intr.fx:.2f}, fy={intr.fy:.2f}, ppx={intr.ppx:.2f}, ppy={intr.ppy:.2f}")
        print(f"  dist={self.dist_coeffs}")

    def adjust_yaw_for_problematic_range(self, rvec):

        R_matrix, _ = cv2.Rodrigues(rvec)

        r = R.from_matrix(R_matrix)
        euler_angles = r.as_euler('xyz', degrees=True)

        roll, pitch, yaw = euler_angles

        if -140 <= yaw <= -50:
            adjusted_yaw = ((yaw + 180) + 180) % 360 - 180  # 加180度取补角

            new_euler = [-roll, pitch, adjusted_yaw]

            new_rot = R.from_euler('xyz', new_euler, degrees=True)
            new_R_matrix = new_rot.as_matrix()

            new_rvec, _ = cv2.Rodrigues(new_R_matrix)

            return new_rvec
        else:
            return rvec

    def detect(self, target_ids):
        """截取一帧识别目标标记，返回 [id, rvec, tvec] 列表，按深度排序。"""
        detected_markers = []
        while True:
            # 跳过若干帧让自动曝光稳定
            for _ in range(5):
                frames = self.pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue

            frame = np.asanyarray(color_frame.get_data())

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.ARUCO_DICT, parameters=self.detector_params)
            if ids is not None:
                for i in range(len(ids)):
                    marker_id = ids[i][0]

                    if marker_id in target_ids:
                        rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(
                            corners[i], self.mark_size, self.camera_matrix, self.dist_coeffs)

                        cv2.aruco.drawDetectedMarkers(frame, [corners[i]], ids[i])
                        R_matrix, _ = cv2.Rodrigues(rvec)

                        rot = R.from_matrix(R_matrix)
                        rot_flip = rot * R.from_euler('x', 180, degrees=True)  # 绕 X 翻转 180 度

                        new_rvec = rot_flip.as_rotvec().reshape((3, 1))
                        roll, pitch, yaw = rot_flip.as_euler('xyz', degrees=True)

                        temp_rot_matrix = rot_flip.as_matrix()
                        temp_rvec, _ = cv2.Rodrigues(temp_rot_matrix)

                        adjusted_rvec = self.adjust_yaw_for_problematic_range(temp_rvec)

                        adjusted_rot_matrix, _ = cv2.Rodrigues(adjusted_rvec)
                        adjusted_rot = R.from_matrix(adjusted_rot_matrix)

                        if -140 <= yaw <= -50:
                            adjusted_euler = adjusted_rot.as_euler('xyz', degrees=True)
                            print(f"After adjustment - roll: {adjusted_euler[0]:.2f}, pitch: {adjusted_euler[1]:.2f}, yaw: {adjusted_euler[2]:.2f}")
                            final_rvec = adjusted_rvec
                        else:
                            final_rvec = new_rvec

                        detected_markers.append([marker_id, final_rvec, tvec[0]])

                cv2.imshow("frame", frame)
                cv2.waitKey(0)
                cv2.destroyAllWindows()
                detected_markers = sorted(detected_markers, key=lambda x: np.ravel(x[2])[2])
                return detected_markers

            cv2.imshow("frame", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                self.close_cam()

    def close_cam(self):
        self.pipeline.stop()
        cv2.destroyAllWindows()


class Robot():
    """Pro 450 + F100 夹爪封装：手眼换算、抓取、放置。"""
    def __init__(self):
        self.photo_angle=[0.0, 0.0, -90.0, 0.0, 0.0, 0.0]
        self.A_area=[100.8, -328.2, 30.0, -179.99, 0.0, -89.94]
        self.B_area=[190.0, -328.2, 30.0, -179.99, 0.0, -89.95]
        self.C_area=[100.0, -267.0, 30.0, -179.99, 0.0, -89.94]
        self.D_area=[190.0, -267.0, 30.0, -179.99, 0.0, -89.94]
        self.tmp_angle=[-49.63, -19.37, -111.4, 40.77, 0.0, 40.32]
        self.count=0
        self.z_offset=0
        self.BLOCK_SIZE=30.0          # 积木边长 mm
        self.HALF_BLOCK=self.BLOCK_SIZE/2   # 夹爪 TCP 落在积木中心高度
        self.EyesInHand_matrix= np.array([
        [7.2726917029620575e-01, -6.8513343187841358e-01, 4.0886849465028595e-02, 4.8886953078956509e+01],
        [6.8635133201052401e-01, 7.2587369577405414e-01, -4.5046940303370260e-02, -9.8032495699826100e+01], 
        [1.1844762759323710e-03, 6.0823994490850943e-02, 9.9814780404012748e-01, 1.6719192751165870e+01], 
        [0.0, 0.0, 0.0, 1.0]])

        self.robot_speed=40
        self.mc=Pro450Client()
        if self.mc.is_power_on()!=1:
            self.mc.power_on()
        # 工具坐标系：myGripper F100 的 TCP
        self.mc.set_tool_reference([0,0,170,0,0,-90])
        self.mc.set_end_type(0)          # 0 = 法兰/夹爪，1 = 吸泵
        # myGripper F100 力控夹爪初始化
        self.mc.set_pro_gripper_enabled(1)
        self.mc.set_pro_gripper_speed(50)
        self.mc.set_pro_gripper_torque(50)
        self.mc.set_pro_gripper_open()

    def to_flange(self, pose):
        """把夹持中心位姿转成法兰位姿：沿工具 Z 轴退回 TOOL_LENGTH"""
        return self.raise_along_z(pose, dz=TOOL_LENGTH)

    def raise_along_z(self,pose, dz=50):
        x, y, z, rx, ry, rz = pose
        position = np.array([x, y, z])
        euler_angles_deg = np.array([rx, ry, rz])
        
        rot = R.from_euler('xyz', euler_angles_deg, degrees=True)
        R_mat = rot.as_matrix()  
        
        delta = np.array([0, 0, -dz])
        new_position = position + R_mat @ delta
        
        new_pose = [new_position[0], new_position[1], new_position[2],
                    rx, ry, rz]
        
        return new_pose

    def go_photho(self):
        self.mc.send_angles(self.photo_angle,self.robot_speed)
        time.sleep(3)

    def grasp(self,result):
        """按识别结果算抓取位姿并抓取，每次只处理第一块。"""
        robot_pose=self.mc.get_coords()
        for i in range(1):
            aruco_To_cam=np.eye(4)
            rvec = np.asarray(result[i][1]).flatten()
            tvec = np.asarray(result[i][2]).flatten()
        
            R_matrix, _ = cv2.Rodrigues(rvec)
            aruco_To_cam[:3, :3] = R_matrix
            aruco_To_cam[:3, 3] = tvec
            robot_translation = np.array(robot_pose[:3])
            euler_angles_deg = np.array(robot_pose[3:])
            r = R.from_euler('xyz', euler_angles_deg, degrees=True)
            robot_rotation_matrix = r.as_matrix()
            gripper_To_base=np.eye(4)
            gripper_To_base[:3, :3] = robot_rotation_matrix
            gripper_To_base[:3, 3] = robot_translation
            aruco_To_base=gripper_To_base @ self.EyesInHand_matrix @ aruco_To_cam
            rotation_matrix = aruco_To_base[:3, :3]
            translation = aruco_To_base[:3, 3]
            r = R.from_matrix(rotation_matrix)
            euler_angles = r.as_euler('xyz', degrees=True)  
            grasp_pose=[]
            grasp_pose.extend(translation)
            grasp_pose.extend(euler_angles)
         
            # 姿态沿用当前法兰姿态，视觉只决定 XYZ：
            # 竖直向下时沿工具轴偏移只改 Z，J6 不用转，也不会顶限位
            grasp_pose[3] = robot_pose[3]
            grasp_pose[4] = robot_pose[4]
            grasp_pose[5] = robot_pose[5]

            grasp_pose[2] += Z_OFFSET      # 补偿标定的 Z 系统偏差


            # ArUco 给的是顶面，TCP 沿工具 Z 降到积木中心
            grasp_pose = self.raise_along_z(grasp_pose, dz=-self.HALF_BLOCK)

            pre_grasp_pose=self.raise_along_z(grasp_pose, dz=50)

            # 夹持中心 -> 法兰坐标，send_coords 下发用
            grasp_pose = self.to_flange(grasp_pose)
            pre_grasp_pose = self.to_flange(pre_grasp_pose)
                
            self.mc.set_pro_gripper_open()
            time.sleep(1)
            print("pre_grasp_pose=",pre_grasp_pose)
            self.mc.send_coords(pre_grasp_pose,self.robot_speed)
            time.sleep(1)
            print("grasp_pose=",grasp_pose)
            self.mc.send_coords(grasp_pose,self.robot_speed)
            time.sleep(1)
            self.mc.set_pro_gripper_close()
            time.sleep(1.5)
            self.mc.send_coords(pre_grasp_pose,self.robot_speed)
            time.sleep(1)

    def placed(self,target:list):
        self.mc.send_angles(self.tmp_angle,self.robot_speed)
        time.sleep(2)

        place_coord=target.copy()
        place_coord[2]+=self.BLOCK_SIZE+15      # 先到堆叠点上方
        self.mc.send_coords(self.to_flange(place_coord),self.robot_speed)
        time.sleep(1.5)
        if self.z_offset==1:
            place_coord[2]=target[2]+self.BLOCK_SIZE-self.HALF_BLOCK   # 上层：TCP 到上层积木中心
            self.z_offset=0
        else:
            place_coord[2]=target[2]-self.HALF_BLOCK                   # 下层：TCP 到下层积木中心
            self.z_offset+=1
        self.mc.send_coords(self.to_flange(place_coord),self.robot_speed)
        time.sleep(1.5)

        self.mc.set_pro_gripper_open()          # 松开积木
        time.sleep(1)
        self.mc.send_coord(3,120,self.robot_speed)
        self.count+=1
        place_coord=None



    def palletizing(self):
        if self.count<2:
            self.placed(self.A_area)
        elif self.count<4:
            self.placed(self.B_area)
        elif self.count<6:
            self.placed(self.C_area)
        elif self.count<8:
            self.placed(self.D_area)    
        
        if self.count==8:
            print("end")
            exit(0)        
                    
       

if __name__=="__main__":
    cam=Aruco_Detect()
    robot=Robot()
    try:
        target_id= list(range(0, 17))
        robot.robot_speed=40
        while 1:
            robot.go_photho()
            input("Preparing to take photos")
            result=cam.detect(target_id)
            robot.grasp(result)
            robot.palletizing()

    except:
        cam.close_cam()
        robot.mc.stop()
        robot.mc.set_pro_gripper_open()