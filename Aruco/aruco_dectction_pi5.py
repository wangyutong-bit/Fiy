import cv2
import cv2.aruco as aruco
import numpy as np
import subprocess
import multiprocessing as mp
import threading
from datalink_serial import datalink
import queue
import socket
import libcamera
from picamera2 import Picamera2
import time

with np.load('/home/pi/Aruco/calibration_data.npz') as data:
    camera_matrix = data['camera_matrix']
    dist_coeffs = data['dist_coeffs']
f_x = camera_matrix[0, 0]  # 获取水平焦距
f_y = camera_matrix[1, 1]  # 获取垂直焦距
cx = camera_matrix[0, 2]   # 图像中心的 x 坐标
cy = camera_matrix[1, 2]   # 图像中心的 y 坐标
# ArUco字典和检测参数
aruco_dict = aruco.Dictionary_get(aruco.DICT_6X6_250)
parameters = aruco.DetectorParameters_create()

def qr_code_detection():
    aruco_size = 0.1  # ArUco码的实际边长，单位：米
    kp_x = 0.6 #pid参数
    kp_y = 0.6
    kp_alt = 0.6
    kp_yaw = 0.3

    dl = datalink()  # 实例化 datalink
    data_thread = threading.Thread(target=dl.drone)
    heartbeat_thread = threading.Thread(target=dl.heartbeat)
    data_thread.start()
    heartbeat_thread.start()

    # 初始化 Picamera2
    picam2 = Picamera2()
    config = picam2.create_preview_configuration(
        main={"format": "RGB888", "size": (1280, 720)}  # 可调整分辨率
    )
    # config["transform"] = libcamera.Transform(hflip=1, vflip=1)  # 如需翻转
    picam2.configure(config)
    picam2.start()

    time.sleep(2)  # 等待摄像头稳定

    while True:
        frame = picam2.capture_array()

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

        if ids is not None:
            # 估计ArUco码的位姿
            rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(corners, aruco_size, camera_matrix, dist_coeffs)
            
            for i in range(len(ids)):
                # 获取ArUco码的旋转向量和位移向量
                rvec = rvecs[i][0]
                tvec = tvecs[i][0]

                # 绘制检测到的ArUco码的边框和轴
                aruco.drawDetectedMarkers(frame, corners)
                #aruco.drawAxis(frame, camera_matrix, dist_coeffs, rvec, tvec, 0.1)

                # 将位姿转换为控制指令，例如距离（dz_m）、左右偏移量（dx_m）和高度差（dy_m）
                dz_m = tvec[2]  # 前后距离
                dx_m = tvec[0]  # 左右偏移
                dy_m = -tvec[1]  # 高度偏移

                print("dectct target!!!")

                # print(f"Translation vector: {tvec}")
                # print(f"Rotation vector: {rvec}")
                
                # ArUco码的中心点 (计算其相对于图像中心的偏移)
                corner_points = corners[i][0]
                x1, y1 = corner_points[0]
                x2, y2 = corner_points[2]
                center_x = (x1 + x2) / 2
                center_y = (y1 + y2) / 2

                # 计算相对于图像中心的偏移
                dx_pixel = center_x - cx  # 水平偏移量（像素）
                dy_pixel = center_y - cy  # 垂直偏移量（像素）

                # 根据焦距计算偏航角 (yaw)（左右偏移量转换成弧度）
                d_yaw = np.arctan(dx_pixel / f_x)  # 水平偏移转为弧度

                # 假设我们将无人机的目标距离设定为1.5米
                dx_1 = dz_m - 1.5  # 距离与目标距离之差
                dy_1 = dx_m
                d_alt_1 = dy_m
                #d_yaw = np.arctan(dx_m / f_x)  # 获取yaw角

                dl.set_pose(kp_x * dx_1, kp_y * dy_1, kp_alt * d_alt_1, kp_yaw * d_yaw)

                label = f'dx: {dx_m:.2f} m, dy: {dy_m:.2f} m, dz: {dz_m:.2f} m, d_yaw:{d_yaw:.2f} rad, center_x:{center_x:.2f}, center_y:{center_y:.2f}'
                cv2.putText(frame, label, (10, 30 + i * 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        else:
            print("No ArUco marker detected.")

        cv2.imshow('ArUco Code Detection', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cv2.destroyAllWindows()
    dl.socket_tcp.close()
    data_thread.join()

if __name__ == "__main__":
    qr_code_detection()
