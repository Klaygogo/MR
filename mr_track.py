import cv2
import numpy as np
import socket
import struct
import time
import threading
from collections import deque
import sys
from LOBOROBOT import LOBOROBOT  # 载入机器人库
import RPi.GPIO as GPIO

# 配置参数
class Config:
    # 视频参数
    CAMERA_WIDTH = 320
    CAMERA_HEIGHT = 240
    JPEG_QUALITY = 75
    
    # 颜色与形状参数
    HUE_LOW = 0
    HUE_HIGH = 179
    SAT_LOW = 0
    SAT_HIGH = 60
    VAL_LOW = 80
    VAL_HIGH = 255
    MIN_AREA = 2000
    MIN_BOX_AREA = 2000
    MIN_WIDTH = 15
    MIN_HEIGHT = 20
    MAX_VERTICES = 8
    MIN_VERTICES = 4
    ASPECT_RATIO_MIN = 0.3
    ASPECT_RATIO_MAX = 3.0
    SOLIDITY_MIN = 0.6
    
    # 防闪烁与稳定性参数
    KEEP_BOX_TIME = 0.5
    STABLE_DETECTION_COUNT = 2  
    
    # TCP参数
    TCP_HOST = '0.0.0.0'
    TCP_PORT = 8080
    TCP_RECONNECT_DELAY = 2
    
    # 舵机参数
    BASE_SERVO_ID = 10
    TOP_SERVO_ID = 9
    BASE_MIN_ANGLE = 30
    BASE_MAX_ANGLE = 150
    TOP_MIN_ANGLE = -5
    TOP_MAX_ANGLE = 50
    INIT_BASE_ANGLE = 75
    INIT_TOP_ANGLE = -3

    # 新增：摄像头中心区域容差（像素）
    CENTER_TOLERANCE_X = 20
    CENTER_TOLERANCE_Y = 15

    # 控制参数
    KP = 0.15
    KI = 0.01
    KD = 0.02
    INTEGRAL_LIMIT = 30
    SMOOTH_WINDOW = 5
    DAMPING_FACTOR = 0.2

    BASE_DIR = +1
    TOP_DIR = +1


# 全局变量
exit_event = threading.Event()
frame_queue = deque(maxlen=5)
queue_lock = threading.Lock()
last_valid_box = None
last_detection_time = 0.0
current_base_angle = Config.INIT_BASE_ANGLE
current_top_angle = Config.INIT_TOP_ANGLE
servo_lock = threading.Lock()

# PID相关变量
integral_x = 0
integral_y = 0
last_diff_x = 0
last_diff_y = 0
last_adjust_time = 0.0
stable_detection_counter = 0

# 平滑队列，初始化避免 NaN
base_history = deque([Config.INIT_BASE_ANGLE], maxlen=Config.SMOOTH_WINDOW)
top_history = deque([Config.INIT_TOP_ANGLE], maxlen=Config.SMOOTH_WINDOW)

def is_valid_cylinder(contour):
    """判断轮廓是否为符合条件的柱体"""
    epsilon_smooth = 0.01 * cv2.arcLength(contour, True)
    contour = cv2.approxPolyDP(contour, epsilon_smooth, True)
    
    contour_area = cv2.contourArea(contour)
    if contour_area < Config.MIN_AREA:
        return False, None
    
    x, y, w, h = cv2.boundingRect(contour)
    if w < Config.MIN_WIDTH or h < Config.MIN_HEIGHT:
        return False, None
    
    hull = cv2.convexHull(contour)
    hull_area = cv2.contourArea(hull)
    solidity = contour_area / hull_area if hull_area != 0 else 0
    if solidity < Config.SOLIDITY_MIN:
        return False, None
    
    return True, (x, y, w, h)

def adjust_servos(x, y, w, h, clbrobot):
    """舵机调整函数，允许物体在中心区域内不调整"""
    global current_base_angle, current_top_angle
    global integral_x, integral_y, last_diff_x, last_diff_y
    global last_adjust_time
    
    target_center_x = x + w // 2
    target_center_y = y + h // 2
    frame_center_x = Config.CAMERA_WIDTH // 2
    frame_center_y = Config.CAMERA_HEIGHT // 2
    
    # 判断是否在容差区域
    if (abs(target_center_x - frame_center_x) <= Config.CENTER_TOLERANCE_X and
        abs(target_center_y - frame_center_y) <= Config.CENTER_TOLERANCE_Y):
        return  # 不调整，认为已对准
    
    # 偏差
    diff_x = target_center_x - frame_center_x
    diff_y = target_center_y - frame_center_y
    
    # PID 水平方向
    p_x = Config.KP * diff_x
    integral_x += diff_x * 0.5
    integral_x = np.clip(integral_x, -Config.INTEGRAL_LIMIT, Config.INTEGRAL_LIMIT)
    i_x = Config.KI * integral_x
    d_x = Config.KD * (diff_x - last_diff_x)
    last_diff_x = diff_x
    damping_x = -Config.DAMPING_FACTOR * (current_base_angle - np.mean(base_history))
    delta_base = Config.BASE_DIR * (p_x + i_x + d_x + damping_x)
    delta_base = np.clip(delta_base, -3, 3)

    # PID 垂直方向
    p_y = Config.KP * diff_y
    integral_y += diff_y * 0.5
    integral_y = np.clip(integral_y, -Config.INTEGRAL_LIMIT, Config.INTEGRAL_LIMIT)
    i_y = Config.KI * integral_y
    d_y = Config.KD * (diff_y - last_diff_y)
    last_diff_y = diff_y
    damping_y = -Config.DAMPING_FACTOR * (current_top_angle - np.mean(top_history))
    delta_top = Config.TOP_DIR * (p_y + i_y + d_y + damping_y)
    delta_top = np.clip(delta_top, -3, 3)

    # 新角度
    new_base_angle = current_base_angle + delta_base
    new_top_angle = current_top_angle + delta_top
    new_base_angle = int(np.clip(new_base_angle, Config.BASE_MIN_ANGLE, Config.BASE_MAX_ANGLE))
    new_top_angle = int(np.clip(new_top_angle, Config.TOP_MIN_ANGLE, Config.TOP_MAX_ANGLE))

    # 平滑
    base_history.append(new_base_angle)
    top_history.append(new_top_angle)
    smoothed_base = int(np.mean(base_history))
    smoothed_top = int(np.mean(top_history))

    if np.isnan(smoothed_base) or np.isnan(smoothed_top):
        return  # 防止 NaN

    with servo_lock:
        if smoothed_base != current_base_angle:
            clbrobot.set_servo_angle(Config.BASE_SERVO_ID, smoothed_base)
            current_base_angle = smoothed_base
        if smoothed_top != current_top_angle:
            clbrobot.set_servo_angle(Config.TOP_SERVO_ID, smoothed_top)
            current_top_angle = smoothed_top

def draw_tracking_box(result, x, y, w, h):
    cv2.rectangle(result, (x, y), (x+w, y+h), (255, 0, 0), 2)
    center_x, center_y = x + w // 2, y + h // 2
    cv2.circle(result, (center_x, center_y), 5, (0, 255, 0), -1)
    cv2.circle(result, (Config.CAMERA_WIDTH//2, Config.CAMERA_HEIGHT//2), 3, (0, 0, 255), -1)

def process_frame(frame, clbrobot):
    global last_valid_box, last_detection_time
    current_time = time.time()
    result = frame.copy()
    detected = False
    
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, 
                      (Config.HUE_LOW, Config.SAT_LOW, Config.VAL_LOW),
                      (Config.HUE_HIGH, Config.SAT_HIGH, Config.VAL_HIGH))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = sorted(contours, key=cv2.contourArea, reverse=True)
    
    for cnt in contours:
        is_valid, info = is_valid_cylinder(cnt)
        if is_valid:
            x, y, w, h = info
            last_valid_box = info
            last_detection_time = current_time
            detected = True
            
            draw_tracking_box(result, x, y, w, h)
            adjust_servos(x, y, w, h, clbrobot)
            break
    
    if not detected:
        if last_valid_box is not None and current_time - last_detection_time <= Config.KEEP_BOX_TIME:
            x, y, w, h = last_valid_box
            draw_tracking_box(result, x, y, w, h)
        else:
            last_valid_box = None
    
    return result

def video_processing_thread(clbrobot):
    cam = cv2.VideoCapture(0, cv2.CAP_V4L2)
    if not cam.isOpened():
        cam = cv2.VideoCapture(0)
    if not cam.isOpened():
        print("无法打开摄像头！")
        exit_event.set()
        return
    
    cam.set(3, Config.CAMERA_WIDTH)
    cam.set(4, Config.CAMERA_HEIGHT)
    print(f"视频处理线程启动：{Config.CAMERA_WIDTH}x{Config.CAMERA_HEIGHT}")
    
    try:
        while not exit_event.is_set():
            ret, frame = cam.read()
            if not ret:
                time.sleep(0.02)
                continue
            frame = cv2.flip(frame, 0)
            processed_frame = process_frame(frame, clbrobot)
            with queue_lock:
                if len(frame_queue) >= frame_queue.maxlen:
                    frame_queue.popleft()
                frame_queue.append(processed_frame)
            time.sleep(0.02)
    finally:
        cam.release()
        print("视频处理线程结束")

def tcp_server_thread():
    print(f"TCP服务线程启动，监听 {Config.TCP_HOST}:{Config.TCP_PORT}")
    while not exit_event.is_set():
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
                server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                server_socket.bind((Config.TCP_HOST, Config.TCP_PORT))
                server_socket.listen(1)
                server_socket.settimeout(1.0)
            
                while not exit_event.is_set():
                    try:
                        client_socket, addr = server_socket.accept()
                        print(f"客户端已连接：{addr}")
                        with client_socket:
                            client_socket.settimeout(5.0)
                            while not exit_event.is_set():
                                with queue_lock:
                                    if frame_queue:
                                        frame = frame_queue[-1]
                                    else:
                                        time.sleep(0.05)
                                        continue
                                ret, buf = cv2.imencode(
                                    '.jpg', frame, 
                                    [cv2.IMWRITE_JPEG_QUALITY, Config.JPEG_QUALITY]
                                )
                                if ret:
                                    data = buf.tobytes()
                                    try:
                                        client_socket.sendall(struct.pack(">I", len(data)))
                                        client_socket.sendall(data)
                                    except (ConnectionResetError, BrokenPipeError):
                                        print(f"客户端 {addr} 断开连接")
                                        break
                                time.sleep(0.05)
                    except socket.timeout:
                        continue
                    except Exception as e:
                        print(f"TCP通信错误：{e}")
                        break
        except Exception as e:
            print(f"TCP服务错误：{e}")
        if not exit_event.is_set():
            time.sleep(Config.TCP_RECONNECT_DELAY)
    print("TCP服务线程结束")

def main():
    threads = []
    clbrobot = None
    try:
        clbrobot = LOBOROBOT()
        print("初始化舵机到初始位置...")
        clbrobot.set_servo_angle(Config.BASE_SERVO_ID, int(Config.INIT_BASE_ANGLE))
        clbrobot.set_servo_angle(Config.TOP_SERVO_ID, int(Config.INIT_TOP_ANGLE))
        time.sleep(1)
        
        threads = [
            threading.Thread(target=video_processing_thread, args=(clbrobot,), name="VideoProcessing"),
            threading.Thread(target=tcp_server_thread, name="TcpServer")
        ]
        for t in threads:
            t.daemon = True
            t.start()
        
        print("追踪系统启动，按Ctrl+C退出")
        while not exit_event.is_set():
            time.sleep(1)
    except KeyboardInterrupt:
        print("\n用户中断程序")
    except Exception as e:
        print(f"发生错误: {e}")
    finally:
        exit_event.set()
        for t in threads:
            if t.is_alive():
                t.join()
        try:
            if clbrobot is not None:
                clbrobot.set_servo_angle(Config.BASE_SERVO_ID, int(Config.INIT_BASE_ANGLE))
                clbrobot.set_servo_angle(Config.TOP_SERVO_ID, int(Config.INIT_TOP_ANGLE))
                time.sleep(1)
        except Exception:
            pass
        print("所有线程已结束")

if __name__ == "__main__":
    main()

