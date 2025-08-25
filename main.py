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
    TCP_PORT_VEDIO = 8080
    TCP_PORT_MOVE = 8081
    TCP_PORT_SERVO = 8082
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

exit_event = threading.Event()
frame_queue = deque(maxlen=5)
queue_lock = threading.Lock()
send_queue = deque(maxlen=5)
clbrobot = None
clbrobot = LOBOROBOT()


# 指令与机器人动作的映射关系
COMMAND_MAPPING = {
    '1': 't_up',
    '2': 't_down',
    '0': 't_stop',
    '3': 'turnLeft',
    '4': 'turnRight',
    '5': 'moveLeft',
    '6': 'moveRight',
    '7': 'forward_Left',
    '8': 'backward_Right',
    '9': 'forward_Right',
    '10': 'backward_Left'
}

def execute_command(robot, command):
    """解析指令并执行相应的机器人动作"""
    try:
        # 指令格式: 动作,速度,时间 (例如: up,30,2)
        parts = command.strip().split(',')
        if len(parts) < 1:
            return False
        
        action = parts[0]
        speed = int(parts[1]) if len(parts) > 1 else 30
        duration = float(parts[2]) if len(parts) > 2 else 0
        
        # 检查指令是否存在
        if action not in COMMAND_MAPPING:
            print(f"未知指令: {action}")
            return False
        
        # 获取并调用对应的机器人方法
        method_name = COMMAND_MAPPING[action]
        if hasattr(robot, method_name):
            method = getattr(robot, method_name)
            # 调用方法，停止指令只有一个参数
            if action == '0':
                method(duration)
            else:
                method(speed, duration)
            return True
        return False
    except Exception as e:
        print(f"执行指令出错: {e}")
        return False

def tcp_car_control_thread():
    """小车控制TCP线程"""
    print(f"小车控制线程启动，监听 {Config.TCP_HOST}:{Config.TCP_PORT_MOVE}")
    try:
        
        while not exit_event.is_set():
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
                    server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    server_socket.bind((Config.TCP_HOST, Config.TCP_PORT_MOVE))
                    server_socket.listen(1)
                    server_socket.settimeout(1.0)  # 设置超时，便于检查退出事件
                    
                    while not exit_event.is_set():
                        try:
                            client_socket, addr = server_socket.accept()
                            print(f"小车控制客户端已连接: {addr}")
                            
                            with client_socket:
                                client_socket.settimeout(5.0)
                                while not exit_event.is_set():
                                    # 接收客户端发送的指令
                                    data = client_socket.recv(1024)
                                    if not data:
                                        print(f"客户端 {addr} 断开连接")
                                        break
                                        
                                    # 解析并执行指令
                                    command = data.decode('utf-8')
                                    print(f"收到控制指令: {command}")
                                    success = execute_command(clbrobot, command)
                                    
                                    # 发送执行结果反馈
                                    response = "OK" if success else "ERROR"
                                    client_socket.sendall(response.encode('utf-8'))
                                    
                        except socket.timeout:
                            continue  # 超时继续等待连接
                        except Exception as e:
                            print(f"小车控制通信错误: {e}")
                            break
                            
            except Exception as e:
                print(f"小车控制服务错误: {e}")
            
            # 服务出错后重试前等待一段时间
            if not exit_event.is_set():
                time.sleep(Config.TCP_RECONNECT_DELAY)
                
    except KeyboardInterrupt:
        print("小车控制线程接收到中断信号")
    finally:
        # 确保机器人停止并清理资源
        if clbrobot:
            clbrobot.t_stop(0)
        GPIO.cleanup()
        print("小车控制线程结束")

def tcp_servo_control_thread():
    """舵机控制TCP线程"""
    print(f"舵机控制线程启动，监听 {Config.TCP_HOST}:{Config.TCP_PORT_SERVO}")
    try:
        while not exit_event.is_set():
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
                    server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    server_socket.bind((Config.TCP_HOST, Config.TCP_PORT_SERVO))
                    server_socket.listen(1)
                    server_socket.settimeout(1.0)  # 设置超时，便于检查退出事件
                    
                    while not exit_event.is_set():
                        try:
                            client_socket, addr = server_socket.accept()
                            print(f"舵机控制客户端已连接: {addr}")
                            
                            with client_socket:
                                client_socket.settimeout(5.0)
                                while not exit_event.is_set():
                                    # 接收客户端发送的指令
                                    data = client_socket.recv(1024)
                                    if not data:
                                        print(f"客户端 {addr} 断开连接")
                                        break
                                        
                                    # 解析并执行指令
                                    command = data.decode('utf-8')
                                    print(f"收到控制指令: {command}")
                                    parts = command.split()
                                    if len(parts) != 2:
                                        print("输入格式错误，请使用: 舵机编号 角度")
                                        continue
                                        
                                    try:
                                        servo_id = int(parts[0])
                                        angle = int(parts[1])
                                        
                                        # 控制舵机
                                        if clbrobot.set_servo_angle(servo_id, angle):
                                            time.sleep(0.2)  # 等待舵机移动到位
                                    # 发送执行结果反馈
                                    response = "OK" if success else "ERROR"
                                    client_socket.sendall(response.encode('utf-8'))
                                    
                        except socket.timeout:
                            continue  # 超时继续等待连接
                        except Exception as e:
                            print(f"舵机通信错误: {e}")
                            break
                            
            except Exception as e:
                print(f"舵机控制服务错误: {e}")
            
            # 服务出错后重试前等待一段时间
            if not exit_event.is_set():
                time.sleep(Config.TCP_RECONNECT_DELAY)
                
    except KeyboardInterrupt:
        print("小车控制线程接收到中断信号")
    finally:
        # 确保机器人停止并清理资源
        if clbrobot:
            clbrobot.set_servo_angle(10, 75)  # 底座舵机
            clbrobot.set_servo_angle(9, -3)  # 顶部舵机
        GPIO.cleanup()
        print("小车控制线程结束")

def video_processing_thread():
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
            #processed_frame = process_frame(frame, clbrobot)
            with queue_lock:
                if len(frame_queue) >= frame_queue.maxlen:
                    frame_queue.popleft()
                frame_queue.append(frame)
                send_queue.append(frame)
            time.sleep(0.02)
    finally:
        cam.release()
        print("视频处理线程结束")

def tcp_server_thread():
    print(f"TCP服务线程启动，监听 {Config.TCP_HOST}:{Config.TCP_PORT_VEDIO}")
    while not exit_event.is_set():
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
                server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                server_socket.bind((Config.TCP_HOST, Config.TCP_PORT_VEDIO))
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
                                    if send_queue:
                                        frame = send_queue[-1]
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
            threading.Thread(target=video_processing_thread, name="VideoProcessing"),
            threading.Thread(target=tcp_server_thread, name="TcpVedio"),
            threading.Thread(target=tcp_car_control_thread, name="TcpMove")
        ]
        for t in threads:
            t.daemon = True
            t.start()
        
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