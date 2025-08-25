# import cv2
# import matplotlib.pyplot as plt
# from matplotlib.animation import FuncAnimation
# import time

# def open_camera_and_display():
#     cap = cv2.VideoCapture(0)
#     if not cap.isOpened():
#         print("无法打开摄像头")
#         return

#     cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
#     cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

#     # 创建matplotlib窗口
#     plt.ion()  # 开启交互模式
#     fig, ax = plt.subplots()
#     img = ax.imshow(cv2.cvtColor(cv2.imread("test.jpg"), cv2.COLOR_BGR2RGB))  # 初始化画面

#     print("摄像头已打开，按 Ctrl+C 退出...")
#     try:
#         while True:
#             ret, frame = cap.read()
#             if not ret:
#                 print("无法获取画面")
#                 break
#             # 转换BGR为RGB（matplotlib默认RGB格式）
#             frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
#             img.set_data(frame_rgb)
#             plt.draw()
#             plt.pause(0.01)  # 刷新间隔
#             time.sleep(1/30)  # 控制帧率
#     except KeyboardInterrupt:
#         print("用户退出")
#     finally:
#         cap.release()
#         plt.close()
#         print("摄像头已关闭")

# if __name__ == "__main__":
#     open_camera_and_display()


# import cv2
# import matplotlib.pyplot as plt
# from matplotlib.animation import FuncAnimation
# import time

# def open_camera_and_display():
#     cap = cv2.VideoCapture(0)
#     if not cap.isOpened():
#         print("无法打开摄像头")
#         return

#     cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
#     cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

#     # 创建matplotlib窗口（不依赖测试图片）
#     plt.ion()  # 开启交互模式
#     fig, ax = plt.subplots()
    
#     # 先读取一帧摄像头画面作为初始化画面
#     ret, frame = cap.read()
#     if not ret:
#         print("无法获取摄像头画面，初始化失败")
#         cap.release()
#         return
#     frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
#     img = ax.imshow(frame_rgb)  # 用摄像头帧初始化

#     print("摄像头已打开，按 Ctrl+C 退出...")
#     try:
#         while True:
#             ret, frame = cap.read()
#             if not ret:
#                 print("无法获取画面")
#                 break
#             # 转换BGR为RGB（matplotlib默认RGB格式）
#             frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
#             img.set_data(frame_rgb)
#             plt.draw()
#             plt.pause(0.01)  # 刷新间隔
#             time.sleep(1/30)  # 控制帧率
#     except KeyboardInterrupt:
#         print("用户退出")
#     finally:
#         cap.release()
#         plt.close()
#         print("摄像头已关闭")

# if __name__ == "__main__":
#     open_camera_and_display()


import socket
import cv2
import struct
import time

# 配置参数
HOST = '0.0.0.0'  # 监听所有网络接口
PORT = 8080       # 与ESP32代码相同的端口
FRAME_WIDTH = 320
FRAME_HEIGHT = 240
JPEG_QUALITY = 80  # JPEG压缩质量

def main():
    # 初始化摄像头
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    
    if not cap.isOpened():
        print("无法打开摄像头")
        return

    # 创建TCP服务器
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
        server_socket.bind((HOST, PORT))
        server_socket.listen(1)  # 只允许一个客户端连接
        print(f"TCP服务器启动，监听 {HOST}:{PORT}")

        while True:
            print("等待客户端连接...")
            client_socket, client_addr = server_socket.accept()
            with client_socket:
                print(f"客户端已连接: {client_addr}")
                try:
                    while True:
                        # 获取摄像头帧
                        ret, frame = cap.read()
                        if not ret:
                            print("无法获取帧数据")
                            break

                        rotated_frame = cv2.rotate(frame, cv2.ROTATE_180)

                        # 编码旋转后的图像
                        result, img_encoded = cv2.imencode(
                                                '.jpg', rotated_frame,  # 使用旋转后的帧
                                                [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
                                            )
                        if not result:
                            print("帧编码失败")
                            continue

                        # 获取JPEG数据长度
                        frame_len = len(img_encoded)

                        # 发送帧长度（4字节，大端序，与ESP32一致）
                        client_socket.sendall(struct.pack('>I', frame_len))

                        # 发送帧数据
                        client_socket.sendall(img_encoded.tobytes())

                        # 控制帧率（约10FPS）
                        time.sleep(0.1)

                except ConnectionResetError:
                    print("客户端强制断开连接")
                except Exception as e:
                    print(f"传输错误: {e}")
                finally:
                    print("客户端断开连接")

    # 释放资源
    cap.release()

if __name__ == "__main__":
    main()