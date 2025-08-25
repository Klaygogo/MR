import time
import sys
from LOBOROBOT import LOBOROBOT  # 载入机器人库
import  RPi.GPIO as GPIO
import os

def main():
    # 初始化机器人
    try:
        clbrobot = LOBOROBOT()
        servo_min = 150  # Min pulse length out of 4096
        servo_max = 600  # Max pulse length out of 4096
        # 初始位置设置
        print("设置舵机到初始位置...")
        clbrobot.set_servo_angle(10, 75)  # 底座舵机
        clbrobot.set_servo_angle(9, -3)  # 顶部舵机
        time.sleep(1)
        
        print("\n舵机控制终端 - 输入 'q' 退出")
        print("使用格式: 舵机编号 角度 (例如: 10 45 控制底座舵机到45度)")
        
        while True:
            # 获取用户输入
            user_input = input("> ").strip()
            
            # 退出条件
            if user_input.lower() == 'q':
                print("退出程序...")
                break
                
            # 解析输入
            parts = user_input.split()
            if len(parts) != 2:
                print("输入格式错误，请使用: 舵机编号 角度")
                continue
                
            try:
                servo_id = int(parts[0])
                angle = int(parts[1])
                
                # 控制舵机
                if clbrobot.set_servo_angle(servo_id, angle):
                    time.sleep(0.5)  # 等待舵机移动到位
                    
            except ValueError:
                print("错误：舵机编号和角度必须是整数")
                
    except Exception as e:
        print(f"发生错误: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()
