#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState
from PyQt5.QtWidgets import (QApplication, QWidget, QPushButton, QVBoxLayout, 
                             QHBoxLayout, QLabel, QSlider, QGridLayout)
from PyQt5.QtCore import Qt, QTimer, QThread, pyqtSignal
from PyQt5.QtGui import QFont

# --- ROS 2 背景處理執行緒 ---
class ROS2Thread(QThread):
    # 定義信號，用於將 ROS 資料傳回 GUI
    battery_signal = pyqtSignal(float)

    def __init__(self):
        super().__init__()
        # 初始化 ROS 2 節點
        rclpy.init()
        self.node = Node('mower_control_gui')
        # 建立速度發佈者，控制 robot_try 動作
        self.publisher = self.node.create_publisher(Twist, '/cmd_vel', 10)
        # 訂閱電池狀態 (假設機器人有發佈此主題)
        self.subscription = self.node.create_subscription(
            BatteryState, '/battery_state', self.battery_callback, 10)

    def battery_callback(self, msg):
        # 接收到電池資訊後，透過信號傳送給介面
        self.battery_signal.emit(msg.percentage)

    def run(self):
        # 開始 ROS 事件迴圈
        rclpy.spin(self.node)

    def send_cmd(self, linear_x, angular_z):
        # 發送速度指令給機器人
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.publisher.publish(msg)

# --- 主 UI 介面 ---
class MowerGUI(QWidget):
    def __init__(self):
        super().__init__()
        self.initUI()
        self.speed_multiplier = 0.5 # 預設速度倍率

        # 啟動 ROS 執行緒
        self.ros_thread = ROS2Thread()
        self.ros_thread.battery_signal.connect(self.update_battery)
        self.ros_thread.start()

    def initUI(self):
        # 設定視窗基本參數
        self.setWindowTitle('割草機控制台') 
        self.setGeometry(100, 100, 600, 400)
        self.setStyleSheet("background-color: #2c3e50; color: white;") 

        # --- 佈局設定 ---
        main_layout = QVBoxLayout()
        status_layout = QHBoxLayout()
        control_layout = QGridLayout()

        # 1. 狀態欄
        self.lbl_status = QLabel('連線狀態: 已連線')
        self.lbl_battery = QLabel('電池電量: --%')
        self.lbl_battery.setFont(QFont('Arial', 12, QFont.Bold))
        status_layout.addWidget(self.lbl_status)
        status_layout.addStretch()
        status_layout.addWidget(self.lbl_battery)

        # 2. 速度控制滑桿
        self.lbl_speed = QLabel('速度設定 (0.5 m/s)')
        self.slider_speed = QSlider(Qt.Horizontal)
        self.slider_speed.setMinimum(0)
        self.slider_speed.setMaximum(20) # 代表 0.0 ~ 2.0 m/s
        self.slider_speed.setValue(5)
        self.slider_speed.valueChanged.connect(self.change_speed)

        # 3. 方向按鈕
        btn_forward = QPushButton('前進')
        btn_back = QPushButton('後退')
        btn_left = QPushButton('左轉')
        btn_right = QPushButton('右轉')
        btn_stop = QPushButton('停止')
        
        # 4. 緊急停止按鈕 (紅色)
        btn_estop = QPushButton('EMERGENCY STOP')
        btn_estop.setStyleSheet("background-color: #e74c3c; font-weight: bold; height: 60px;")
        btn_estop.clicked.connect(self.emergency_stop)

        # 將按鈕放入網格佈局
        control_layout.addWidget(btn_forward, 0, 1)
        control_layout.addWidget(btn_left, 1, 0)
        control_layout.addWidget(btn_stop, 1, 1)
        control_layout.addWidget(btn_right, 1, 2)
        control_layout.addWidget(btn_back, 2, 1)

        # 按鈕事件連接
        btn_forward.pressed.connect(lambda: self.ros_thread.send_cmd(self.speed_multiplier, 0.0))
        btn_back.pressed.connect(lambda: self.ros_thread.send_cmd(-self.speed_multiplier, 0.0))
        btn_left.pressed.connect(lambda: self.ros_thread.send_cmd(0.0, 1.0))
        btn_right.pressed.connect(lambda: self.ros_thread.send_cmd(0.0, -1.0))
        btn_forward.released.connect(self.stop_robot)
        btn_back.released.connect(self.stop_robot)
        btn_left.released.connect(self.stop_robot)
        btn_right.released.connect(self.stop_robot)
        btn_stop.clicked.connect(self.stop_robot)

        # 組合所有佈局
        main_layout.addLayout(status_layout)
        main_layout.addWidget(self.lbl_speed)
        main_layout.addWidget(self.slider_speed)
        main_layout.addLayout(control_layout)
        main_layout.addWidget(btn_estop)

        self.setLayout(main_layout)

    def change_speed(self, value):
        # 更新速度倍率
        self.speed_multiplier = value / 10.0
        self.lbl_speed.setText(f'速度設定 ({self.speed_multiplier} m/s)')

    def update_battery(self, value):
        # 更新介面上的電池百分比
        self.lbl_battery.setText(f'電池電量: {int(value*100)}%')

    def stop_robot(self):
        # 發送全零指令停止機器人
        self.ros_thread.send_cmd(0.0, 0.0)

    def emergency_stop(self):
        # 緊急停止：立即發送停止指令並鎖定速度
        self.slider_speed.setValue(0)
        self.stop_robot()
        print("!!! EMERGENCY STOP ACTIVATED !!!")

if __name__ == '__main__':
    app = QApplication(sys.argv)
    ex = MowerGUI()
    ex.show()
    sys.exit(app.exec_())