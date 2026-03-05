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
    battery_signal = pyqtSignal(float)

    def __init__(self):
        super().__init__()
        rclpy.init()
        self.node = Node('mower_control_gui')
        self.publisher = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.node.create_subscription(
            BatteryState, '/battery_state', self.battery_callback, 10)

    def battery_callback(self, msg):
        self.battery_signal.emit(msg.percentage)

    def run(self):
        rclpy.spin(self.node)

    def send_cmd(self, linear_x, angular_z):
        # 建立並發布 Twist 訊息
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.publisher.publish(msg)

# --- 主 UI 介面 ---
class MowerGUI(QWidget):
    def __init__(self):
        super().__init__()
        # 💡 初始化當前速度狀態，讓定時器讀取
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.speed_multiplier = 0.5 

        self.initUI()

        # 啟動 ROS 執行緒
        self.ros_thread = ROS2Thread()
        self.ros_thread.battery_signal.connect(self.update_battery)
        self.ros_thread.start()

        # 💡 關鍵：建立一個心跳定時器 (20Hz)
        # 確保即便你按著不放，GUI 也會自動「連發」指令，防止控制器超時煞車
        self.timer = QTimer()
        self.timer.timeout.connect(self.publish_loop)
        self.timer.start(50) # 每 50 毫秒發送一次

    def initUI(self):
        self.setWindowTitle('XLK GCVxe200 控制台') 
        self.setGeometry(100, 100, 600, 400)
        self.setStyleSheet("background-color: #2c3e50; color: white;") 

        main_layout = QVBoxLayout()
        status_layout = QHBoxLayout()
        control_layout = QGridLayout()

        self.lbl_status = QLabel('連線狀態: 已連線')
        self.lbl_battery = QLabel('電池電量: --%')
        status_layout.addWidget(self.lbl_status)
        status_layout.addStretch()
        status_layout.addWidget(self.lbl_battery)

        self.lbl_speed = QLabel('速度設定 (0.5 m/s)')
        self.slider_speed = QSlider(Qt.Horizontal)
        self.slider_speed.setMinimum(0)
        self.slider_speed.setMaximum(20) 
        self.slider_speed.setValue(5)
        self.slider_speed.valueChanged.connect(self.change_speed)

        btn_forward = QPushButton('前進')
        btn_back = QPushButton('後退')
        btn_left = QPushButton('左轉')
        btn_right = QPushButton('右轉')
        btn_stop = QPushButton('停止')
        
        btn_estop = QPushButton('EMERGENCY STOP')
        btn_estop.setStyleSheet("background-color: #e74c3c; font-weight: bold; height: 60px;")
        btn_estop.clicked.connect(self.emergency_stop)

        control_layout.addWidget(btn_forward, 0, 1)
        control_layout.addWidget(btn_left, 1, 0)
        control_layout.addWidget(btn_stop, 1, 1)
        control_layout.addWidget(btn_right, 1, 2)
        control_layout.addWidget(btn_back, 2, 1)

        # 💡 修改點：按下去時只更新「目標速度」，發送交給 timer 處理
        btn_forward.pressed.connect(self.set_forward)
        btn_back.pressed.connect(self.set_back)
        btn_left.pressed.connect(self.set_left)
        btn_right.pressed.connect(self.set_right)
        
        # 放開時將目標速度歸零
        btn_forward.released.connect(self.reset_speed)
        btn_back.released.connect(self.reset_speed)
        btn_left.released.connect(self.reset_speed)
        btn_right.released.connect(self.reset_speed)
        btn_stop.clicked.connect(self.reset_speed)

        main_layout.addLayout(status_layout)
        main_layout.addWidget(self.lbl_speed)
        main_layout.addWidget(self.slider_speed)
        main_layout.addLayout(control_layout)
        main_layout.addWidget(btn_estop)
        self.setLayout(main_layout)

    # --- 💡 新增的控制邏輯 ---
    def set_forward(self): self.current_linear = self.speed_multiplier
    def set_back(self):    self.current_linear = -self.speed_multiplier
    def set_left(self):    self.current_linear = 0.2;self.current_angular = 1.0
    def set_right(self):   self.current_linear = 0.2;self.current_angular = -1.0
    def reset_speed(self):
        self.current_linear = 0.0
        self.current_angular = 0.0

    def publish_loop(self):
        # 由定時器週期性呼叫，實現「持續連發」
        self.ros_thread.send_cmd(self.current_linear, self.current_angular)

    def change_speed(self, value):
        self.speed_multiplier = value / 10.0
        self.lbl_speed.setText(f'速度設定 ({self.speed_multiplier} m/s)')

    def update_battery(self, value):
        self.lbl_battery.setText(f'電池電量: {int(value*100)}%')

    def emergency_stop(self):
        self.slider_speed.setValue(0)
        self.reset_speed()
        self.ros_thread.send_cmd(0.0, 0.0)
        print("!!! EMERGENCY STOP ACTIVATED !!!")

if __name__ == '__main__':
    app = QApplication(sys.argv)
    ex = MowerGUI()
    ex.show()
    sys.exit(app.exec_())