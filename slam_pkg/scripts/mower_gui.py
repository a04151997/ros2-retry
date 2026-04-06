#!/usr/bin/env python3
"""
XLK GCVxe200 割草機控制台
- 手動遙控
- SLAM 建圖 / 儲存地圖
- F2C 全覆蓋路徑規劃
- Nav2 導航執行
"""
import sys
import os
import math
import subprocess
import signal
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import BatteryState
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import FollowWaypoints
from nav2_msgs.srv import LoadMap

from PyQt5.QtWidgets import (
    QApplication, QWidget, QPushButton, QVBoxLayout, QHBoxLayout,
    QLabel, QSlider, QGridLayout, QGroupBox, QTextEdit,
    QFileDialog, QTabWidget, QDoubleSpinBox, QCheckBox,
)
from PyQt5.QtCore import Qt, QTimer, QThread, pyqtSignal


# ─────────────────── helpers ───────────────────
def yaw_to_quaternion(yaw):
    """將 yaw 角度轉為四元數 (x, y, z, w)"""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def erode_mask(mask, iterations):
    """簡易 4-鄰域侵蝕（不需 scipy）"""
    result = mask.copy()
    for _ in range(iterations):
        new = np.zeros_like(result)
        new[1:-1, 1:-1] = (
            result[1:-1, 1:-1]
            & result[:-2, 1:-1]
            & result[2:, 1:-1]
            & result[1:-1, :-2]
            & result[1:-1, 2:]
        )
        result = new
    return result


# ─────────────────── ROS2 後台執行緒 ───────────────────
class ROS2Thread(QThread):
    battery_signal = pyqtSignal(float)
    map_signal = pyqtSignal(object)
    log_signal = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        rclpy.init()
        self.node = Node('mower_control_gui')

        # Publishers
        self.pub_cmd = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_path = self.node.create_publisher(Path, '/coverage_path', 10)

        # Subscribers
        self.node.create_subscription(
            BatteryState, '/battery_state', self._cb_battery, 10)
        self.node.create_subscription(
            OccupancyGrid, '/map', self._cb_map, 10)

        # Nav2 FollowWaypoints action client
        self.follow_wp_client = ActionClient(
            self.node, FollowWaypoints, 'follow_waypoints')

        # Nav2 LoadMap service client (use existing map_server)
        self.load_map_client = self.node.create_client(
            LoadMap, '/map_server/load_map')

        self.current_map = None
        self.navigating = False

    # --- callbacks ---
    def _cb_battery(self, msg):
        self.battery_signal.emit(msg.percentage)

    def _cb_map(self, msg):
        self.current_map = msg
        self.map_signal.emit(msg)

    # --- spin ---
    def run(self):
        rclpy.spin(self.node)

    # --- publish cmd_vel ---
    def send_cmd(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.pub_cmd.publish(msg)

    # ─────────── F2C 覆蓋路徑演算 (boustrophedon) ───────────
    def generate_coverage_path(self, mow_width=0.5):
        """
        基於 boustrophedon (Fields2Cover 概念) 的全覆蓋路徑演算法
        1. 讀取佔據柵格地圖
        2. 侵蝕自由空間（安全邊距）
        3. 生成鋸齒形來回掃描路線
        4. 計算每個航點的朝向
        """
        if self.current_map is None:
            self.log_signal.emit('[覆蓋] 尚未收到地圖，請先建圖或載入地圖')
            return []

        og = self.current_map
        res = og.info.resolution
        w, h = og.info.width, og.info.height
        ox = og.info.origin.position.x
        oy = og.info.origin.position.y

        grid = np.array(og.data, dtype=np.int8).reshape((h, w))
        free = (grid == 0)

        # 侵蝕：保持與障礙物的安全距離
        safe_cells = max(1, int(0.35 / res))  # ~0.35 m 安全邊距
        eroded = erode_mask(free, safe_cells)

        lane_cells = max(1, int(mow_width / res))
        wp_step = max(1, int(0.4 / res))  # 航點間距 ~0.4 m

        waypoints = []
        direction = 1

        for row in range(safe_cells, h - safe_cells, lane_cells):
            cols = range(safe_cells, w - safe_cells) if direction == 1 \
                else range(w - safe_cells - 1, safe_cells - 1, -1)

            lane_pts = []
            for col in cols:
                if eroded[row, col]:
                    lane_pts.append((ox + col * res, oy + row * res))

            if lane_pts:
                sampled = lane_pts[::wp_step]
                if sampled[-1] != lane_pts[-1]:
                    sampled.append(lane_pts[-1])
                waypoints.extend(sampled)
                direction *= -1

        if len(waypoints) < 2:
            self.log_signal.emit('[覆蓋] 可用自由空間太小，無法規劃路徑')
            return []

        # 計算朝向
        poses = []
        for i, (wx, wy) in enumerate(waypoints):
            if i < len(waypoints) - 1:
                dx = waypoints[i + 1][0] - wx
                dy = waypoints[i + 1][1] - wy
                yaw = math.atan2(dy, dx)
            else:
                yaw = poses[-1][2] if poses else 0.0
            poses.append((wx, wy, yaw))

        self.log_signal.emit(f'[覆蓋] 產生 {len(poses)} 個航點')
        return poses

    def publish_coverage_path(self, poses):
        """發佈 nav_msgs/Path 供 RViz 顯示"""
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.node.get_clock().now().to_msg()
        for (wx, wy, yaw) in poses:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            _, _, qz, qw = yaw_to_quaternion(yaw)
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            path.poses.append(ps)
        self.pub_path.publish(path)
        self.log_signal.emit(f'[覆蓋] 路徑已發佈至 /coverage_path ({len(poses)} poses)')

    def execute_coverage(self, poses):
        """透過 Nav2 FollowWaypoints action 執行覆蓋導航"""
        if not self.follow_wp_client.wait_for_server(timeout_sec=5.0):
            self.log_signal.emit('[Nav2] FollowWaypoints server 不可用，請確認 Nav2 已啟動')
            return

        goal = FollowWaypoints.Goal()
        for (wx, wy, yaw) in poses:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = self.node.get_clock().now().to_msg()
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            _, _, qz, qw = yaw_to_quaternion(yaw)
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            goal.poses.append(ps)

        self.log_signal.emit(f'[Nav2] 正在傳送 {len(poses)} 個航點...')
        self.navigating = True
        future = self.follow_wp_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        gh = future.result()
        if not gh.accepted:
            self.log_signal.emit('[Nav2] 目標被拒絕')
            self.navigating = False
            return
        self.log_signal.emit('[Nav2] 目標已接受，開始執行覆蓋導航...')
        self._goal_handle = gh
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        self.navigating = False
        missed = future.result().result.missed_waypoints
        if missed:
            self.log_signal.emit(f'[Nav2] 覆蓋完成，遺漏 {len(missed)} 個航點')
        else:
            self.log_signal.emit('[Nav2] 覆蓋導航全部完成！')


# ─────────────────── PyQt5 主介面 ───────────────────
class MowerGUI(QWidget):
    def __init__(self):
        super().__init__()
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.speed_multiplier = 0.5
        self.slam_process = None
        self.coverage_poses = []

        self._build_ui()

        # ROS2
        self.ros_thread = ROS2Thread()
        self.ros_thread.battery_signal.connect(self._update_battery)
        self.ros_thread.map_signal.connect(self._on_map)
        self.ros_thread.log_signal.connect(self._log)
        self.ros_thread.start()

        # 心跳定時器 20 Hz
        self.timer = QTimer()
        self.timer.timeout.connect(self._publish_loop)
        self.timer.start(50)

    # ───────── UI 構建 ─────────
    def _build_ui(self):
        self.setWindowTitle('XLK GCVxe200 割草機控制台')
        self.setGeometry(80, 80, 820, 720)
        self.setStyleSheet("""
            QWidget{background:#2c3e50;color:white;font-size:13px}
            QPushButton{background:#34495e;border:1px solid #7f8c8d;
                        border-radius:5px;padding:8px;min-height:28px}
            QPushButton:hover{background:#4a6785}
            QPushButton:pressed{background:#2980b9}
            QGroupBox{border:1px solid #7f8c8d;border-radius:5px;
                      margin-top:10px;padding-top:15px}
            QGroupBox::title{subcontrol-origin:margin;left:10px;
                             padding:0 5px;color:#ecf0f1}
            QTextEdit{background:#1a252f;border:1px solid #7f8c8d;
                      color:#2ecc71;font-family:monospace;font-size:12px}
            QSlider::groove:horizontal{background:#34495e;height:6px;border-radius:3px}
            QSlider::handle:horizontal{background:#2980b9;width:16px;
                                        margin:-5px 0;border-radius:8px}
            QTabBar::tab{background:#34495e;padding:8px 18px;margin:2px}
            QTabBar::tab:selected{background:#2980b9}
        """)

        root = QVBoxLayout()

        # --- 狀態列 ---
        hl = QHBoxLayout()
        self.lbl_status = QLabel('已連線')
        self.lbl_map = QLabel('地圖: 未接收')
        self.lbl_bat = QLabel('電池: --%')
        hl.addWidget(self.lbl_status)
        hl.addWidget(self.lbl_map)
        hl.addStretch()
        hl.addWidget(self.lbl_bat)
        root.addLayout(hl)

        tabs = QTabWidget()

        # ========== Tab 1: 手動控制 ==========
        t1 = QWidget()
        vl1 = QVBoxLayout()

        g_speed = QGroupBox('速度')
        sl = QVBoxLayout()
        self.lbl_speed = QLabel('0.5 m/s')
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(1, 20)
        self.slider.setValue(5)
        self.slider.valueChanged.connect(self._change_speed)
        sl.addWidget(self.lbl_speed)
        sl.addWidget(self.slider)
        g_speed.setLayout(sl)
        vl1.addWidget(g_speed)

        g_dir = QGroupBox('方向')
        gl = QGridLayout()
        bf = QPushButton('▲ 前進')
        bb = QPushButton('▼ 後退')
        bl = QPushButton('◄ 左轉')
        br = QPushButton('► 右轉')
        bs = QPushButton('■ 停止')
        bs.setStyleSheet('background:#e67e22;font-weight:bold')
        gl.addWidget(bf, 0, 1)
        gl.addWidget(bl, 1, 0)
        gl.addWidget(bs, 1, 1)
        gl.addWidget(br, 1, 2)
        gl.addWidget(bb, 2, 1)
        bf.pressed.connect(lambda: self._set_vel(1, 0))
        bb.pressed.connect(lambda: self._set_vel(-1, 0))
        bl.pressed.connect(lambda: self._set_vel(0.2, 1.0))
        br.pressed.connect(lambda: self._set_vel(0.2, -1.0))
        for b in (bf, bb, bl, br):
            b.released.connect(self._reset_vel)
        bs.clicked.connect(self._reset_vel)
        g_dir.setLayout(gl)
        vl1.addWidget(g_dir)

        be = QPushButton('EMERGENCY STOP')
        be.setStyleSheet('background:#e74c3c;font-weight:bold;height:50px;font-size:16px')
        be.clicked.connect(self._estop)
        vl1.addWidget(be)
        t1.setLayout(vl1)
        tabs.addTab(t1, '手動控制')

        # ========== Tab 2: SLAM / 地圖 ==========
        t2 = QWidget()
        vl2 = QVBoxLayout()

        g_slam = QGroupBox('SLAM 建圖')
        sl2 = QVBoxLayout()
        self.btn_start_slam = QPushButton('開始 SLAM 建圖')
        self.btn_stop_slam = QPushButton('停止 SLAM')
        self.btn_stop_slam.setEnabled(False)
        self.btn_start_slam.clicked.connect(self._start_slam)
        self.btn_stop_slam.clicked.connect(self._stop_slam)
        sl2.addWidget(self.btn_start_slam)
        sl2.addWidget(self.btn_stop_slam)
        g_slam.setLayout(sl2)
        vl2.addWidget(g_slam)

        g_map = QGroupBox('地圖管理')
        sl3 = QVBoxLayout()
        btn_save = QPushButton('儲存地圖')
        btn_save.clicked.connect(self._save_map)
        btn_load = QPushButton('載入地圖')
        btn_load.clicked.connect(self._load_map)
        sl3.addWidget(btn_save)
        sl3.addWidget(btn_load)
        g_map.setLayout(sl3)
        vl2.addWidget(g_map)

        t2.setLayout(vl2)
        tabs.addTab(t2, 'SLAM / 地圖')

        # ========== Tab 3: F2C 覆蓋路徑 ==========
        t3 = QWidget()
        vl3 = QVBoxLayout()

        g_param = QGroupBox('覆蓋參數')
        pl = QGridLayout()
        pl.addWidget(QLabel('割草寬度 (m):'), 0, 0)
        self.spin_width = QDoubleSpinBox()
        self.spin_width.setRange(0.1, 2.0)
        self.spin_width.setValue(0.5)
        self.spin_width.setSingleStep(0.1)
        pl.addWidget(self.spin_width, 0, 1)
        g_param.setLayout(pl)
        vl3.addWidget(g_param)

        g_cov = QGroupBox('F2C 全覆蓋路徑')
        cl = QVBoxLayout()
        self.btn_plan = QPushButton('規劃覆蓋路徑')
        self.btn_plan.clicked.connect(self._plan_coverage)
        self.btn_exec = QPushButton('▶ 執行覆蓋導航')
        self.btn_exec.clicked.connect(self._exec_coverage)
        self.btn_exec.setEnabled(False)
        self.btn_stop_nav = QPushButton('⏹ 停止導航')
        self.btn_stop_nav.clicked.connect(self._stop_nav)
        cl.addWidget(self.btn_plan)
        cl.addWidget(self.btn_exec)
        cl.addWidget(self.btn_stop_nav)
        g_cov.setLayout(cl)
        vl3.addWidget(g_cov)

        self.lbl_cov = QLabel('路徑: 尚未規劃')
        vl3.addWidget(self.lbl_cov)
        t3.setLayout(vl3)
        tabs.addTab(t3, '覆蓋路徑')

        root.addWidget(tabs)

        # --- 日誌 ---
        g_log = QGroupBox('系統日誌')
        ll = QVBoxLayout()
        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumHeight(160)
        ll.addWidget(self.log_box)
        g_log.setLayout(ll)
        root.addWidget(g_log)

        self.setLayout(root)

    # ───────── 控制 ─────────
    def _set_vel(self, lin_scale, ang):
        self.current_linear = lin_scale * self.speed_multiplier
        self.current_angular = ang

    def _reset_vel(self):
        self.current_linear = 0.0
        self.current_angular = 0.0

    def _publish_loop(self):
        # 導航中不發送手動指令，避免覆蓋 Nav2 的速度指令
        if self.ros_thread.navigating:
            return
        self.ros_thread.send_cmd(self.current_linear, self.current_angular)

    def _change_speed(self, v):
        self.speed_multiplier = v / 10.0
        self.lbl_speed.setText(f'{self.speed_multiplier:.1f} m/s')

    def _update_battery(self, v):
        self.lbl_bat.setText(f'電池: {int(v * 100)}%')

    def _on_map(self, msg):
        self.lbl_map.setText(
            f'地圖: {msg.info.width}x{msg.info.height} ({msg.info.resolution}m/px)')

    def _log(self, txt):
        self.log_box.append(txt)

    def _estop(self):
        self._reset_vel()
        self.ros_thread.send_cmd(0.0, 0.0)
        self._log('!!! 緊急停止 !!!')

    # ───────── SLAM ─────────
    def _start_slam(self):
        try:
            self.slam_process = subprocess.Popen(
                ['ros2', 'launch', 'slam_pkg', 'slam.launch.py'],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                preexec_fn=os.setsid,
            )
            self.btn_start_slam.setEnabled(False)
            self.btn_stop_slam.setEnabled(True)
            self._log('[SLAM] 已啟動')
        except Exception as e:
            self._log(f'[SLAM] 啟動失敗: {e}')

    def _stop_slam(self):
        if self.slam_process:
            try:
                os.killpg(os.getpgid(self.slam_process.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
            self.slam_process = None
        self.btn_start_slam.setEnabled(True)
        self.btn_stop_slam.setEnabled(False)
        self._log('[SLAM] 已停止')

    def _save_map(self):
        default_dir = os.path.expanduser('~/Desktop/ros2-retry/slam_pkg/maps')
        os.makedirs(default_dir, exist_ok=True)
        fp, _ = QFileDialog.getSaveFileName(
            self, '儲存地圖', os.path.join(default_dir, 'my_map'),
            'YAML files (*.yaml)')
        if not fp:
            return
        if fp.endswith('.yaml'):
            fp = fp[:-5]
        try:
            r = subprocess.run(
                ['ros2', 'run', 'nav2_map_server', 'map_saver_cli',
                 '-f', fp, '--ros-args', '-p', 'use_sim_time:=true'],
                capture_output=True, text=True, timeout=30,
            )
            if r.returncode == 0:
                self._log(f'[地圖] 已儲存至 {fp}')
            else:
                self._log(f'[地圖] 儲存失敗: {r.stderr.strip()}')
        except Exception as e:
            self._log(f'[地圖] 錯誤: {e}')

    def _load_map(self):
        fp, _ = QFileDialog.getOpenFileName(
            self, '載入地圖',
            os.path.expanduser('~/Desktop/ros2-retry/slam_pkg/maps'),
            'YAML files (*.yaml)')
        if not fp:
            return
        self._log(f'[地圖] 載入中: {fp}')

        # 使用 Nav2 已經啟動的 map_server 的 load_map 服務
        cli = self.ros_thread.load_map_client
        if not cli.service_is_ready():
            self._log('[地圖] 等待 /map_server/load_map 服務...')
            if not cli.wait_for_service(timeout_sec=5.0):
                self._log('[地圖] 錯誤: map_server 服務不可用，請確認 Nav2 已啟動')
                return

        req = LoadMap.Request()
        req.map_url = fp  # 絕對路徑即可
        future = cli.call_async(req)

        # 用 timer 輪詢結果，避免阻塞 GUI
        self._load_map_future = future
        QTimer.singleShot(500, self._check_load_map_result)

    def _check_load_map_result(self):
        """輪詢 load_map 服務的回傳結果"""
        future = getattr(self, '_load_map_future', None)
        if future is None:
            return
        if not future.done():
            QTimer.singleShot(500, self._check_load_map_result)
            return
        try:
            resp = future.result()
            if resp.result == 0:  # LOAD_MAP_SUCCESS
                self._log('[地圖] 地圖載入成功，已發佈至 /map ✓')
            elif resp.result == 1:
                self._log('[地圖] 錯誤: MAP_DOES_NOT_EXIST')
            elif resp.result == 2:
                self._log('[地圖] 錯誤: INVALID_MAP_DATA')
            elif resp.result == 3:
                self._log('[地圖] 錯誤: INVALID_MAP_METADATA')
            else:
                self._log(f'[地圖] 錯誤: UNDEFINED_FAILURE (code={resp.result})')
        except Exception as e:
            self._log(f'[地圖] 載入失敗: {e}')
        finally:
            self._load_map_future = None

    # ───────── 覆蓋路徑 ─────────
    def _plan_coverage(self):
        mw = self.spin_width.value()
        self._log(f'[覆蓋] 規劃中 (寬度={mw}m)...')
        self.coverage_poses = self.ros_thread.generate_coverage_path(mw)
        if self.coverage_poses:
            self.ros_thread.publish_coverage_path(self.coverage_poses)
            self.btn_exec.setEnabled(True)
            self.lbl_cov.setText(f'路徑: {len(self.coverage_poses)} 個航點')
        else:
            self.lbl_cov.setText('路徑: 規劃失敗')

    def _exec_coverage(self):
        if not self.coverage_poses:
            self._log('[覆蓋] 尚未規劃路徑')
            return
        self._log('[覆蓋] 送出覆蓋導航任務...')
        self.ros_thread.execute_coverage(self.coverage_poses)

    def _stop_nav(self):
        # 取消 Nav2 目標
        if hasattr(self.ros_thread, '_goal_handle') and self.ros_thread._goal_handle is not None:
            self.ros_thread._goal_handle.cancel_goal_async()
            self.ros_thread._goal_handle = None
        self.ros_thread.navigating = False
        self.ros_thread.send_cmd(0.0, 0.0)
        self._log('[Nav2] 導航已停止')

    # ───────── 關閉 ─────────
    def closeEvent(self, event):
        self._stop_slam()
        self.ros_thread.send_cmd(0.0, 0.0)
        rclpy.shutdown()
        event.accept()


def main():
    app = QApplication(sys.argv)
    gui = MowerGUI()
    gui.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()