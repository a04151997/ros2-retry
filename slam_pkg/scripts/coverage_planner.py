#!/usr/bin/env python3
"""
F2C-inspired 全覆蓋路徑規劃節點  (boustrophedon / 鋸齒掃描法)

功能：
  - 訂閱 /map，取得佔據柵格地圖
  - 提供 /plan_coverage 服務 (std_srvs/Trigger)：觸發覆蓋路徑規劃
  - 將結果發佈為 nav_msgs/Path (/coverage_path)
  - 可選擇自動透過 Nav2 FollowWaypoints 執行導航

用法：
  ros2 run slam_pkg coverage_planner.py
  ros2 service call /plan_coverage std_srvs/srv/Trigger

參數 (ROS param)：
  mow_width       割草寬度 (m)      預設 0.46
  safety_margin    安全邊距 (m)      預設 0.35
  waypoint_spacing 航點間距 (m)      預設 0.4
  auto_execute     規劃後自動執行    預設 false
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import FollowWaypoints


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def erode_mask(mask, iters):
    """4-鄰域侵蝕，純 numpy"""
    r = mask.copy()
    for _ in range(iters):
        n = np.zeros_like(r)
        n[1:-1, 1:-1] = (
            r[1:-1, 1:-1]
            & r[:-2, 1:-1]
            & r[2:, 1:-1]
            & r[1:-1, :-2]
            & r[1:-1, 2:]
        )
        r = n
    return r


class CoveragePlannerNode(Node):
    def __init__(self):
        super().__init__('coverage_planner')

        # ── 參數 ──
        self.declare_parameter('mow_width', 0.46)
        self.declare_parameter('safety_margin', 0.35)
        self.declare_parameter('waypoint_spacing', 0.4)
        self.declare_parameter('auto_execute', False)

        # ── Pub / Sub ──
        self.pub_path = self.create_publisher(Path, '/coverage_path', 10)
        self.sub_map = self.create_subscription(
            OccupancyGrid, '/map', self._cb_map, 10)

        # ── 服務 ──
        self.srv = self.create_service(
            Trigger, '/plan_coverage', self._srv_plan)

        # ── Nav2 action client ──
        self.wp_client = ActionClient(
            self, FollowWaypoints, 'follow_waypoints')

        self.current_map = None
        self.get_logger().info('Coverage planner ready. Call /plan_coverage to generate path.')

    # ────────────── callbacks ──────────────
    def _cb_map(self, msg):
        self.current_map = msg

    def _srv_plan(self, request, response):
        poses = self._plan()
        if poses:
            self._publish(poses)
            response.success = True
            response.message = f'{len(poses)} waypoints generated'

            if self.get_parameter('auto_execute').value:
                self._execute(poses)
        else:
            response.success = False
            response.message = 'No map or free space too small'
        return response

    # ────────────── 核心演算法 ──────────────
    def _plan(self):
        if self.current_map is None:
            self.get_logger().warn('No map received yet')
            return []

        mw = self.get_parameter('mow_width').value
        sm = self.get_parameter('safety_margin').value
        ws = self.get_parameter('waypoint_spacing').value

        og = self.current_map
        res = og.info.resolution
        w, h = og.info.width, og.info.height
        ox = og.info.origin.position.x
        oy = og.info.origin.position.y

        grid = np.array(og.data, dtype=np.int8).reshape((h, w))
        free = (grid == 0)

        safe_c = max(1, int(sm / res))
        eroded = erode_mask(free, safe_c)

        lane_c = max(1, int(mw / res))
        wp_c = max(1, int(ws / res))

        waypoints = []
        direction = 1

        for row in range(safe_c, h - safe_c, lane_c):
            cols = range(safe_c, w - safe_c) if direction == 1 \
                else range(w - safe_c - 1, safe_c - 1, -1)

            lane = []
            for col in cols:
                if eroded[row, col]:
                    lane.append((ox + col * res, oy + row * res))

            if lane:
                sampled = lane[::wp_c]
                if sampled[-1] != lane[-1]:
                    sampled.append(lane[-1])
                waypoints.extend(sampled)
                direction *= -1

        if len(waypoints) < 2:
            return []

        # 加入朝向
        poses = []
        for i, (wx, wy) in enumerate(waypoints):
            if i < len(waypoints) - 1:
                yaw = math.atan2(
                    waypoints[i + 1][1] - wy,
                    waypoints[i + 1][0] - wx)
            else:
                yaw = poses[-1][2] if poses else 0.0
            poses.append((wx, wy, yaw))

        self.get_logger().info(f'Generated {len(poses)} coverage waypoints')
        return poses

    # ────────────── 發佈路徑 ──────────────
    def _publish(self, poses):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for (wx, wy, yaw) in poses:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            _, _, qz, qw = yaw_to_quat(yaw)
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            path.poses.append(ps)
        self.pub_path.publish(path)

    # ────────────── Nav2 執行 ──────────────
    def _execute(self, poses):
        if not self.wp_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('FollowWaypoints server not available')
            return

        goal = FollowWaypoints.Goal()
        for (wx, wy, yaw) in poses:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            _, _, qz, qw = yaw_to_quat(yaw)
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            goal.poses.append(ps)

        self.get_logger().info(f'Sending {len(poses)} waypoints to Nav2...')
        future = self.wp_client.send_goal_async(goal)
        future.add_done_callback(self._on_response)

    def _on_response(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().warn('Goal rejected')
            return
        self.get_logger().info('Goal accepted, executing coverage...')
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        missed = future.result().result.missed_waypoints
        if missed:
            self.get_logger().warn(f'Done with {len(missed)} missed waypoints')
        else:
            self.get_logger().info('Coverage complete!')


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
