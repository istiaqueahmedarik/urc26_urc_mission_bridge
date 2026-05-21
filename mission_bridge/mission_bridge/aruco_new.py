#!/usr/bin/env python3
import json
import math
import socket
from dataclasses import dataclass
from datetime import datetime
from typing import Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.duration import Duration
from std_msgs.msg import String, Float64
from sensor_msgs.msg import NavSatFix
import tf2_ros

from gps_calc import gps_to_odometry

@dataclass
class ArucoTarget:
    marker_id: int
    x: float
    y: float
    z: float
    confidence: float
    last_seen_iso: str


class ArucoDetectNode(Node):
    def __init__(self):
        super().__init__('aruco_detect')

        # --- UDP Dashboard Telemetry Setup ---
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_host = '192.168.2.100'  # Dashboard IP
        self.udp_port = 5005
        
        # --- Parameters ---
        self.declare_parameter('aruco_topic', '/aruco_global_positions')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('default_aruco_follow_method', 'cmd_vel')  # cmd_vel | nav2
        self.declare_parameter('stop_distance_m', 1.0)
        self.declare_parameter('center_tolerance_m', 0.10)
        self.declare_parameter('linear_kp', 0.40)
        self.declare_parameter('angular_kp', 1.60)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 1.20)
        self.declare_parameter('target_timeout_sec', 1.5)

        # --- TF Infrastructure ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- State Machine ---
        self.current_state = 'IDLE'
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_alt = 0.0
        self.gps_received = False
        self.current_heading_deg = 0.0
        self.heading_received = False
        self.targets: Dict[int, ArucoTarget] = {}
        self.current_goal_handle = None
        self.last_pose: Optional[Tuple[float, float]] = None
        self.aruco_follow_method = str(self.get_parameter('default_aruco_follow_method').value).lower()
        self.stop_distance_m = float(self.get_parameter('stop_distance_m').value)
        self.center_tolerance_m = float(self.get_parameter('center_tolerance_m').value)
        self.linear_kp = float(self.get_parameter('linear_kp').value)
        self.angular_kp = float(self.get_parameter('angular_kp').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.target_timeout_sec = float(self.get_parameter('target_timeout_sec').value)
        self.current_target_id: Optional[int] = None

        # Mission sequencing
        self.waypoints: List[Tuple[float, float]] = []
        self.current_wp_index = 0
        self.waypoint_spacing = 3.0
        self.max_retries = 1
        self._retry_count = 0
        self._active_goal_phase: Optional[str] = None  # gps_segment | aruco_dock
        self._pause_requested = False
        self._stop_requested = False

        # Nav2 readiness
        self._nav2_ready = False
        self._nav2_check_count = 0

        # --- Action Client ---
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # --- Subscriptions ---
        self.sensor_qos = rclpy.qos.QoSProfile(reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT, depth=10)
        self.gps_sub = self.create_subscription(NavSatFix, '/converted_gps', self.gps_callback, self.sensor_qos)
        self.heading_sub = self.create_subscription(Float64, '/mavros/global_position/compass_hdg', self.heading_callback, self.sensor_qos)
        self.waypoint_sub = self.create_subscription(String, '/mission/waypoint', self.waypoint_callback, 10)
        self.aruco_sub = self.create_subscription(String, self.get_parameter('aruco_topic').value, self.aruco_callback, 10)
        self.control_sub = self.create_subscription(String, '/mission/control', self.control_callback, 10)

        # --- Publishers ---
        self.success_pub = self.create_publisher(String, '/mission/reached_waypoint', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # --- Timers ---
        self.nav2_timer = self.create_timer(2.0, self.check_nav2_ready)
        self.logic_timer = self.create_timer(1.0, self.tick)
        self.telemetry_timer = self.create_timer(1.0, self.send_gps_udp) # The UDP Trigger

        self.get_logger().info("✅ [aruco_detect] Master Node with UDP Telemetry Online.")
        self.get_logger().info(f"ArUco follow method: {self.aruco_follow_method} (default)")

    # ---------------------------------------------------------
    # UDP Telemetry (Sends data back to Dashboard)
    # ---------------------------------------------------------
    def send_gps_udp(self):
        """Continuously sends current GPS coordinates to your 192.168.2.100 dashboard."""
        if not self.gps_received:
            return
            
        try:
            gps_data = json.dumps({
                "latitude": self.current_lat,
                "longitude": self.current_lon,
                "altitude": self.current_alt,
                "state": self.current_state, # Helpful to see on dashboard
                "aruco_follow_method": self.aruco_follow_method,
                "timestamp": datetime.now().isoformat()
            })
            self.udp_socket.sendto(gps_data.encode(), (self.udp_host, self.udp_port))
        except Exception as e:
            self.get_logger().error(f"UDP Telemetry Error: {e}")

    def _clamp(self, value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _publish_zero_cmd_vel(self):
        msg = Twist()
        self.cmd_vel_pub.publish(msg)

    def _target_age_seconds(self, target: ArucoTarget) -> float:
        try:
            then = datetime.fromisoformat(target.last_seen_iso)
            return (datetime.now() - then).total_seconds()
        except Exception:
            return 9999.0

    def _estimate_target_distance(self, target: ArucoTarget) -> float:
        if abs(target.z) > 1e-3:
            return abs(target.z)
        return math.hypot(target.x, target.y)

    def _follow_aruco_with_cmd_vel(self):
        target = self._select_target()
        if target is None:
            self._publish_zero_cmd_vel()
            self.current_target_id = None
            self.current_state = 'SEARCHING'
            return

        age = self._target_age_seconds(target)
        if age > self.target_timeout_sec:
            self.get_logger().warn(f"ArUco target timeout ({age:.2f}s), searching again")
            self._publish_zero_cmd_vel()
            self.current_target_id = None
            self.current_state = 'SEARCHING'
            return

        self.current_target_id = target.marker_id
        lateral_error = target.x
        distance_m = self._estimate_target_distance(target)

        if distance_m <= self.stop_distance_m:
            self._publish_zero_cmd_vel()
            self.current_state = 'IDLE'
            self.publish_success(
                f'aruco_reached_cmd_vel(marker_id={target.marker_id}, distance={distance_m:.2f}m)'
            )
            self.get_logger().info(
                f"ArUco {target.marker_id} reached at {distance_m:.2f}m (threshold={self.stop_distance_m:.2f}m)."
            )
            return

        linear = self.linear_kp * (distance_m - self.stop_distance_m)
        linear = self._clamp(linear, 0.0, self.max_linear_speed)

        angular = -self.angular_kp * lateral_error
        angular = self._clamp(angular, -self.max_angular_speed, self.max_angular_speed)

        if abs(lateral_error) > self.center_tolerance_m:
            linear *= 0.35

        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.cmd_vel_pub.publish(cmd)

    # ---------------------------------------------------------
    # Core Mission Logic
    # ---------------------------------------------------------
    def check_nav2_ready(self):
        if not self._nav2_ready and self._action_client.server_is_ready():
            self._nav2_ready = True
            self.get_logger().info('Nav2 action server READY')
        elif not self._nav2_ready and self._nav2_check_count % 10 == 0:
            self.get_logger().warn('Waiting for Nav2 action server...')
        self._nav2_check_count += 1

    def _get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=1.0))
            return t.transform.translation.x, t.transform.translation.y
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed, fallback pose used: {e}")
            if self.last_pose is not None:
                return self.last_pose
            return 0.0, 0.0

    def _generate_waypoints(self, start_x, start_y, goal_x, goal_y):
        dx = goal_x - start_x
        dy = goal_y - start_y
        total_dist = math.hypot(dx, dy)

        if total_dist < self.waypoint_spacing:
            return [(goal_x, goal_y)]

        num_segments = int(math.ceil(total_dist / self.waypoint_spacing))
        points = []
        for i in range(1, num_segments):
            dist_from_start = i * self.waypoint_spacing
            frac = dist_from_start / total_dist
            points.append((start_x + frac * dx, start_y + frac * dy))
        points.append((goal_x, goal_y))
        return points

    def _navigate_to_current_waypoint(self):
        if self.current_wp_index >= len(self.waypoints):
            self.get_logger().info('GPS waypoint sequence complete, switching to ARUCO search.')
            self.current_state = 'SEARCHING'
            return

        x, y = self.waypoints[self.current_wp_index]
        self.get_logger().info(
            f"GPS segment {self.current_wp_index + 1}/{len(self.waypoints)} -> ({x:.2f}, {y:.2f})"
        )
        self.send_nav_goal(x, y, phase='gps_segment')

    def _select_target(self) -> Optional[ArucoTarget]:
        if not self.targets:
            return None
        rx, ry = self._get_robot_pose()
        return min(self.targets.values(), key=lambda t: math.hypot(t.x - rx, t.y - ry))

    def _reset_navigation_state(self):
        self.current_goal_handle = None
        self._active_goal_phase = None
        self.waypoints = []
        self.current_wp_index = 0
        self._retry_count = 0

    def tick(self):
        if self.current_goal_handle is not None:
            return

        if self.current_state == 'SEARCHING':
            target = self._select_target()
            if target:
                self.get_logger().info(
                    f"Target {target.marker_id} found at ({target.x:.2f}, {target.y:.2f}). Following..."
                )
                if self.aruco_follow_method == 'nav2':
                    self.current_state = 'ARUCO_DOCK'
                    self.send_nav_goal(target.x, target.y, phase='aruco_dock')
                else:
                    self.current_state = 'ARUCO_FOLLOW'

        elif self.current_state == 'ARUCO_FOLLOW':
            self._follow_aruco_with_cmd_vel()

    def gps_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        self.current_alt = msg.altitude
        self.gps_received = True

    def heading_callback(self, msg):
        self.current_heading_deg = msg.data % 360.0
        self.heading_received = True

    def waypoint_callback(self, msg):
        if not self.gps_received or not self.heading_received:
            self.get_logger().warn("Sensors not ready, skipping waypoint")
            return
        
        if self.current_goal_handle is not None:
            self.get_logger().warn("Already navigating, ignoring request")
            return

        if not self._nav2_ready:
            self.get_logger().warn('Nav2 not ready yet, cannot process waypoint.')
            return

        try:
            self._stop_requested = False
            self._pause_requested = False

            waypoint_data = json.loads(msg.data)
            ending = waypoint_data.get('ending', {})
            goal_lat = float(ending.get('latitude'))
            goal_lon = float(ending.get('longitude'))
            goal_alt = float(ending.get('altitude', 0.0))

            # 1) Current map position
            curr_x, curr_y = self._get_robot_pose()

            # 2) GPS delta in robot/map terms
            theta_rad = math.radians(self.current_heading_deg)
            rel_x, rel_y, _ = gps_to_odometry(
                self.current_lat, self.current_lon, self.current_alt,
                goal_lat, goal_lon, goal_alt, theta_rad
            )

            # 3) Absolute map goal
            abs_goal_x = curr_x + rel_x
            abs_goal_y = curr_y + rel_y

            # 4) Segment path and start navigation
            self.waypoints = self._generate_waypoints(curr_x, curr_y, abs_goal_x, abs_goal_y)
            self.current_wp_index = 0
            self._retry_count = 0
            self.current_state = 'GPS_NAV'

            # Optional mission flag to choose ArUco behavior after GPS phase
            follow_method = str(waypoint_data.get('aruco_follow_method', '')).lower().strip()
            if follow_method in ('cmd_vel', 'nav2'):
                self.aruco_follow_method = follow_method
            elif bool(waypoint_data.get('use_whole_navigation', False)):
                self.aruco_follow_method = 'nav2'
            else:
                self.aruco_follow_method = 'cmd_vel'

            self.get_logger().info(
                f"New GPS mission received. Goal map coord=({abs_goal_x:.2f},{abs_goal_y:.2f}), "
                f"segments={len(self.waypoints)}, aruco_follow_method={self.aruco_follow_method}"
            )
            self._navigate_to_current_waypoint()

        except Exception as e:
            self.get_logger().error(f"Waypoint processing error: {e}")

    def aruco_callback(self, msg: String):
        #self.get_logger().info(f"[ARUCO] Raw payload: {msg.data}")
        try:
            data = json.loads(msg.data)
            now = datetime.now().isoformat()

            updated_count = 0

            # Format A (old): {"markers": [{"id": 4, "x": ..., "y": ..., "z": ...}, ...]}
            if isinstance(data, dict) and 'markers' in data:
                for m in data['markers']:
                    marker_id = int(m['id'])
                    self.targets[marker_id] = ArucoTarget(
                        marker_id=marker_id,
                        x=float(m['x']),
                        y=float(m['y']),
                        z=float(m.get('z', 0.0)),
                        confidence=float(m.get('confidence', 1.0)),
                        last_seen_iso=now,
                    )
                    updated_count += 1

            # Format B (requested): {"4": {"x": 7.246, "y": -8.84, "z": -0.028}, ...}
            elif isinstance(data, dict):
                for marker_key, marker_val in data.items():
                    if not isinstance(marker_val, dict):
                        continue
                    if 'x' not in marker_val or 'y' not in marker_val:
                        continue

                    marker_id = int(marker_key)
                    x = float(marker_val['x'])
                    y = float(marker_val['y'])
                    z = float(marker_val.get('z', 0.0))
                    confidence = float(marker_val.get('confidence', 1.0))

                    self.targets[marker_id] = ArucoTarget(
                        marker_id=marker_id,
                        x=x,
                        y=y,
                        z=z,
                        confidence=confidence,
                        last_seen_iso=now,
                    )
                    updated_count += 1

            if updated_count == 0:
                self.get_logger().warn('[ARUCO] Parsed payload but no valid marker entries were found.')
                return

            ids_sorted = sorted(self.targets.keys())
            self.get_logger().info(
                f"[ARUCO] Updated {updated_count} marker(s). "
                f"Total tracked={len(self.targets)} IDs={ids_sorted}"
            )
        except Exception as e:
            self.get_logger().warn(f"Invalid aruco payload: {e}")

    def control_callback(self, msg: String):
        command = msg.data.strip().lower()
        if command == 'stop':
            self._stop_requested = True
            self._pause_requested = False
            if self.current_goal_handle:
                self.current_goal_handle.cancel_goal_async()
            self._publish_zero_cmd_vel()
            self._reset_navigation_state()
            self.current_state = 'IDLE'
            self.get_logger().info('Mission stopped and state cleared.')
        elif command == 'pause':
            self._pause_requested = True
            self._stop_requested = False
            if self.current_goal_handle:
                self.current_goal_handle.cancel_goal_async()
            self._publish_zero_cmd_vel()
            self.get_logger().info('Mission paused.')
        elif command == 'start':
            if not self._pause_requested:
                self.get_logger().info('Start received. Waiting for new waypoint or aruco target.')
                return
            self._pause_requested = False
            self.get_logger().info('Resuming mission...')
            if self.current_state == 'GPS_NAV' and self.current_wp_index < len(self.waypoints):
                self._navigate_to_current_waypoint()
            elif self.current_state in ('SEARCHING', 'ARUCO_DOCK', 'ARUCO_FOLLOW'):
                self.current_state = 'SEARCHING'

    def send_nav_goal(self, x, y, phase: str):
        if not self._nav2_ready:
            self.get_logger().warn('Nav2 is not ready, cannot send goal.')
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y, goal.pose.pose.orientation.w = x, y, 1.0
        self._active_goal_phase = phase
        
        future = self._action_client.send_goal_async(goal, feedback_callback=self.feedback_callback)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Goal rejected by Nav2.')
            if self._active_goal_phase == 'gps_segment':
                self.publish_failure('GPS segment rejected')
            elif self._active_goal_phase == 'aruco_dock':
                self.publish_failure('ARUCO docking goal rejected')
            self._active_goal_phase = None
            self.current_goal_handle = None
            return
        self.current_goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        status = future.result().status
        phase = self._active_goal_phase

        self.current_goal_handle = None
        self._active_goal_phase = None

        if self._stop_requested:
            self.current_state = 'IDLE'
            return

        if self._pause_requested:
            self.get_logger().info('Goal finished while paused; waiting for start command.')
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            if phase == 'gps_segment':
                self.get_logger().info(f'GPS segment {self.current_wp_index + 1} reached.')
                self.current_wp_index += 1
                self._retry_count = 0
                self._navigate_to_current_waypoint()
            elif phase == 'aruco_dock':
                self._publish_zero_cmd_vel()
                self.current_state = 'IDLE'
                self.get_logger().info('ARUCO docking reached successfully.')
                self.publish_success('aruco_reached')
        elif status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
            if phase == 'gps_segment' and self._retry_count < self.max_retries:
                self._retry_count += 1
                self.get_logger().warn(
                    f'GPS segment {self.current_wp_index + 1} failed. Retrying ({self._retry_count}/{self.max_retries})...'
                )
                self._navigate_to_current_waypoint()
                return
            if phase == 'gps_segment':
                self.publish_failure(f'GPS navigation failed with status {status}')
            elif phase == 'aruco_dock':
                self.publish_failure(f'ARUCO docking failed with status {status}')
            self._publish_zero_cmd_vel()
            self.current_state = 'IDLE'
        else:
            self.publish_failure(f'Navigation ended with status {status}')
            self._publish_zero_cmd_vel()
            self.current_state = 'IDLE'

    def feedback_callback(self, feedback_msg):
        pos = feedback_msg.feedback.current_pose.pose.position
        self.last_pose = (pos.x, pos.y)

    def publish_success(self, message: str):
        msg = String()
        msg.data = json.dumps({"status": "success", "message": message, "state": self.current_state})
        self.success_pub.publish(msg)

    def publish_failure(self, reason: str):
        msg = String()
        msg.data = json.dumps({"status": "failed", "reason": reason, "state": self.current_state})
        self.success_pub.publish(msg)
        self.get_logger().error(reason)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node._publish_zero_cmd_vel()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
