#!/usr/bin/env python3

import json
import math
import socket
from datetime import datetime
import logging
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from std_msgs.msg import String, Float64
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose

from gps_calc import gps_to_odometry

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

@dataclass
class ArucoTarget:
    marker_id: int
    x: float
    y: float
    z: float
    confidence: float
    last_seen_ns: int

def spiral_search_points(initial_x: float = 0, initial_y: float = 0, spiral_radius: float = 10) -> list:
    """Generates points along a spiral path for searching targets."""
    angles = [i * 45 for i in range(8)]
    a = 0.2
    spiral_arm_gap = 2 * math.pi * a
    full_rotations = int((spiral_radius + (spiral_arm_gap - 1)) / spiral_arm_gap)

    points =[]
    for i in range(full_rotations):
        for angle in angles:
            theta = math.radians(angle) + (i * 2 * math.pi)
            r = a * theta
            x = initial_x + r * math.cos(theta)
            y = initial_y + r * math.sin(theta)
            points.append((x, y))
    return points


class GoToGoalNode(Node):
    def __init__(self):
        super().__init__('go_to_goal_node')

        # --- Parameters ---
        self.declare_parameter('waypoint_spacing', 3.0)
        self.declare_parameter('spiral_radius', 10.0)
        self.declare_parameter('target_timeout_sec', 2.0)
        self.declare_parameter('max_retries', 1)
        self.declare_parameter('odom_topic', '/zed/zed_node/odom')

        self.waypoint_spacing = self.get_parameter('waypoint_spacing').value
        self.spiral_radius = self.get_parameter('spiral_radius').value
        self.target_timeout_sec = self.get_parameter('target_timeout_sec').value
        self.max_retries = self.get_parameter('max_retries').value
        self.odom_topic = self.get_parameter('odom_topic').value

        # --- UDP configuration ---
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_host = '192.168.2.100'
        self.udp_port = 5005
        
        self.sensor_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # --- Core Mission State ---
        self.current_state = 'IDLE' 
        self.detection_type = 'gps' 
        
        self.waypoints: List[Tuple[float, float, float]] = []
        self.spiral_points: List[Tuple[float, float]] =[]
        self.current_wp_index = 0
        self.final_goal_xy: Optional[Tuple[float, float]] = None
        
        # Navigation & Odom tracking
        self.total_movement = 0.0
        self.last_pose = None
        self._have_odom = False
        self._retry_count = 0

        # Mission control flags
        self._is_paused = False
        self._is_stopped = False
        self._paused_goal_gps = None

        # ArUco logic integration
        self.targets: Dict[int, ArucoTarget] = {}
        self.visited_markers: Set[int] = set()
        self._pending_aruco_target: Optional[ArucoTarget] = None
        self._switch_to_aruco_after_cancel = False
        
        # --- Sensors ---
        self.current_lat, self.current_lon, self.current_alt = 0.0, 0.0, 0.0
        self.gps_received = False
        self.current_heading_deg = 0.0
        self.heading_received = False

        # --- Nav2 ---
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_handle = None
        self._active_goal_phase = None
        self._nav2_ready = False
        self._nav2_check_count = 0

        # --- Subscriptions ---
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)
        self.gps_sub = self.create_subscription(NavSatFix, '/converted_gps', self.gps_callback, self.sensor_qos)
        self.heading_sub = self.create_subscription(Float64, '/mavros/global_position/compass_hdg', self.heading_callback, self.sensor_qos)
        self.waypoint_sub = self.create_subscription(String, '/mission/waypoint', self.waypoint_callback, 10)
        self.control_sub = self.create_subscription(String, '/mission/control', self.control_callback, 10)
        self.aruco_sub = self.create_subscription(String, '/aruco_global_positions', self.aruco_callback, 10)
        self.auto_status_sub = self.create_subscription(String, '/mission/autonomous_status', self.auto_status_callback, 10)

        # --- Publishers ---
        self.success_pub = self.create_publisher(String, '/mission/reached_waypoint', 10)

        # --- Timers ---
        self.create_timer(2.0, self.check_nav2_ready)
        self.create_timer(1.0, self.send_gps_udp)
        self.create_timer(0.5, self.tick)

        self.get_logger().info(f'✅ GoToGoalNode initialized using Odometry: {self.odom_topic}')

    # ====================================================
    # Routine / Helper Logics
    # ====================================================

    def check_nav2_ready(self):
        if not self._nav2_ready and self._action_client.server_is_ready():
            self._nav2_ready = True
            self.get_logger().info('Nav2 action server READY')
        elif not self._nav2_ready and self._nav2_check_count % 10 == 0:
            self.get_logger().warn('Waiting for Nav2 action server...')
        self._nav2_check_count += 1

    def _get_robot_pose(self) -> Tuple[float, float]:
        """Returns the robust (X, Y) coordinate directly from ZED Odometry."""
        if self.last_pose is not None:
            return self.last_pose
        self.get_logger().warn(f'No ZED odom received yet on {self.odom_topic}, defaulting to (0.0, 0.0)')
        return (0.0, 0.0)

    def _generate_waypoints(self, start_x, start_y, goal_x, goal_y):
        dx = goal_x - start_x
        dy = goal_y - start_y
        total_dist = math.hypot(dx, dy)
        heading = math.degrees(math.atan2(dy, dx))

        if total_dist < self.waypoint_spacing:
            return [(goal_x, goal_y, heading)]

        num_segments = int(math.ceil(total_dist / self.waypoint_spacing))
        pts =[]
        for i in range(1, num_segments):
            frac = (i * self.waypoint_spacing) / total_dist
            pts.append((start_x + frac * dx, start_y + frac * dy, heading))
        pts.append((goal_x, goal_y, heading))
        return pts

    # ====================================================
    # Callbacks (Sensors & System State)
    # ====================================================

    def odom_callback(self, msg: Odometry):
        """Uses ZED Odometry to track exact current position & total movement."""
        p = msg.pose.pose.position
        curr = (p.x, p.y)

        if self.last_pose:
            dist = math.hypot(curr[0] - self.last_pose[0], curr[1] - self.last_pose[1])
            # Filter minor jitters to accurately measure travel distance
            if dist > 0.05:
                self.total_movement += dist
                
        self.last_pose = curr
        self._have_odom = True

    def auto_status_callback(self, msg):
        try:
            data = json.loads(msg.data)
            self.detection_type = data.get('type', 'gps')
        except Exception:
            pass

    def gps_callback(self, msg):
        self.current_lat, self.current_lon, self.current_alt = msg.latitude, msg.longitude, msg.altitude
        self.gps_received = True

    def heading_callback(self, msg):
        self.current_heading_deg = msg.data % 360.0
        self.heading_received = True

    # ====================================================
    # ArUco Target Handling Logic
    # ====================================================

    def aruco_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            now_ns = self.get_clock().now().nanoseconds
            updated_count = 0

            # Format A: {"markers":[{"id": 4, "x":..., "y":..., "z":...}, ...]}
            if isinstance(data, dict) and 'markers' in data:
                for m in data['markers']:
                    marker_id = int(m['id'])
                    self.targets[marker_id] = ArucoTarget(
                        marker_id=marker_id, x=float(m['x']), y=float(m['y']),
                        z=float(m.get('z', 0.0)), confidence=float(m.get('confidence', 1.0)),
                        last_seen_ns=now_ns
                    )
                    updated_count += 1

            # Format B: {"4": {"x": 7.2, "y": -8.8, "z": -0.02}, ...}
            elif isinstance(data, dict):
                for marker_key, marker_val in data.items():
                    if not isinstance(marker_val, dict) or 'x' not in marker_val: continue
                    marker_id = int(marker_key)
                    self.targets[marker_id] = ArucoTarget(
                        marker_id=marker_id, x=float(marker_val['x']), y=float(marker_val['y']),
                        z=float(marker_val.get('z', 0.0)), confidence=float(marker_val.get('confidence', 1.0)),
                        last_seen_ns=now_ns
                    )
                    updated_count += 1

            if updated_count > 0 and self.detection_type == 'aruco':
                if self.current_state in ('GO_TO_GPS', 'SPIRAL_SEARCH', 'SPIRAL_COMPLETE_WAIT'):
                    if not self._is_paused and not self._is_stopped:
                        target = self._select_unvisited_target()
                        if target is not None:
                            self._interrupt_to_aruco(target)

        except Exception as e:
            self.get_logger().warn(f"Invalid aruco payload: {e}")

    def tick(self):
        if self._goal_handle is not None or self._is_paused or self._is_stopped:
            return

        if self.current_state in ('GO_TO_GPS', 'SPIRAL_SEARCH', 'SPIRAL_COMPLETE_WAIT') and self.detection_type == 'aruco':
            target = self._select_unvisited_target()
            if target is not None:
                self._interrupt_to_aruco(target)

    def _select_unvisited_target(self) -> Optional[ArucoTarget]:
        if not self.targets: return None
        curr_x, curr_y = self._get_robot_pose()
        now_ns = self.get_clock().now().nanoseconds
        
        fresh =[
            t for t in self.targets.values()
            if t.marker_id not in self.visited_markers and ((now_ns - t.last_seen_ns) / 1e9) <= self.target_timeout_sec
        ]
        if not fresh: return None
        return min(fresh, key=lambda t: math.hypot(t.x - curr_x, t.y - curr_y))

    def _interrupt_to_aruco(self, target: ArucoTarget):
        self.get_logger().warn(f"⚠️ Fresh ArUco {target.marker_id} detected! Interrupting current objective.")
        self._pending_aruco_target = target

        if self._goal_handle is not None:
            self._switch_to_aruco_after_cancel = True
            self._goal_handle.cancel_goal_async()
        else:
            self._switch_to_aruco_after_cancel = False
            self._start_aruco_navigation(target)

    # ====================================================
    # Mission Processing Logics
    # ====================================================

    def waypoint_callback(self, msg):
        if not self.gps_received or not self.heading_received:
            self.publish_failure("Sensors not ready (GPS or Heading missing)")
            return

        try:
            waypoint_data = json.loads(msg.data)
            ending = waypoint_data.get('ending', {})
            
            self._paused_goal_gps = {
                'lat': float(ending.get('latitude')),
                'lon': float(ending.get('longitude')),
                'alt': float(ending.get('altitude', 0.0))
            }
            
            self.total_movement = 0.0
            self._is_stopped = False
            self._is_paused = False
            self.visited_markers.clear()
            self._pending_aruco_target = None
            self._switch_to_aruco_after_cancel = False
            
            self._calculate_and_start_gps_nav()
            
        except Exception as e:
            self.get_logger().error(f"Waypoint parsing error: {e}")

    def _calculate_and_start_gps_nav(self):
        if not self._paused_goal_gps: return
        
        # Uses explicit ZED Odometry coordinate to form the path
        curr_x, curr_y = self._get_robot_pose()
        theta_rad = math.radians(self.current_heading_deg)
        
        rel_x, rel_y, _ = gps_to_odometry(
            self.current_lat, self.current_lon, self.current_alt,
            self._paused_goal_gps['lat'], self._paused_goal_gps['lon'], self._paused_goal_gps['alt'], 
            theta_rad
        )

        abs_goal_x = curr_x + rel_x
        abs_goal_y = curr_y + rel_y

        self.waypoints = self._generate_waypoints(curr_x, curr_y, abs_goal_x, abs_goal_y)
        self.current_wp_index = 0
        self.final_goal_xy = (abs_goal_x, abs_goal_y)
        self._retry_count = 0
        
        self.current_state = 'GO_TO_GPS'
        self.get_logger().info(f"🚀 Mission Generated. {len(self.waypoints)} GPS sequences towards ({abs_goal_x:.2f}, {abs_goal_y:.2f}).")
        self._navigate_to_current_waypoint()

    # ====================================================
    # Control Commands
    # ====================================================

    def control_callback(self, msg):
        command = msg.data.strip().lower()
        self.get_logger().info(f"[CONTROL] Command received: '{command}'")
        
        if command == 'stop':
            self._handle_stop()
        elif command == 'pause':
            self._handle_pause()
        elif command == 'start':
            self._handle_resume()
        else:
            self.get_logger().warn(f"[CONTROL] Unknown command: '{command}'")

    def _handle_stop(self):
        self.get_logger().info("[STOP] Terminating active navigation. Wiping sequences.")
        self._is_stopped = True
        self._is_paused = False
        self._paused_goal_gps = None
        self.waypoints.clear()
        self.spiral_points.clear()
        self.current_wp_index = 0
        
        if self._goal_handle is not None:
            cancel_future = self._goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self._stop_cancel_callback)
        else:
            self.current_state = 'IDLE'

    def _stop_cancel_callback(self, future):
        self._goal_handle = None
        self.current_state = 'IDLE'
        self.get_logger().info("[STOP] Nav2 goal successfully cancelled.")

    def _handle_pause(self):
        if self._is_paused: return
        self.get_logger().info("[PAUSE] Pausing navigation. Memory retained for resuming.")
        self._is_paused = True
        self._is_stopped = False
        
        if self._goal_handle is not None:
            cancel_future = self._goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self._pause_cancel_callback)

    def _pause_cancel_callback(self, future):
        self._goal_handle = None
        self.get_logger().info(f"[PAUSE] Goal successfully cancelled. Ready to resume later.")

    def _handle_resume(self):
        self._is_stopped = False
        if not self._is_paused:
            self.get_logger().info("[RESUME] Was not paused, awaiting new goal.")
            return

        if not self.gps_received or not self.heading_received:
            self.get_logger().error("[RESUME] GPS or heading not ready.")
            return

        self._is_paused = False
        
        if self.current_state == 'GO_TO_GPS' and self._paused_goal_gps:
            self.get_logger().info("[RESUME] Recalculating GPS trajectory from current ZED position.")
            self._calculate_and_start_gps_nav()
            
        elif self.current_state == 'SPIRAL_SEARCH':
            self.get_logger().info("[RESUME] Resuming Spiral Search.")
            self._navigate_to_current_spiral_point()
            
        elif self.current_state == 'ARUCO_NAV' and self._pending_aruco_target:
            self.get_logger().info("[RESUME] Resuming ArUco Interception.")
            self._start_aruco_navigation(self._pending_aruco_target)
        else:
            self.current_state = 'IDLE'

    # ====================================================
    # Navigation Action Execution
    # ====================================================

    def _navigate_to_current_waypoint(self):
        if self._is_paused or self._is_stopped: return

        if self.current_wp_index >= len(self.waypoints):
            self.get_logger().info("✅ GPS sequential segments complete.")
            if self.detection_type == 'aruco':
                self.get_logger().info("Switching to Spiral Search for ArUco marker...")
                cx, cy = self.final_goal_xy
                self.spiral_points = spiral_search_points(cx, cy, self.spiral_radius)
                self.current_wp_index = 0
                self.current_state = 'SPIRAL_SEARCH'
                self._navigate_to_current_spiral_point()
            else:
                self.publish_success("GPS waypoint reached")
                self.current_state = 'IDLE'
            return

        x, y, heading = self.waypoints[self.current_wp_index]
        self.get_logger().info(f"Navigating to GPS Segment {self.current_wp_index + 1}/{len(self.waypoints)} -> ({x:.2f}, {y:.2f})")
        self.send_goal(x, y, yaw=heading, phase='gps_segment')

    def _navigate_to_current_spiral_point(self):
        if self._is_paused or self._is_stopped: return

        if self.current_wp_index >= len(self.spiral_points):
            self.get_logger().info('Spiral search complete. Waiting for ArUco updates...')
            self.current_state = 'SPIRAL_COMPLETE_WAIT'
            return

        x, y = self.spiral_points[self.current_wp_index]
        curr_x, curr_y = self._get_robot_pose()
        yaw = math.degrees(math.atan2(y - curr_y, x - curr_x))
        
        self.get_logger().info(f"Spiral Target {self.current_wp_index + 1}/{len(self.spiral_points)} -> ({x:.2f}, {y:.2f})")
        self.send_goal(x, y, yaw=yaw, phase='spiral_segment')

    def _start_aruco_navigation(self, target: ArucoTarget):
        self.current_state = 'ARUCO_NAV'
        self._pending_aruco_target = target
        curr_x, curr_y = self._get_robot_pose()
        yaw = math.degrees(math.atan2(target.y - curr_y, target.x - curr_x))
        
        self.get_logger().info(f"Navigating to Dock ArUco {target.marker_id} at ({target.x:.2f}, {target.y:.2f})")
        self.send_goal(target.x, target.y, yaw=yaw, phase='aruco_dock')

    def send_goal(self, x, y, yaw, phase):
        if not self._nav2_ready: return
            
        self._active_goal_phase = phase
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0

        yaw_rad = math.radians(yaw)
        goal_msg.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("Goal rejected by Nav2.")
            self._goal_handle = None
            if self._active_goal_phase == 'gps_segment':
                self.publish_failure("Nav2 Goal Rejected")
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        status = future.result().status
        phase = self._active_goal_phase
        self._goal_handle = None

        if self._is_stopped or self._is_paused:
            return

        if status == GoalStatus.STATUS_CANCELED and self._switch_to_aruco_after_cancel and self._pending_aruco_target is not None:
            target = self._pending_aruco_target
            self._switch_to_aruco_after_cancel = False
            self.get_logger().info("Safe to switch: Overriding directly to ArUco intercept mode.")
            self._start_aruco_navigation(target)
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._retry_count = 0
            if phase == 'gps_segment':
                self.current_wp_index += 1
                self._navigate_to_current_waypoint()
            elif phase == 'spiral_segment':
                self.current_wp_index += 1
                self._navigate_to_current_spiral_point()
            elif phase == 'aruco_dock':
                if self._pending_aruco_target is not None:
                    self.visited_markers.add(self._pending_aruco_target.marker_id)
                self.publish_success("ArUco Target docked successfully")
                self.current_state = 'IDLE'
                
        elif status == GoalStatus.STATUS_ABORTED:
            if self._retry_count < self.max_retries:
                self._retry_count += 1
                self.get_logger().warn(f"Goal aborted. Retrying ({self._retry_count}/{self.max_retries})...")
                if phase == 'gps_segment': self._navigate_to_current_waypoint()
                elif phase == 'spiral_segment': self._navigate_to_current_spiral_point()
                elif phase == 'aruco_dock': self._start_aruco_navigation(self._pending_aruco_target)
            else:
                self.get_logger().error(f"Failed waypoint after max retries. Moving to next.")
                self._retry_count = 0
                self.current_wp_index += 1
                if phase == 'gps_segment': self._navigate_to_current_waypoint()
                elif phase == 'spiral_segment': self._navigate_to_current_spiral_point()
                elif phase == 'aruco_dock':
                    self.publish_failure("ArUco docking failed.")
                    self.current_state = 'IDLE'

    def feedback_callback(self, feedback_msg):
        # Simply print the distance remaining so you have real-time Nav2 progress visibility
        dist = feedback_msg.feedback.distance_remaining
        self.get_logger().info(
            f"Segment progress — distance remaining: {dist:.2f} m",
            throttle_duration_sec=3.0
        )

    def publish_success(self, message="Mission Segment Reached"):
        msg = String()
        msg.data = json.dumps({
            "status": "success", 
            "message": message, 
            "distance_traveled": self.total_movement
        })
        self.success_pub.publish(msg)

    def publish_failure(self, reason):
        msg = String()
        msg.data = json.dumps({
            "status": "failed", 
            "reason": reason, 
            "distance_traveled": self.total_movement
        })
        self.success_pub.publish(msg)
        self.get_logger().error(f"FAILURE: {reason}")

    def send_gps_udp(self):
        if not self.gps_received: return
        try:
            gps_data = json.dumps({
                "latitude": self.current_lat, "longitude": self.current_lon,
                "altitude": self.current_alt, "timestamp": datetime.now().isoformat()
            })
            self.udp_socket.sendto(gps_data.encode(), (self.udp_host, self.udp_port))
        except Exception:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = GoToGoalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
