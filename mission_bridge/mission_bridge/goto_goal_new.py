#!/usr/bin/env python3

import json
import math
import threading
import socket
from datetime import datetime
import logging

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from std_msgs.msg import String, Float64
from sensor_msgs.msg import NavSatFix
from nav2_msgs.action import NavigateToPose
import tf2_ros

from gps_calc import gps_to_odometry

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

class GoToGoalNode(Node):
    def __init__(self):
        super().__init__('go_to_goal_node')

        # UDP socket for sending GPS
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_host = '192.168.2.100'
        self.udp_port = 5005
        
        # --- Sequential Mission State ---
        self.waypoints =[]
        self.current_wp_index = 0
        self.waypoint_spacing = 3.0  
        self.max_retries = 1         
        self._retry_count = 0

        # Best effort QoS for MAVROS sensor topics
        self.sensor_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # TF Listener (To replace stale 'last_pose' logic)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Nav2 action client
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_handle = None
        self._nav2_ready = False
        self._nav2_check_count = 0

        self.get_logger().info('Initializing GoToGoalNode...')
        self.create_timer(2.0, self.check_nav2_ready)
        
        # GPS and Heading State
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_alt = 0.0
        self.gps_received = False
        self.current_heading_deg = 0.0
        self.heading_received = False

        # Subscribers
        self.gps_sub = self.create_subscription(NavSatFix, '/converted_gps', self.gps_callback, self.sensor_qos)
        self.heading_sub = self.create_subscription(Float64, '/mavros/global_position/compass_hdg', self.heading_callback, self.sensor_qos)
        self.waypoint_sub = self.create_subscription(String, '/mission/waypoint', self.waypoint_callback, 10)
        self.control_sub = self.create_subscription(String, '/mission/control', self.control_callback, 10)

        # Publishers
        self.success_pub = self.create_publisher(String, '/mission/reached_waypoint', 10)

        # Movement tracking
        self.total_movement = 0.0
        self.last_pose = None

        # Timer for UDP sending
        self.create_timer(1.0, self.send_gps_udp)
        self.get_logger().info('GoToGoalNode initialized successfully')

    # -----------------------------
    # Logic & Helpers
    # -----------------------------

    def check_nav2_ready(self):
        if not self._nav2_ready and self._action_client.server_is_ready():
            self._nav2_ready = True
            self.get_logger().info('Nav2 action server READY')
        elif not self._nav2_ready and self._nav2_check_count % 10 == 0:
            self.get_logger().warn('Waiting for Nav2 action server...')
        self._nav2_check_count += 1

    def _get_robot_pose(self):
        """Robustly look up current robot pose in map frame using TF"""
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=Duration(seconds=1.0)
            )
            return t.transform.translation.x, t.transform.translation.y
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed, falling back to last_pose: {e}')
            return self.last_pose if self.last_pose else (0.0, 0.0)

    def _generate_waypoints(self, start_x, start_y, goal_x, goal_y):
        """Creates intermediate points and calculates orientation towards the target"""
        dx = goal_x - start_x
        dy = goal_y - start_y
        total_dist = math.hypot(dx, dy)
        
        # Orient robot towards the path
        heading_rad = math.atan2(dy, dx)
        heading_deg = math.degrees(heading_rad)

        if total_dist < self.waypoint_spacing:
            return[(goal_x, goal_y, heading_deg)]

        num_segments = int(math.ceil(total_dist / self.waypoint_spacing))
        pts =[]
        for i in range(1, num_segments):
            frac = i / num_segments
            pts.append((start_x + frac * dx, start_y + frac * dy, heading_deg))

        # Add the final goal
        pts.append((goal_x, goal_y, heading_deg))
        return pts

    def _navigate_to_current_waypoint(self):
        """Pick the next point and send it to Nav2"""
        if self.current_wp_index >= len(self.waypoints):
            self.get_logger().info("✅ Sequential mission complete!")
            self.publish_success()
            return

        x, y, yaw = self.waypoints[self.current_wp_index]
        self.get_logger().info(f" Segment {self.current_wp_index + 1}/{len(self.waypoints)}: ({x:.2f}, {y:.2f})")
        self.send_goal(x, y, 0.0, yaw)

    # -----------------------------
    # Callbacks
    # -----------------------------

    def control_callback(self, msg):
        try:
            command_data = json.loads(msg.data)
            command = command_data.get('command', '').lower()
            if command == 'stop':
                self.handle_stop()
            else:
                self.get_logger().warn(f"Unknown command: {command}")
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Invalid control command JSON: {e}")

    def handle_stop(self):
        self.get_logger().info('STOP command received - Canceling mission')
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self.waypoints =[]
        self.current_wp_index = 0
        
        msg = String()
        msg.data = json.dumps({"status": "stopped", "message": "Mission canceled", "timestamp": datetime.now().isoformat()})
        self.success_pub.publish(msg)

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
        
        if self._goal_handle is not None:
            self.get_logger().warn("Already navigating, ignoring request")
            return

        try:
            waypoint_data = json.loads(msg.data)
            ending = waypoint_data.get('ending', {})
            goal_lat = float(ending.get('latitude'))
            goal_lon = float(ending.get('longitude'))
            goal_alt = float(ending.get('altitude', 0.0))

            # 1. ACCURATE Position Lookup: Map Frame -> Base Link Frame using TF
            curr_x, curr_y = self._get_robot_pose()

           
            theta_rad = math.radians(self.current_heading_deg)
            rel_x, rel_y, _ = gps_to_odometry(
                self.current_lat, self.current_lon, self.current_alt,
                goal_lat, goal_lon, goal_alt, theta_rad
            )

            # 3. Calculate the ABSOLUTE target correctly mapped to Map Frame
            abs_goal_x = curr_x + rel_x
            abs_goal_y = curr_y + rel_y

            # 4. Generate waypoints
            self.waypoints = self._generate_waypoints(curr_x, curr_y, abs_goal_x, abs_goal_y)
            
            self.current_wp_index = 0
            self._retry_count = 0
            self._navigate_to_current_waypoint()

        except Exception as e:
            self.get_logger().error(f"Waypoint processing error: {e}")

    # -----------------------------
    # Action Handling
    # -----------------------------

    def send_goal(self, x, y, z, yaw):
        if not self._nav2_ready:
            return
            
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = float(z)

        yaw_rad = math.radians(yaw)
        goal_msg.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.publish_failure("Goal rejected")
            return
        self._goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        try:
            result = future.result()
            status = result.status
            self._goal_handle = None

            if status == 4:  # SUCCEEDED
                self.get_logger().info(f"Segment {self.current_wp_index + 1} reached.")
                self.current_wp_index += 1
                self._retry_count = 0
                self._navigate_to_current_waypoint()
            elif status == 6:  # ABORTED
                if self._retry_count < self.max_retries:
                    self._retry_count += 1
                    self.get_logger().warn(f"Retrying segment {self.current_wp_index}...")
                    self._navigate_to_current_waypoint()
                else:
                    self.publish_failure(f"Segment {self.current_wp_index} failed after retries.")
            else:
                self.publish_failure(f"Navigation ended with status {status}")
        except Exception as e:
            self.get_logger().error(f"Result callback error: {e}")

    def feedback_callback(self, feedback_msg):
        pos = feedback_msg.feedback.current_pose.pose.position
        curr = (pos.x, pos.y)
        if self.last_pose:
            self.total_movement += math.hypot(curr[0]-self.last_pose[0], curr[1]-self.last_pose[1])
        self.last_pose = curr

    def send_gps_udp(self):
        if not self.gps_received: return
        try:
            gps_data = json.dumps({
                "latitude": self.current_lat, "longitude": self.current_lon,
                "altitude": self.current_alt, "timestamp": datetime.now().isoformat()
            })
            self.udp_socket.sendto(gps_data.encode(), (self.udp_host, self.udp_port))
        except Exception as e:
            self.get_logger().error(f"UDP Error: {e}")

    def publish_success(self):
        msg = String()
        msg.data = json.dumps({"status": "success", "dist": self.total_movement})
        self.success_pub.publish(msg)

    def publish_failure(self, reason):
        msg = String()
        msg.data = json.dumps({"status": "failed", "reason": reason})
        self.success_pub.publish(msg)
        self.get_logger().error(f"FAILURE: {reason}")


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