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
from std_msgs.msg import String, Float64
from sensor_msgs.msg import NavSatFix
from nav2_msgs.action import NavigateToPose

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
        self.udp_send_count = 0
        
        # --- Sequential Mission State (Integrated from se.py) ---
        self.waypoints = []
        self.current_wp_index = 0
        self.waypoint_spacing = 3.0  
        self.max_retries = 1         
        self._retry_count = 0
        self._is_paused = False
        self._is_stopped = False
        self._paused_goal_gps = None

        # Best effort QoS for MAVROS sensor topics
        self.sensor_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=10
        )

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
        self.MIN_MOVEMENT = 0.5      
        self.GOAL_TOLERANCE = 1.0    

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

    def _generate_waypoints(self, start_x, start_y, goal_x, goal_y):
        """Creates intermediate points based on spacing"""
        dx = goal_x - start_x
        dy = goal_y - start_y
        total_dist = math.hypot(dx, dy)

        if total_dist < self.waypoint_spacing:
            return [(goal_x, goal_y)]

        num_segments = int(math.ceil(total_dist / self.waypoint_spacing))
        pts = []
        for i in range(1, num_segments):
            dist_from_start = i * self.waypoint_spacing
            frac = dist_from_start / total_dist
            pts.append((start_x + frac * dx, start_y + frac * dy))

        pts.append((goal_x, goal_y))
        return pts

    def _navigate_to_current_waypoint(self):
        """Pick the next point and send it to Nav2"""
        if self.current_wp_index >= len(self.waypoints):
            self.get_logger().info("✅ Sequential mission complete!")
            self.publish_success()
            return

        x, y = self.waypoints[self.current_wp_index]
        self.get_logger().info(f" Segment {self.current_wp_index + 1}/{len(self.waypoints)}: ({x:.2f}, {y:.2f})")
        self.send_goal(x, y, 0.0, self.current_heading_deg)

    # -----------------------------
    # Callbacks
    # -----------------------------

    def control_callback(self, msg):
        """
        Listens to /mission/control topic.
        MissionController publishes 'stop', 'pause', or 'start' here.

        stop  → cancel Nav2 goal immediately, clear all state, do NOT resume
        pause → cancel Nav2 goal, save GPS goal for later resume
        start → if paused, resume to saved GPS goal; otherwise ignored
        """
        try:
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

        except Exception as e:
            self.get_logger().error(f"Control callback error: {e}")
    def _handle_stop(self):
        """
        Stop: cancel active Nav2 goal, clear ALL state.
        Robot stays at current position. No resume possible after stop.
        """
        self.get_logger().info("[STOP] Stopping navigation...")

        # Clear pause state — stop overrides pause
        self._is_paused = False
        self._is_stopped = True
        self._paused_goal_gps = None
        
        # Clear waypoints so it doesn't continue
        self.waypoints = []
        self.current_wp_index = 0

        if self._goal_handle is not None:
            cancel_future = self._goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self._stop_cancel_callback)
        else:
            self.get_logger().info("[STOP] No active goal to cancel.")
            self._goal_handle = None
    def _stop_cancel_callback(self, future):
        try:
            cancel_response = future.result()
            if len(cancel_response.goals_canceling) > 0:
                self.get_logger().info("[STOP] Nav2 goal cancelled successfully.")
            else:
                self.get_logger().warn("[STOP] Nav2 cancel was rejected (goal may have already finished).")
        except Exception as e:
            self.get_logger().error(f"[STOP] Cancel callback error: {e}")
        finally:
            self._goal_handle = None
            # Reset all tracking
            self.start_pose = None
            self.last_pose = None
            self.goal_pose = None
            self.total_movement = 0.0
            self.get_logger().info("[STOP] All navigation state cleared.")
    def _handle_pause(self):
        """
        Pause: cancel active Nav2 goal but SAVE the current GPS destination.
        On 'start' command, navigation resumes to the saved GPS destination.
        """
        if self._is_paused:
            self.get_logger().warn("[PAUSE] Already paused, ignoring duplicate pause.")
            return

        if self._goal_handle is None:
            self.get_logger().warn("[PAUSE] No active goal to pause.")
            return

        self.get_logger().info("[PAUSE] Pausing navigation, saving GPS goal for resume...")
        self._is_paused = True
        self._is_stopped = False

        cancel_future = self._goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(self._pause_cancel_callback)

    def _pause_cancel_callback(self, future):
        try:
            cancel_response = future.result()
            if len(cancel_response.goals_canceling) > 0:
                self.get_logger().info(
                    f"[PAUSE] Goal cancelled. Saved GPS goal: {self._paused_goal_gps}"
                )
            else:
                self.get_logger().warn("[PAUSE] Cancel rejected — clearing pause state.")
                self._is_paused = False
                self._paused_goal_gps = None
        except Exception as e:
            self.get_logger().error(f"[PAUSE] Cancel callback error: {e}")
            self._is_paused = False
            self._paused_goal_gps = None
        finally:
            self._goal_handle = None

    def _handle_resume(self):
    # Always clear stopped flag — allows fresh waypoints after stop
        self._is_stopped = False

        if not self._is_paused:
            # Was stopped (not paused) — just unblock waypoint_callback
            # main.py will publish fresh waypoint on its own
            self.get_logger().info("[START] Stopped state cleared — ready for new waypoint.")
            return

        # Was paused — resume to saved GPS goal
        if self._paused_goal_gps is None:
            self.get_logger().warn("[RESUME] No saved GPS goal.")
            self._is_paused = False
            return

        if self._goal_handle is not None:
            self.get_logger().warn("[RESUME] Already navigating.")
            return

        if not self.gps_received or not self.heading_received:
            self.get_logger().error("[RESUME] GPS or heading not ready.")
            return

        self.get_logger().info(f"[RESUME] Resuming to: {self._paused_goal_gps}")

        goal_lat = self._paused_goal_gps['lat']
        goal_lon = self._paused_goal_gps['lon']
        goal_alt = self._paused_goal_gps['alt']

        self._is_paused = False
        self._paused_goal_gps = None

        try:
            theta_rad = math.radians(self.current_heading_deg)
            x_goal, y_goal, z_goal = gps_to_odometry(
                self.current_lat, self.current_lon, self.current_alt,
                goal_lat, goal_lon, goal_alt,
                theta_rad
            )
            self.send_goal(x_goal, y_goal, z_goal, self.current_heading_deg)
        except Exception as e:
            self.get_logger().error(f"[RESUME] GPS conversion failed: {e}")
            self.publish_failure(f"Resume error: {e}")
        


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

            # 1. Get current position from feedback (defaults to 0,0 if first time)
            curr_x, curr_y = self.last_pose if self.last_pose else (0.0, 0.0)

            # 2. Convert GPS to relative displacement (how many meters to move)
            theta_rad = math.radians(self.current_heading_deg)
            rel_x, rel_y, _ = gps_to_odometry(
                self.current_lat, self.current_lon, self.current_alt,
                goal_lat, goal_lon, goal_alt, theta_rad
            )

            # 3. Calculate the ABSOLUTE target in the map frame
            abs_goal_x = curr_x + rel_x
            abs_goal_y = curr_y + rel_y

            # 4. Generate points starting from CURRENT position to ABSOLUTE goal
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
        """Unified Result Handler with Mission Iterator"""
        try:
            result = future.result()
            status = result.status
            self._goal_handle = None

            if self._is_stopped:
                self.get_logger().info("[STOP] Navigation stopped, ignoring result.")
                return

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

    def stop_goal(self):
        if self._goal_handle is not None:
            self.get_logger().info('Canceling current goal...')
            self._goal_handle.cancel_goal_async()
        else:
            self.get_logger().info('No active goal to stop.')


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