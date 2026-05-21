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
        self.udp_host = '192.168.2.100'  # Change to your receiver's IP
        self.udp_port = 5005              # Change to your receiver's port
        self.udp_send_count = 0

        # Best effort QoS for MAVROS sensor topics only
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

        self.get_logger().info(' Initializing GoToGoalNode...')
        self.create_timer(2.0, self.check_nav2_ready)
        
        # Current GPS position from MAVROS
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_alt = 0.0
        self.gps_received = False
        self.gps_sub = self.create_subscription(
            NavSatFix,
            '/converted_gps',
            self.gps_callback,
            self.sensor_qos
        )
        
        # Heading from MAVROS
        self.current_heading_deg = 0.0
        self.heading_received = False
        self.heading_sub = self.create_subscription(
            Float64, 
            '/mavros/global_position/compass_hdg',
            self.heading_callback, 
            self.sensor_qos
        )

        # Waypoint subscriber
        self.waypoint_sub = self.create_subscription(
            String, '/mission/waypoint', self.waypoint_callback, 10
        )

        # Success publisher
        self.success_pub = self.create_publisher(
            String, '/mission/reached_waypoint', 10
        )

        # Movement tracking variables
        self.start_pose = None
        self.last_pose = None
        self.goal_pose = None
        self.total_movement = 0.0
        self.MIN_MOVEMENT = 0.5      # meters, robot must move at least this much
        self.GOAL_TOLERANCE = 1.0    # meters, acceptable distance to goal
        self.MAX_GOAL_WAIT_TIME = 60.0  # seconds, max wait for goal completion

        # Timer for continuous UDP sending (every 1 second)
        self.create_timer(1.0, self.send_gps_udp)
        
        self.get_logger().info('GoToGoalNode initialized successfully')

    # -----------------------------
    # Check Nav2 ready (non-blocking background)
    # -----------------------------
    def check_nav2_ready(self):
        if not self._nav2_ready and self._action_client.server_is_ready():
            self._nav2_ready = True
            self.get_logger().info('Nav2 action server READY')
        elif not self._nav2_ready and self._nav2_check_count % 10 == 0:
            self.get_logger().warn(' Waiting for Nav2 action server...')
        self._nav2_check_count += 1

    # -----------------------------
    # GPS callback from MAVROS
    # -----------------------------
    def gps_callback(self, msg):
        """Receives current GPS position from MAVROS"""
        try:
            self.current_lat = msg.latitude
            self.current_lon = msg.longitude
            self.current_alt = msg.altitude
            
            if not self.gps_received:
                self.gps_received = True
                # self.get_logger().info(
                #     f"GPS CONNECTED: lat={self.current_lat:.6f}°, lon={self.current_lon:.6f}°"
                # )
            
            # Log every GPS update
            # self.get_logger().info(
            #     f" GPS: lat={self.current_lat:.6f}°, lon={self.current_lon:.6f}°, alt={self.current_alt:.2f}m"
            # )
        except Exception as e:
            self.get_logger().error(f"GPS callback error: {e}")

    # -----------------------------
    # Timer callback to send GPS via UDP
    # -----------------------------
    def send_gps_udp(self):
        """Send GPS data via UDP every 1 second"""
        if not self.gps_received:
            return
            
        try:
            gps_data = json.dumps({
                "latitude": self.current_lat,
                "longitude": self.current_lon,
                "altitude": self.current_alt,
                "heading": self.current_heading_deg if self.heading_received else 0.0,
                "timestamp": datetime.now().isoformat()
            })
            
            self.udp_socket.sendto(gps_data.encode(), (self.udp_host, self.udp_port))
            self.udp_send_count += 1
            
            # Log every send to show it's working
            # self.get_logger().info(f"UDP sent #{self.udp_send_count}: {gps_data}")
        
        except socket.error as e:
            self.get_logger().error(f"UDP send error: {e}")

    # -----------------------------
    # Heading callback from MAVROS
    # -----------------------------
    def heading_callback(self, msg):
        """Receives heading in degrees (0-360) from compass"""
        try:
            self.current_heading_deg = msg.data % 360.0  # Ensure 0-360 range
            
            if not self.heading_received:
                self.heading_received = True
                # self.get_logger().info(f"Heading CONNECTED: {self.current_heading_deg:.1f}°")
            
            # Log every heading update
            # self.get_logger().info(f"Heading: {self.current_heading_deg:.1f}°")
        except Exception as e:
            self.get_logger().error(f"Heading callback error: {e}")

    # -----------------------------
    # Waypoint subscriber callback
    # -----------------------------
    def waypoint_callback(self, msg):
        """Process waypoint navigation requests"""
        # Check if GPS and heading are available
        if not self.gps_received:
            self.get_logger().warn("GPS not ready, skipping waypoint")
            return
        if not self.heading_received:
            self.get_logger().warn("Heading not ready, skipping waypoint")
            return
        
        # Check if already navigating
        if self._goal_handle is not None:
            self.get_logger().warn("Already navigating, ignoring new waypoint")
            return

        try:
            waypoint_data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Invalid waypoint JSON: {e}")
            self.publish_failure(f"Invalid JSON: {e}")
            return
        
        # Extract goal GPS
        try:
            ending = waypoint_data.get('ending', {})
            goal_lat = float(ending.get('latitude', 0.0))
            goal_lon = float(ending.get('longitude', 0.0))
            goal_alt = float(ending.get('altitude', 0.0))
            
            if goal_lat == 0.0 or goal_lon == 0.0:
                raise ValueError("Invalid goal coordinates")
        except (ValueError, TypeError) as e:
            self.get_logger().error(f"Invalid waypoint data: {e}")
            self.publish_failure(f"Invalid coordinates: {e}")
            return

        # self.get_logger().info(
        #     f" New waypoint received:\n"
        #     f"  Current: ({self.current_lat:.6f}°, {self.current_lon:.6f}°)\n"
        #     f"  Goal: ({goal_lat:.6f}°, {goal_lon:.6f}°)\n"
        #     f"  Heading: {self.current_heading_deg:.1f}°"
        # )
        
        try:
            # Convert heading from degrees to radians
            theta_rad = math.radians(self.current_heading_deg)
            
            # GPS to odometry conversion
            x_goal, y_goal, z_goal = gps_to_odometry(
                self.current_lat, self.current_lon, self.current_alt,
                goal_lat, goal_lon, goal_alt,
                theta_rad
            )
            
            distance = math.hypot(x_goal, y_goal)
            
            self.get_logger().info(
                f"GPS conversion complete:\n"
                f"  Relative goal: ({x_goal:.2f}m, {y_goal:.2f}m, {z_goal:.2f}m)\n"
                f"  Distance: {distance:.2f}m"
            )
            
            # Send goal to Nav2 with current heading
            self.send_goal(x_goal, y_goal, z_goal, self.current_heading_deg)
            
        except Exception as e:
            self.get_logger().error(f"GPS conversion failed: {e}", exc_info=True)
            self.publish_failure(f"GPS conversion error: {e}")

    # -----------------------------
    # Send Nav2 goal
    # -----------------------------
    def send_goal(self, x: float, y: float, z: float = 0.0, yaw: float = 0.0):
        """Send navigation goal to Nav2"""
        # Validate Nav2 ready
        if not self._nav2_ready:
            self.get_logger().error('Nav2 not available, cannot send goal')
            self.publish_failure("Nav2 not ready")
            return None
        
        # Validate goal coordinates
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in [x, y, z]):
            self.get_logger().error(f"Invalid goal coordinates: x={x}, y={y}, z={z}")
            self.publish_failure("Invalid coordinates")
            return None
            
        try:
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose.header.frame_id = 'map'
            goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

            goal_msg.pose.pose.position.x = x
            goal_msg.pose.pose.position.y = y
            goal_msg.pose.pose.position.z = z

            # Convert yaw (heading in degrees) to quaternion for Z-axis rotation
            yaw_rad = math.radians(yaw)
            goal_msg.pose.pose.orientation.x = 0.0
            goal_msg.pose.pose.orientation.y = 0.0
            goal_msg.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
            goal_msg.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

            self.get_logger().info(f'Goal: x={x:.2f}m, y={y:.2f}m, z={z:.2f}m, heading={yaw:.1f}°')

            # Reset tracking
            self.start_pose = None
            self.last_pose = None
            self.goal_pose = (x, y)
            self.total_movement = 0.0

            send_goal_future = self._action_client.send_goal_async(
                goal_msg, feedback_callback=self.feedback_callback
            )
            send_goal_future.add_done_callback(self.goal_response_callback)
            return send_goal_future
            
        except Exception as e:
            self.get_logger().error(f"Failed to send goal: {e}", exc_info=True)
            self.publish_failure(f"Goal send error: {e}")
            return None

    # -----------------------------
    # Nav2 goal response
    # -----------------------------
    def goal_response_callback(self, future):
        """Handle goal acceptance/rejection"""
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().error(' Goal rejected by Nav2')
                self.publish_failure("Goal rejected")
                return
            
            self.get_logger().info('Goal accepted by Nav2')
            self._goal_handle = goal_handle
            
            get_result_future = goal_handle.get_result_async()
            get_result_future.add_done_callback(self.get_result_callback)
        except Exception as e:
            self.get_logger().error(f"Goal response error: {e}")
            self.publish_failure(f"Goal response error: {e}")

    # -----------------------------
    # Nav2 feedback callback
    # -----------------------------
    def feedback_callback(self, feedback_msg):
        """Monitor robot progress during navigation"""
        try:
            if not feedback_msg or not feedback_msg.feedback:
                return
                
            pos = feedback_msg.feedback.current_pose.pose.position
            current = (pos.x, pos.y)

            if self.start_pose is None:
                self.start_pose = current
                self.last_pose = current
                self.get_logger().info(f' Navigation started from: ({current[0]:.2f}, {current[1]:.2f})')
                return

            dx = current[0] - self.last_pose[0]
            dy = current[1] - self.last_pose[1]
            step_distance = math.hypot(dx, dy)
            
            if step_distance > 0.01:  # Only accumulate significant movements
                self.total_movement += step_distance
                self.last_pose = current
                
                if self.total_movement % 5 < 0.1:  # Log every 5m
                    self.get_logger().info(
                        f'Progress: ({current[0]:.2f}, {current[1]:.2f}) | Moved: {self.total_movement:.2f}m'
                    )
        except Exception as e:
            self.get_logger().error(f"Feedback error: {e}")

    # -----------------------------
    # Nav2 result callback
    # -----------------------------
    def get_result_callback(self, future):
        """Handle navigation result"""
        try:
            result = future.result()
            status = result.status
            self._goal_handle = None

            # Status codes: 0=UNKNOWN, 2=ACCEPTED, 4=SUCCEEDED, 5=CANCELED, 6=ABORTED
            if status == 4:  # SUCCEEDED
                self.get_logger().info(f'✓ Navigation succeeded! Moved {self.total_movement:.2f}m')
                self.publish_success()
                return

            # Navigation failed
            status_str = {0: "UNKNOWN", 2: "ACCEPTED", 4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(status, f"CODE_{status}")
            self.publish_failure(f"Navigation {status_str}")
            
        except Exception as e:
            self.get_logger().error(f"Result callback error: {e}")
            self.publish_failure(f"Result error: {e}")
        finally:
            # Validation checks (if succeeded)
            if self.total_movement < self.MIN_MOVEMENT:
                self.publish_failure(f"Insufficient movement: {self.total_movement:.2f}m < {self.MIN_MOVEMENT}m")
                return

            if self.last_pose and self.goal_pose:
                goal_error = math.hypot(
                    self.last_pose[0] - self.goal_pose[0],
                    self.last_pose[1] - self.goal_pose[1]
                )
                if goal_error > self.GOAL_TOLERANCE:
                    self.publish_failure(f"Goal not reached: error={goal_error:.2f}m")

    # -----------------------------
    # Publish success
    # -----------------------------
    def publish_success(self):
        """Publish successful navigation completion"""
        try:
            msg = String()
            msg.data = json.dumps({
                "status": "success",
                "message": "Navigation completed successfully",
                "distance_traveled": self.total_movement,
                "timestamp": datetime.now().isoformat()
            })
            self.success_pub.publish(msg)
            self.get_logger().info(" SUCCESS message published")
        except Exception as e:
            self.get_logger().error(f"Publish success error: {e}")

    # -----------------------------
    # Publish failure
    # -----------------------------
    def publish_failure(self, reason):
        """Publish navigation failure"""
        try:
            msg = String()
            msg.data = json.dumps({
                "status": "failed",
                "reason": reason,
                "distance_traveled": self.total_movement,
                "timestamp": datetime.now().isoformat()
            })
            self.success_pub.publish(msg)
            self.get_logger().error(f"FAILURE: {reason}")
        except Exception as e:
            self.get_logger().error(f"Publish failure error: {e}")

    # -----------------------------
    # Stop goal
    # -----------------------------
    def stop_goal(self):
        if self._goal_handle is not None:
            self.get_logger().info('Canceling current goal...')
            self._goal_handle.cancel_goal_async()
        else:
            self.get_logger().info('No active goal to stop.')

def main(args=None):
    rclpy.init(args=args)
    node = GoToGoalNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=False)
    spin_thread.start()

    try:
        spin_thread.join()
    except KeyboardInterrupt:
        print('\n Shutting down GoToGoalNode...')
    except Exception as e:
        print(f'\n Error: {e}')
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
            print(' Shutdown complete')
        except Exception as e:
            print(f'Shutdown error: {e}')

if __name__ == '__main__':
    main()
