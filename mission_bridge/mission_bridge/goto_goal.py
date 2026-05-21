#!/usr/bin/env python3

import json
import math
import threading
import socket
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String, Float64
from sensor_msgs.msg import NavSatFix
from nav2_msgs.action import NavigateToPose

from gps_calc import gps_to_odometry


class GoToGoalNode(Node):
    def __init__(self):
        super().__init__('go_to_goal_node')

        # UDP socket for sending GPS - ADD THIS
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_host = '192.168.68.108'  # Change to your target IP
        self.udp_port = 5005    

        #best effort qos for mavrossensor topics only

        self.sensor_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.is_paused = False
        self.pending_waypoint = None
        # Nav2 action client
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_handle = None

        self.get_logger().info('Waiting for Nav2 action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Nav2 action server available!')
        
        # Current GPS position from MAVROS
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_alt = 0.0
        self.gps_received = False
        self.gps_sub = self.create_subscription(
            NavSatFix,
            '/mavros/global_position/global',
            self.gps_callback,
            self.sensor_qos
        )
        
        # Heading from MAVROS
        self.current_heading_deg = 0.0  # Store heading in degrees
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
        # Control commands subscriber - ADD THIS
        self.control_sub = self.create_subscription(
            String, '/mission/control', self.control_callback, 10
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
        self.MIN_MOVEMENT = 0.3      # meters, robot must move at least this much
        self.GOAL_TOLERANCE = 0.5    # meters, acceptable distance to goal
    
    def handle_stop(self):
        """Cancel current goal and clear pending waypoint"""
        self.get_logger().info('STOP command received - Canceling mission')
        
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        
        self.is_paused = False
        self.pending_waypoint = None
        
        # Publish stop status
        msg = String()
        msg.data = json.dumps({
            "status": "stopped",
            "message": "Mission canceled",
            "timestamp": datetime.now().isoformat()
        })
        self.success_pub.publish(msg)
        self.get_logger().info("Mission STOPPED")

    def control_callback(self, msg):
        """Handle stop, pause, and start commands"""
        try:
            command_data = json.loads(msg.data)
            command = command_data.get('command', '').lower()
            
            if command == 'stop':
                self.handle_stop()
            elif command == 'pause':
                self.handle_pause()
            elif command == 'start':
                self.handle_start()
            else:
                self.get_logger().warn(f"Unknown command: {command}")
                
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Invalid control command JSON: {e}")

    def handle_pause(self):
        """Pause current navigation"""
        self.get_logger().info('PAUSE command received')
        
        if self._goal_handle is not None:
            # Cancel current goal
            self._goal_handle.cancel_goal_async()
            
            # Store current state for resume
            if self.goal_pose is not None:
                self.pending_waypoint = {
                    'x': self.goal_pose[0],
                    'y': self.goal_pose[1],
                    'last_position': self.last_pose
                }
                self.get_logger().info(f"Mission PAUSED at position: {self.last_pose}")
            
            self._goal_handle = None
        
        self.is_paused = True
        
        # Publish pause status
        msg = String()
        msg.data = json.dumps({
            "status": "paused",
            "message": "Mission paused",
            "timestamp": datetime.now().isoformat()
        })
        self.success_pub.publish(msg)

    def handle_start(self):
        """Resume navigation from paused state"""
        self.get_logger().info('START command received')
        
        if not self.is_paused:
            self.get_logger().warn("Mission not paused, ignoring START command")
            return
        
        self.is_paused = False
        
        # Resume to pending waypoint
        if self.pending_waypoint is not None:
            x = self.pending_waypoint['x']
            y = self.pending_waypoint['y']
            
            self.get_logger().info(f"Resuming mission to x={x:.2f}, y={y:.2f}")
            self.send_goal(x, y, 0.0)
            
            # Publish resume status
            msg = String()
            msg.data = json.dumps({
                "status": "resumed",
                "message": "Mission resumed",
                "timestamp": datetime.now().isoformat()
            })
            self.success_pub.publish(msg)
        else:
            self.get_logger().warn("No pending waypoint to resume")

    # -----------------------------
    # GPS callback from MAVROS
    # -----------------------------
    def gps_callback(self, msg):
        """Receives current GPS position from MAVROS"""
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        self.current_alt = msg.altitude
        self.gps_received = True
        self.get_logger().debug(
            f"Current GPS: lat={self.current_lat:.6f}°, lon={self.current_lon:.6f}°, alt={self.current_alt:.2f}m"
        )
        
        gps_data = json.dumps({
            "latitude": self.current_lat,
            "longitude": self.current_lon,
            "altitude": self.current_alt,
            "timestamp": datetime.now().isoformat()
        })
        
        try:
            self.udp_socket.sendto(gps_data.encode(), (self.udp_host, self.udp_port))
        except Exception as e:
            self.get_logger().error(f"Failed to send GPS via UDP: {e}")

    # -----------------------------
    # Heading callback from MAVROS
    # -----------------------------
    def heading_callback(self, msg):
        """Receives heading in degrees (0-360) from compass"""
        self.current_heading_deg = msg.data
        self.heading_received = True
        self.get_logger().debug(f"Current heading: {self.current_heading_deg:.2f}°")



     
    # -----------------------------
    # Waypoint subscriber callback
    # -----------------------------
    def waypoint_callback(self, msg):
        # Check if paused
        if self.is_paused:
            self.get_logger().warn("Mission is PAUSED - waypoint ignored. Send 'start' command to resume.")
            return
        
        # Check if GPS and heading are available from MAVROS
        if not self.gps_received:
            self.get_logger().warn("Waiting for GPS data from MAVROS...")
            return
        if not self.heading_received:
            self.get_logger().warn("Waiting for heading data from MAVROS...")
            return

        waypoint_data = json.loads(msg.data)
        
        # Only get ENDING GPS from dashboard (starting GPS comes from MAVROS)
        ending = waypoint_data.get('ending', {})
        goal_lat = float(ending.get('latitude', 0.0))
        goal_lon = float(ending.get('longitude', 0.0))
        goal_alt = float(ending.get('altitude', 0.0))

        #self.get_logger().info(
           # f"Received waypoint:\n"
           # f"  Current GPS (MAVROS): lat={self.current_lat:.6f}°, lon={self.current_lon:.6f}°, alt={self.current_alt:.2f}m\n"
           # f"  Goal GPS (Dashboard): lat={goal_lat:right now the starting gps value i will get it from the current.6f}°, #lon={goal_lon:.6f}°, alt={goal_alt:.2f}m\n"
           # f"  Current heading: {self.current_heading_deg:.2f}°"
      #  )
        
        try:
            # Convert heading from degrees to radians (gps_to_odometry expects radians)
            theta_rad = math.radians(self.current_heading_deg)
            
            # Use gps_to_odometry: converts GPS displacement to robot's body frame
            # Starting GPS from MAVROS subscription, ending GPS from dashboard
            x_goal, y_goal, z_goal = gps_to_odometry(
                self.current_lat, self.current_lon, self.current_alt,  # Current GPS from MAVROS
                goal_lat, goal_lon, goal_alt,                          # Goal GPS from dashboard
                theta_rad                                               # Heading from MAVROS (in radians)
            )
            
            # Calculate distance for logging
            distance = math.hypot(x_goal, y_goal)
            
            self.get_logger().info(
                f"✓ GPS Conversion Complete:\n"
                f"  Goal position: x={x_goal:.2f}m, y={y_goal:.2f}m, z={z_goal:.2f}m\n"
                f"  Distance: {distance:.2f}m"
            )
            
            # Send goal to Nav2
            self.send_goal(x_goal, y_goal, z_goal)
            
        except Exception as e:
            self.get_logger().error(f"GPS Conversion Error: {e}")
            self.publish_failure(f"GPS conversion failed: {e}")


    # -----------------------------
    # Send Nav2 goal
    # -----------------------------
    def send_goal(self, x: float, y: float, z: float = 0.0, yaw: float = 0.0):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = z

        # Safe orientation to avoid spinning
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = 0.0
        goal_msg.pose.pose.orientation.w = 1.0

        self.get_logger().info(f'Navigating to: x={x}, y={y}, yaw={yaw}')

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

    # -----------------------------
    # Nav2 goal response
    # -----------------------------
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return
        self.get_logger().info('Goal accepted!')
        self._goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    # -----------------------------
    # Nav2 feedback callback
    # -----------------------------
    def feedback_callback(self, feedback_msg):
        pos = feedback_msg.feedback.current_pose.pose.position
        current = (pos.x, pos.y)

        if self.start_pose is None:
            self.start_pose = current
            self.last_pose = current
            return

        dx = current[0] - self.last_pose[0]
        dy = current[1] - self.last_pose[1]
        self.total_movement += math.hypot(dx, dy)
        self.last_pose = current

        self.get_logger().info(
            f'Current position: x={current[0]:.2f}, y={current[1]:.2f}',
            throttle_duration_sec=2.0
        )

    # -----------------------------
    # Nav2 result callback
    # -----------------------------
    def get_result_callback(self, future):
        status = future.result().status

        # Nav2 success code
        if status != 4:
            self.publish_failure("Navigation failed or canceled")
            return

        # Check if robot actually moved
        if self.total_movement < self.MIN_MOVEMENT:
            self.publish_failure("Robot did not move")
            return

        # Check if robot reached goal
        if self.last_pose is None or self.goal_pose is None:
            self.publish_failure("Missing pose data")
            return

        dx = self.last_pose[0] - self.goal_pose[0]
        dy = self.last_pose[1] - self.goal_pose[1]
        goal_error = math.hypot(dx, dy)

        if goal_error > self.GOAL_TOLERANCE:
            self.publish_failure(f"Robot did not reach goal, error={goal_error:.2f} m")
            return

        # Success!
        self.publish_success()

        self._goal_handle = None

    # -----------------------------
    # Publish success
    # -----------------------------
    def publish_success(self):
        msg = String()
        msg.data = json.dumps({
            "status": "success",
            "message": "Robot moved and reached destination",
            "timestamp": datetime.now().isoformat()
        })
        self.success_pub.publish(msg)
        self.get_logger().info("Published SUCCESS message")

    # -----------------------------
    # Publish failure
    # -----------------------------
    def publish_failure(self, reason):
        msg = String()
        msg.data = json.dumps({
            "status": "failed",
            "reason": reason,
            "timestamp": datetime.now().isoformat()
        })
        self.success_pub.publish(msg)
        self.get_logger().warn(f"Published FAILURE message: {reason}")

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

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    # try:
    #     while rclpy.ok():
    #         cmd = input('Enter command (x y [yaw] / s / q): ').strip()
    #         if not cmd:
    #             continue
    #         parts = cmd.split()
    #         command = parts[0].lower()

    #         if command in ['q', 'quit', 'exit']:
    #             break
    #         elif command in ['s', 'stop']:
    #             node.stop_goal()
    #         else:
    #             try:
    #                 x = float(parts[0])
    #                 y = float(parts[1]) if len(parts) > 1 else 0.0
    #                 yaw = float(parts[2]) if len(parts) > 2 else 0.0
    #                 node.send_goal(x, y, yaw)
    #             except Exception as e:
    #                 print(f"Invalid input: {e}")
    try:
        while rclpy.ok():
            pass
    except KeyboardInterrupt:
        print('Shutting down GoToGoalNode...')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
