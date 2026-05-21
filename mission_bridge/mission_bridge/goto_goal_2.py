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

curPosition = (0.0,0.0)
loadingState = False

class GoToGoalNode(Node):
    def __init__(self):
        super().__init__('go_to_goal_node')

        # UDP socket for sending GPS
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_host = '192.168.2.100'
        self.udp_port = 5005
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

        # -----------------------------------------------
        # Pause / Stop state
        # -----------------------------------------------
        self._is_paused = False
        self._is_stopped = False
        # Saved GPS goal for resume (raw GPS coords, not odometry)
        self._paused_goal_gps = None   # dict: {lat, lon, alt}

        self.get_logger().info('Initializing GoToGoalNode...')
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

        # Waypoint subscriber (GPS navigation goals from MissionController)
        self.waypoint_sub = self.create_subscription(
            String, '/mission/waypoint', self.waypoint_callback, 10
        )

        # -----------------------------------------------
        # Control subscriber: listens for stop/pause/start
        # MissionController publishes here
        # -----------------------------------------------
        self.control_sub = self.create_subscription(
            String, '/mission/control', self.control_callback, 10
        )

        # Result publisher back to MissionController
        self.success_pub = self.create_publisher(
            String, '/mission/reached_waypoint', 10
        )

        # Movement tracking
        self.start_pose = None
        self.last_pose = None
        self.goal_pose = None
        self.total_movement = 0.0
        self.MIN_MOVEMENT = 0.5
        self.GOAL_TOLERANCE = 1.0
        self.MAX_GOAL_WAIT_TIME = 60.0

        # Timer for continuous UDP GPS sending (every 1 second)
        self.create_timer(1.0, self.send_gps_udp)

        self.get_logger().info('GoToGoalNode initialized successfully')

    # ------------------------------------------------
    # Check Nav2 ready
    # ------------------------------------------------
    def check_nav2_ready(self):
        if not self._nav2_ready and self._action_client.server_is_ready():
            self._nav2_ready = True
            self.get_logger().info('Nav2 action server READY')
        elif not self._nav2_ready and self._nav2_check_count % 10 == 0:
            self.get_logger().warn('Waiting for Nav2 action server...')
        self._nav2_check_count += 1

    # ------------------------------------------------
    # GPS callback
    # ------------------------------------------------
    def gps_callback(self, msg):
        try:
            self.current_lat = msg.latitude
            self.current_lon = msg.longitude
            self.current_alt = msg.altitude
            if not self.gps_received:
                self.gps_received = True
        except Exception as e:
            self.get_logger().error(f"GPS callback error: {e}")

    # ------------------------------------------------
    # UDP GPS sender
    # ------------------------------------------------
    def send_gps_udp(self):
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
        except socket.error as e:
            self.get_logger().error(f"UDP send error: {e}")

    # ------------------------------------------------
    # Heading callback
    # ------------------------------------------------
    def heading_callback(self, msg):
        try:
            self.current_heading_deg = msg.data % 360.0
            if not self.heading_received:
                self.heading_received = True
        except Exception as e:
            self.get_logger().error(f"Heading callback error: {e}")

    # ================================================
    # CONTROL CALLBACK — handles stop / pause / start
    # ================================================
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
        
    def waypoint_callback(self, msg):
        """Process waypoint navigation requests from MissionController"""

        # New waypoint = fresh mission start, clear stopped flag
        if self._is_stopped:
            self.get_logger().info("[WAYPOINT] New mission received, clearing stopped state.")
            self._is_stopped = False

        # Block new waypoints if paused (pause requires explicit resume)
        if self._is_paused:
            self.get_logger().warn("[WAYPOINT] Mission is paused, ignoring new waypoint.")
            return

        if not self.gps_received:
            self.get_logger().warn("GPS not ready, skipping waypoint")
            return
        if not self.heading_received:
            self.get_logger().warn("Heading not ready, skipping waypoint")
            return

        if self._goal_handle is not None:
            self.get_logger().warn("Already navigating, ignoring new waypoint")
            return

        try:
            waypoint_data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Invalid waypoint JSON: {e}")
            self.publish_failure(f"Invalid JSON: {e}")
            return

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

        # Save GPS goal NOW so pause can resume to it
        self._paused_goal_gps = {
            'lat': goal_lat,
            'lon': goal_lon,
            'alt': goal_alt
        }

        try:
            theta_rad = math.radians(self.current_heading_deg)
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
            global loadingState
            global curPosition
            curSendX = curPosition[0]
            curSendY = curPosition[1]
            
            fac = 2
            while (curSendX!=x_goal or curSendY!=y_goal or loadingState==True):
                if(loadingState==True):
                    continue
                if(curSendX<x_goal):
                    curSendX = curSendX + fac
                elif(curSendX>x_goal):
                    curSendX-=fac

                if(curSendY<y_goal):
                    curSendY = curSendY + fac
                elif(curSendY>y_goal):
                    curSendY-=fac
                self.send_goal(curSendX, curSendY, z_goal, self.current_heading_deg)

        except Exception as e:
            self.get_logger().error(f"GPS conversion failed: {e}", exc_info=True)
            self.publish_failure(f"GPS conversion error: {e}")

    # ------------------------------------------------
    # Send Nav2 goal
    # ------------------------------------------------
    def send_goal(self, x: float, y: float, z: float = 0.0, yaw: float = 0.0):
        if not self._nav2_ready:
            self.get_logger().error('Nav2 not available, cannot send goal')
            self.publish_failure("Nav2 not ready")
            return None

        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in [x, y, z]):
            self.get_logger().error(f"Invalid goal coordinates: x={x}, y={y}, z={z}")
            self.publish_failure("Invalid coordinates")
            return None
        





              
        try:
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose.header.frame_id = 'map'
            goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

            goal_msg.pose.pose.position.x = float(x)
            goal_msg.pose.pose.position.y = float(y)
            goal_msg.pose.pose.position.z = z

            yaw_rad = math.radians(yaw)
            goal_msg.pose.pose.orientation.x = 0.0
            goal_msg.pose.pose.orientation.y = 0.0
            goal_msg.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
            goal_msg.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

            self.get_logger().info(f'Sending goal: x={x:.2f}m, y={y:.2f}m, z={z:.2f}m, heading={yaw:.1f}°')

            # Reset tracking
            self.start_pose = None
            self.last_pose = None
            self.goal_pose = (float(x), float(y))
            self.total_movement = 0.0

            send_goal_future = self._action_client.send_goal_async(
                goal_msg, feedback_callback=self.feedback_callback
            )
            send_goal_future.add_done_callback(self.goal_response_callback)
            loadingState = True
            return send_goal_future

        except Exception as e:
            self.get_logger().error(f"Failed to send goal: {e}", exc_info=True)
            self.publish_failure(f"Goal send error: {e}")
            return None

    # ------------------------------------------------
    # Nav2 callbacks
    # ------------------------------------------------
    def goal_response_callback(self, future):
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().error('Goal rejected by Nav2')
                self.publish_failure("Goal rejected")
                return

            self.get_logger().info('Goal accepted by Nav2')
            self._goal_handle = goal_handle

            get_result_future = goal_handle.get_result_async()
            get_result_future.add_done_callback(self.get_result_callback)
        except Exception as e:
            self.get_logger().error(f"Goal response error: {e}")
            self.publish_failure(f"Goal response error: {e}")

    def feedback_callback(self, feedback_msg):
        try:
            if not feedback_msg or not feedback_msg.feedback:
                return

            pos = feedback_msg.feedback.current_pose.pose.position
            current = (pos.x, pos.y)
            global curPosition
            curPosition = current

            if self.start_pose is None:
                self.start_pose = current
                self.last_pose = current
                self.get_logger().info(f'Navigation started from: ({current[0]:.2f}, {current[1]:.2f})')
                return

            dx = current[0] - self.last_pose[0]
            dy = current[1] - self.last_pose[1]
            step_distance = math.hypot(dx, dy)

            if step_distance > 0.01:
                self.total_movement += step_distance
                self.last_pose = current

                if self.total_movement % 5 < 0.1:
                    self.get_logger().info(
                        f'Progress: ({current[0]:.2f}, {current[1]:.2f}) | Moved: {self.total_movement:.2f}m'
                    )
        except Exception as e:
            self.get_logger().error(f"Feedback error: {e}")

    def get_result_callback(self, future):
        global loadingState
        try:
            result = future.result()
            status = result.status
            self._goal_handle = None

            # If we paused/stopped mid-navigation, Nav2 returns CANCELED (5)
            # Do NOT publish failure for intentional cancel
            if status == 5:  # CANCELED
                loadingState = False
                if self._is_paused:
                    self.get_logger().info('[RESULT] Goal cancelled due to PAUSE — waiting for resume.')
                    return
                if self._is_stopped:
                    self.get_logger().info('[RESULT] Goal cancelled due to STOP — mission ended.')
                    return
                # Unintentional cancel
                self.publish_failure("Navigation CANCELED unexpectedly")
                return

            if status == 4:  # SUCCEEDED
                loadingState = False
                self.get_logger().info(f'Navigation succeeded! Moved {self.total_movement:.2f}m')
                # Clear saved GPS goal on success
                self._paused_goal_gps = None
                self.publish_success()
                return

            status_str = {
                0: "UNKNOWN", 2: "ACCEPTED",
                4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"
            }.get(status, f"CODE_{status}")
            self.publish_failure(f"Navigation {status_str}")

        except Exception as e:
            loadingState = False
            self.get_logger().error(f"Result callback error: {e}")
            self.publish_failure(f"Result error: {e}")
        finally:
            # Only run validation if navigation was not intentionally stopped/paused
            if not self._is_paused and not self._is_stopped:
                if self.total_movement < self.MIN_MOVEMENT:
                    self.publish_failure(
                        f"Insufficient movement: {self.total_movement:.2f}m < {self.MIN_MOVEMENT}m"
                    )
                    return
                if self.last_pose and self.goal_pose:
                    goal_error = math.hypot(
                        self.last_pose[0] - self.goal_pose[0],
                        self.last_pose[1] - self.goal_pose[1]
                    )
                    if goal_error > self.GOAL_TOLERANCE:
                        self.publish_failure(f"Goal not reached: error={goal_error:.2f}m")

    # ------------------------------------------------
    # Publish success / failure
    # ------------------------------------------------
    def publish_success(self):
        try:
            msg = String()
            msg.data = json.dumps({
                "status": "success",
                "message": "Navigation completed successfully",
                "distance_traveled": self.total_movement,
                "timestamp": datetime.now().isoformat()
            })
            self.success_pub.publish(msg)
            self.get_logger().info("SUCCESS message published")
        except Exception as e:
            self.get_logger().error(f"Publish success error: {e}")

    def publish_failure(self, reason):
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


def main(args=None):
    rclpy.init(args=args)
    node = GoToGoalNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=False)
    spin_thread.start()

    try:
        spin_thread.join()
    except KeyboardInterrupt:
        print('\nShutting down GoToGoalNode...')
    except Exception as e:
        print(f'\nError: {e}')
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
            print('Shutdown complete')
        except Exception as e:
            print(f'Shutdown error: {e}')


if __name__ == '__main__':
    main()
