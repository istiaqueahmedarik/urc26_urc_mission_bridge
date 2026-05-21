import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64
from std_srvs.srv import Trigger
from sensor_msgs.msg import NavSatFix
from aruco_manager_interface.srv import ArucoManager
import json
import math
from datetime import datetime
from .udp_helper import UDPHelper
from .gps_calc import gps_to_odometry


class MissionController(Node):
    def __init__(self):
        super().__init__('mission_controller')

        # -----------------------------------------------
        # Publishers
        # -----------------------------------------------
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.autonomous_status = self.create_publisher(String, '/mission/autonomous_status', 10)
        self.waypoint_pub = self.create_publisher(String, '/mission/waypoint', 10)
        self.reached_waypoint = self.create_publisher(String, '/mission/reached_waypoint', 10)
        self.control_pub = self.create_publisher(String, '/mission/control', 10)

        # -----------------------------------------------
        # Services: start, stop, pause
        # -----------------------------------------------
        self.start_service = self.create_service(
            Trigger, '/mission/start', self.start_service_callback
        )
        self.stop_service = self.create_service(
            Trigger, '/mission/stop', self.stop_service_callback
        )
        self.pause_service = self.create_service(
            Trigger, '/mission/pause', self.pause_service_callback
        )

        # Sensor QoS (BEST_EFFORT for MAVROS topics)
        self.sensor_qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # ArUco manager service client
        self.aruco_manager_client = self.create_client(ArucoManager, '/aruco_manager_service')

        # Subscribe to waypoint result from goto_goal_2
        self.waypoint_success_sub = self.create_subscription(
            String,
            '/mission/reached_waypoint',
            self.waypoint_success_callback,
            10
        )

        # -----------------------------------------------
        # GPS — NavSatFix from /converted_gps
        # FIXED: was String + json.loads() which never populated lat/lon/alt
        # -----------------------------------------------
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

        # -----------------------------------------------
        # Heading from MAVROS
        # -----------------------------------------------
        self.current_heading_deg = 0.0
        self.heading_received = False
        self.heading_sub = self.create_subscription(
            Float64,
            '/mavros/global_position/compass_hdg',
            self.heading_callback,
            self.sensor_qos
        )

        # -----------------------------------------------
        # Mission state
        # -----------------------------------------------
        self.mission_active = False
        self.mission_paused = False
        self.current_mode = "manual"
        self.detection_type = "none"
        self.current_waypoint = None
        self.waypoint_reached = False
        self.mission_start_time = None

        # -----------------------------------------------
        # UDP
        # -----------------------------------------------
        self.udp_helper = UDPHelper(
            node=self,
            port=5006,
            sender_ip="192.168.2.100",
            callback=self.process_udp_data
        )
        self.udp_helper.start()

        # Status timer (1 Hz)
        self.timer = self.create_timer(1.0, self.timer_callback)

        self.get_logger().info("Mission Controller initialized")
        self.get_logger().info("Services: /mission/start, /mission/stop, /mission/pause")
        self.get_logger().info("Control topic: /mission/control -> test_backend")

    # ================================================
    # GPS + heading callbacks
    # ================================================

    def gps_callback(self, msg):
        """
        Receives NavSatFix from /converted_gps.
        FIXED: was json.loads(msg.data) on a NavSatFix msg — always failed silently,
               leaving current_lat/lon/alt at 0.0 forever.
        """
        try:
            self.current_lat = msg.latitude
            self.current_lon = msg.longitude
            self.current_alt = msg.altitude
            if not self.gps_received:
                self.gps_received = True
                self.get_logger().info(
                    f"[GPS] Connected: lat={self.current_lat:.6f}, lon={self.current_lon:.6f}"
                )
        except Exception as e:
            self.get_logger().error(f"GPS callback error: {e}")

    def heading_callback(self, msg):
        try:
            self.current_heading_deg = msg.data % 360.0
            if not self.heading_received:
                self.heading_received = True
                self.get_logger().info(f"[HEADING] Connected: {self.current_heading_deg:.1f}°")
        except Exception as e:
            self.get_logger().error(f"Heading callback error: {e}")

    # ================================================
    # Sensor readiness check
    # ================================================

    def _check_sensors_ready(self):
        """
        Returns (ready: bool, reason: str).
        Called before any GPS-to-odometry conversion.
        """
        if not self.gps_received:
            return False, "GPS not ready — no data received on /convered_gps yet"
        if not self.heading_received:
            return False, "Heading not ready — no data received on /mavros/global_position/compass_hdg yet"
        if self.current_lat == 0.0 and self.current_lon == 0.0:
            return False, "GPS fix invalid — coordinates are (0.0, 0.0)"
        return True, "OK"

    # ================================================
    # Command execution — shared by service + UDP
    # ================================================

    def execute_start_command(self):
        if self.mission_paused:
            self.get_logger().info("[START] Resuming paused mission...")
            self.mission_paused = False
            self.mission_active = True
            self._publish_control('start')
            return True, "Mission resumed successfully"
        else:
            self.mission_active = True
            self.mission_paused = False
            self.mission_start_time = datetime.now()
            self.get_logger().info("[START] Mission STARTED")
            return True, "Mission started successfully"

    def execute_stop_command(self):
        self.get_logger().info("[STOP] Stopping mission...")
        self.mission_active = False
        self.mission_paused = False
        self.current_mode = "manual"
        self.detection_type = "none"
        self.current_waypoint = None
        self._publish_control('stop')
        return True, "Mission stopped successfully"

    def execute_pause_command(self):
        if not self.mission_active:
            self.get_logger().warn("[PAUSE] Cannot pause — no active mission")
            return False, "No active mission to pause"
        if self.mission_paused:
            self.get_logger().warn("[PAUSE] Already paused")
            return False, "Mission already paused"
        self.get_logger().info("[PAUSE] Pausing mission...")
        self.mission_paused = True
        self._publish_control('pause')
        return True, "Mission paused successfully"

    def _publish_control(self, command: str):
        msg = String()
        msg.data = command
        self.control_pub.publish(msg)
        self.get_logger().info(f"[CONTROL] Published '{command}' to /mission/control")

    # ================================================
    # Service callbacks
    # ================================================

    def start_service_callback(self, request, response):
        response.success, response.message = self.execute_start_command()
        self.get_logger().info("[SERVICE] Start triggered")
        return response

    def stop_service_callback(self, request, response):
        response.success, response.message = self.execute_stop_command()
        self.get_logger().info("[SERVICE] Stop triggered")
        return response

    def pause_service_callback(self, request, response):
        response.success, response.message = self.execute_pause_command()
        self.get_logger().info("[SERVICE] Pause triggered")
        return response

    # ================================================
    # Waypoint result from goto_goal_2
    # ================================================

    def waypoint_success_callback(self, msg):
        try:
            data = json.loads(msg.data)
            status = data.get("status", "unknown")
            self.get_logger().info(f"[WAYPOINT_CALLBACK] Status: {status}, Data: {data}")

            # Ignore cancel results from intentional pause/stop
            if status == "failed":
                reason = data.get("reason", "")
                if "CANCELED" in reason and (self.mission_paused or not self.mission_active):
                    self.get_logger().info(
                        "[WAYPOINT_CALLBACK] Ignoring cancel — intentional pause/stop."
                    )
                    return

            status_msg = String()
            status_msg.data = json.dumps({
                "timestamp": datetime.now().isoformat(),
                "mission_status": "success" if status == "success" else "failed",
                "success": status == "success",
                "reason": data.get("reason", data.get("message", "")),
                "distance_traveled": data.get("distance_traveled", 0),
                "mission_type": self.detection_type,
                "active": self.mission_active,
                "paused": self.mission_paused
            })
            self.status_pub.publish(status_msg)

            self.udp_helper.send(
                {
                    "status": "success" if status == "success" else "failed",
                    "message": data.get("message", data.get("reason", "Mission completed")),
                    "distance_traveled": data.get("distance_traveled", 0),
                    "timestamp": datetime.now().isoformat()
                },
                self.udp_helper.sender_ip, 5005
            )

        except Exception as e:
            self.get_logger().error(f"Error processing waypoint success: {e}")

    # ================================================
    # ArUco service
    # ================================================

    def call_aruco_manager_service(self, x, y, action):
        try:
            request = ArucoManager.Request()
            request.command = "aruco"
            request.x = str(x)
            request.y = str(y)
            request.action = str(action)
            future = self.aruco_manager_client.call_async(request)
            future.add_done_callback(self.aruco_manager_response_callback)
            self.get_logger().info(f"Called ArUco manager: x={x}, y={y}, action={action}")
        except Exception as e:
            self.get_logger().error(f"ArUco service call error: {e}")

    def aruco_manager_response_callback(self, future):
        try:
            response = future.result()
            success = response.success
            message = response.msg
            self.get_logger().info(f"[ARUCO_MANAGER] Success: {success}, Message: {message}")

            status_msg = String()
            status_msg.data = json.dumps({
                "timestamp": datetime.now().isoformat(),
                "mission_status": "success" if success else "failed",
                "success": success,
                "message": message,
                "mission_type": self.detection_type,
                "active": self.mission_active,
                "paused": self.mission_paused
            })
            self.status_pub.publish(status_msg)

            self.udp_helper.send(
                {"status": "success" if success else "failed",
                 "message": message,
                 "timestamp": datetime.now().isoformat()},
                self.udp_helper.sender_ip, 5005
            )
        except Exception as e:
            self.get_logger().error(f"ArUco manager response error: {e}")

    def mark_waypoint_reached(self):
        if self.current_waypoint and self.mission_active:
            reached_msg = String()
            reached_msg.data = json.dumps({
                "status": "success",
                "message": "Waypoint reached successfully",
                "waypoint": self.current_waypoint,
                "timestamp": datetime.now().isoformat()
            })
            self.reached_waypoint.publish(reached_msg)
            self.waypoint_reached = True
            self.udp_helper.send(
                {"status": "success", "message": "Waypoint reached successfully",
                 "waypoint": self.current_waypoint, "timestamp": datetime.now().isoformat()},
                self.udp_helper.sender_ip, 5005
            )
            self.get_logger().info("Waypoint reached! Published and sent UDP success")

    # ================================================
    # Status timer
    # ================================================

    def timer_callback(self):
        status_msg = String()
        status_msg.data = json.dumps({
            "timestamp": datetime.now().isoformat(),
            "status": self.current_mode,
            "active": self.mission_active,
            "paused": self.mission_paused,
            "gps_ready": self.gps_received,
            "heading_ready": self.heading_received
        })
        self.status_pub.publish(status_msg)

        if self.current_mode == "autonomous":
            auto_msg = String()
            auto_msg.data = json.dumps({
                "timestamp": datetime.now().isoformat(),
                "type": self.detection_type,
                "available_types": ["gps", "object_1", "aruco"]
            })
            self.autonomous_status.publish(auto_msg)

    # ================================================
    # UDP data processor
    # ================================================

    def process_udp_data(self, json_data, addr):
        try:
            starting = json_data.get('starting', {})
            start_lat = float(starting.get('latitude', 0.0))
            start_lon = float(starting.get('longitude', 0.0))
            start_alt = float(starting.get('altitude', 0.0))

            ending = json_data.get('ending', {})
            end_lat = float(ending.get('latitude', 0.0))
            end_lon = float(ending.get('longitude', 0.0))
            end_alt = float(ending.get('altitude', 0.0))
            use_whole_navigation = bool(json_data.get('use_whole_navigation', False))
            aruco_follow_method = str(
                json_data.get('aruco_follow_method', 'nav2' if use_whole_navigation else 'cmd_vel')
            ).lower().strip()
            if aruco_follow_method not in ('cmd_vel', 'nav2'):
                aruco_follow_method = 'cmd_vel'

            command = str(json_data.get('command', 'none')).lower().strip()
            mission_type = str(json_data.get('type', 'manual'))

            self.get_logger().info(
                f"[UDP] command={command}, type={mission_type}, "
                f"end=({end_lat:.6f}, {end_lon:.6f})"
            )

            # ---- STOP (highest priority) ----
            if command == "stop":
                command_success, command_message = self.execute_stop_command()
                self.get_logger().info("[UDP] Stop triggered")
                self._send_udp_response(addr, command, mission_type, command_success, command_message)
                return

            # ---- PAUSE ----
            if command == "pause":
                command_success, command_message = self.execute_pause_command()
                self.get_logger().info("[UDP] Pause triggered")
                self._send_udp_response(addr, command, mission_type, command_success, command_message)
                return

            # ---- START (fresh or resume) ----
            if command == "start":
                mission_type_lower = mission_type.lower()
                if mission_type_lower in ["autonomous", "gps", "object_1", "aruco"]:
                    self.current_mode = "autonomous"
                    self.detection_type = (
                        mission_type_lower
                        if mission_type_lower in ["gps", "object_1", "aruco"]
                        else "gps"
                    )
                else:
                    self.current_mode = "manual"
                    self.detection_type = "none"

                command_success, command_message = self.execute_start_command()
                self.get_logger().info("[UDP] Start triggered")

                # Only dispatch mission on fresh start
                # Resume is handled internally by goto_goal_2 via /mission/control 'start'
                if not self.mission_paused and self.current_mode == "autonomous":

                    if self.detection_type in ("gps", "aruco","object_1"):
                        waypoint_msg = String()
                        waypoint_msg.data = json.dumps({
                            "type": self.detection_type,
                            "starting": {
                                "latitude": start_lat,
                                "longitude": start_lon,
                                "altitude": start_alt
                            },
                            "ending": {
                                "latitude": end_lat,
                                "longitude": end_lon,
                                "altitude": end_alt
                            },
                            "use_whole_navigation": use_whole_navigation,
                            "aruco_follow_method": aruco_follow_method,
                            "timestamp": datetime.now().isoformat()
                        })
                        self.waypoint_pub.publish(waypoint_msg)
                        self.current_waypoint = {"starting": starting, "ending": ending}
                        self.get_logger().info(
                            f"[{self.detection_type.upper()} MISSION] "
                            f"Waypoint published to /mission/waypoint"
                        )

                    elif self.detection_type == "object_1":
                        self.get_logger().info("[OBJECT DETECTION] Waiting for implementation")

                self.get_logger().info(f"Mode: {self.current_mode}, Type: {self.detection_type}")
                self._send_udp_response(addr, command, mission_type, command_success, command_message)
                return

            # Unknown command
            self.get_logger().warn(f"[UDP] Unknown command: '{command}'")
            self._send_udp_response(addr, command, mission_type, False, f"Unknown command: {command}")

        except Exception as e:
            self.get_logger().error(f"JSON processing error: {e}")
            try:
                self.udp_helper.send(
                    {"status": "error", "message": str(e), "timestamp": datetime.now().isoformat()},
                    addr[0], 5005
                )
            except Exception:
                pass

    def _send_udp_response(self, addr, command, mission_type, success, message):
        response_data = {
            "status": "success" if success else "error",
            "message": message,
            "command": command,
            "type": mission_type,
            "mission_active": self.mission_active,
            "mission_paused": self.mission_paused,
            "gps_ready": self.gps_received,
            "heading_ready": self.heading_received,
            "timestamp": datetime.now().isoformat()
        }
        self.udp_helper.send(response_data, addr[0], 5005)

  

    def destroy_node(self):
        self.get_logger().info("Shutting down Mission Controller")
        self.udp_helper.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
