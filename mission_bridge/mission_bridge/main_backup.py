import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64
from std_srvs.srv import Trigger
from aruco_manager_interface.srv import ArucoManager
import json
from datetime import datetime
from .udp_helper import UDPHelper

class MissionController(Node):
    def __init__(self):
        super().__init__('mission_controller')
        
        # Publishers for 4 topics
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.autonomous_status = self.create_publisher(String, '/mission/autonomous_status', 10)
        self.waypoint = self.create_publisher(String, '/mission/waypoint', 10)
        self.reached_waypoint = self.create_publisher(String, '/mission/reached_waypoint', 10)
        
        # Create 3 services: start, stop, pause
        self.start_service = self.create_service(
            Trigger,
            '/mission/start',
            self.start_service_callback
        )
        self.stop_service = self.create_service(
            Trigger,
            '/mission/stop',
            self.stop_service_callback
        )
        self.pause_service = self.create_service(
            Trigger,
            '/mission/pause',
            self.pause_service_callback
        )
        
        # ArUco manager service client (call external service from groupmate)
        self.aruco_manager_client = self.create_client(ArucoManager, '/aruco_manager_service')
        
        # Subscribe to waypoint success from goto_goal_2 for GPS missions
        self.waypoint_success_sub = self.create_subscription(
            String,
            '/mission/reached_waypoint',
            self.waypoint_success_callback,
            10
        )
        
        # Current GPS for conversion
        self.current_lat = 0.0
        self.current_lon = 0.0
        self.current_alt = 0.0
        self.gps_sub = self.create_subscription(
            String,
            '/zed/zed_node/pose/fused_fix',
            self.gps_callback,
            10
        )
        
        # Mission state
        self.mission_active = False
        self.mission_paused = False
        self.current_mode = "manual"  # manual or autonomous
        self.detection_type = "none"  # gps, object_detection, aruco
        self.current_waypoint = None  # Store current waypoint
        self.waypoint_reached = False  # Track if waypoint reached
        self.mission_start_time = None  # Track when mission started
        
        # UDP setup - Listen on port 5006, accept from UI at 192.168.68.112
        self.udp_helper = UDPHelper(
            node=self,
            port=5006, #this is my port 
            sender_ip="192.168.2.100", # jar pc teh gui cholbe tar ip
            callback=self.process_udp_data
        )
        self.udp_helper.start()
        
        # Timer for periodic status updates (1 Hz)
        self.timer = self.create_timer(1.0, self.timer_callback)
        
        self.get_logger().info("Mission Controller initialized")
        self.get_logger().info("Services: /mission/start, /mission/stop, /mission/pause")
        self.get_logger().info("Listening for UDP on port 5006")
        self.get_logger().info("Publishing on 4 topics: status, autonomous_status, waypoint, reached_waypoint")
    
    def execute_start_command(self):
        """Execute start command - shared by service and UDP"""
        self.mission_active = True
        self.mission_paused = False
        self.mission_start_time = datetime.now()
        self.get_logger().info("Mission STARTED")
        return True, "Mission started successfully"
    
    def heading_callback(self, msg):
        """Subscribe to heading updates for GPS conversion"""
        self.current_heading_deg = msg.data % 360.0
    
    def gps_callback(self, msg):
        """Subscribe to current GPS position for conversion"""
        try:
            data = json.loads(msg.data)
            self.current_lat = data.get('latitude', 0.0)
            self.current_lon = data.get('longitude', 0.0)
            self.current_alt = data.get('altitude', 0.0)
        except:
            pass
    
    def execute_stop_command(self):
        """Execute stop command - shared by service and UDP"""
        self.mission_active = False
        self.mission_paused = False
        self.current_mode = "manual"
        self.detection_type = "none"
        self.get_logger().info("Mission STOPPED")
        return True, "Mission stopped successfully"
    
    def execute_pause_command(self):
        """Execute pause/resume command - shared by service and UDP"""
        if self.mission_active:
            self.mission_paused = not self.mission_paused
            status = "paused" if self.mission_paused else "resumed"
            self.get_logger().info(f"Mission {status.upper()}")
            return True, f"Mission {status} successfully"
        else:
            self.get_logger().warn("Cannot pause - no active mission")
            return False, "No active mission to pause"
    
    def start_service_callback(self, request, response):
        """Service callback to start mission"""
        response.success, response.message = self.execute_start_command()
        self.get_logger().info("[SERVICE] Start triggered")
        return response
    
    def stop_service_callback(self, request, response):
        """Service callback to stop mission"""
        response.success, response.message = self.execute_stop_command()
        self.get_logger().info("[SERVICE] Stop triggered")
        return response
    
    def pause_service_callback(self, request, response):
        """Service callback to pause/resume mission"""
        response.success, response.message = self.execute_pause_command()
        self.get_logger().info("[SERVICE] Pause triggered")
        return response
    
    def waypoint_success_callback(self, msg):
        """Receive waypoint success from goto_goal_2 GPS mission"""
        try:
            data = json.loads(msg.data)
            status = data.get("status", "unknown")
            
            self.get_logger().info(f"[WAYPOINT_CALLBACK] Status: {status}, Data: {data}")
            
            # Publish mission result to status topic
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
            
            # Send result back to GUI via UDP
            response_data = {
                "status": "success" if status == "success" else "failed",
                "message": data.get("message", data.get("reason", "Mission completed")),
                "distance_traveled": data.get("distance_traveled", 0),
                "timestamp": datetime.now().isoformat()
            }
            self.udp_helper.send(response_data, self.udp_helper.sender_ip, 5005)
            self.get_logger().info("Published mission result to status topic and sent to GUI")
            
        except Exception as e:
            self.get_logger().error(f"Error processing waypoint success: {e}")

    def call_aruco_manager_service(self, x, y, action):
        """
        Call aruco_manager service with correct service type
        
        Request format: command (str), x (str), y (str), action (str)
        Response format: success (bool), msg (str)
        """
        try:
            # Create request with correct service message type
            request = ArucoManager.Request()
            request.command = "goto"
            request.x = str(x)
            request.y = str(y)
            request.action = str(action)
            
            # Call service without blocking wait
            future = self.aruco_manager_client.call_async(request)
            future.add_done_callback(self.aruco_manager_response_callback)
            
            self.get_logger().info(
                f"Called ArUco manager: command=goto, x={x}, y={y}, action={action}"
            )
        except Exception as e:
            self.get_logger().error(f"ArUco service call error: {e}")
    def aruco_manager_response_callback(self, future):
        """Handle response from external aruco_manager service"""
        try:
            response = future.result()
            success = response.success
            message = response.msg
            
            self.get_logger().info(
                f"[ARUCO_MANAGER] Success: {success}, Message: {message}"
            )
            
            # Publish mission result to status topic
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
            
            # Send response back to GUI via UDP
            response_data = {
                "status": "success" if success else "failed",
                "message": message,
                "timestamp": datetime.now().isoformat()
            }
            self.udp_helper.send(response_data, self.udp_helper.sender_ip, 5005)
            self.get_logger().info("Published ArUco result to status topic and sent to GUI")
            
        except Exception as e:
            self.get_logger().error(f"ArUco manager response error: {e}")
    def mark_waypoint_reached(self):
        """Call this method when waypoint is reached (e.g., from navigation node)"""
        if self.current_waypoint and self.mission_active:
            # Topic 4: Reached waypoint - publish success
            reached_msg = String()
            reached_msg.data = json.dumps({
                "status": "success",
                "message": "Waypoint reached successfully",
                "waypoint": self.current_waypoint,
                "timestamp": datetime.now().isoformat()
            })
            self.reached_waypoint.publish(reached_msg)
            self.waypoint_reached = True
            self.get_logger().info("Waypoint reached! Published success message")
            
            # Send UDP success message back to sender
            success_data = {
                "status": "success",
                "message": "Waypoint reached successfully",
                "waypoint": self.current_waypoint,
                "timestamp": datetime.now().isoformat()
            }
            self.udp_helper.send(success_data, self.udp_helper.sender_ip, 5005)
            self.get_logger().info("Sent UDP success message")
    
    def timer_callback(self):
        """Called every 1 second - publishes current status"""
        # Topic 1: Status (manual or autonomous)
        status_msg = String()
        status_msg.data = json.dumps({
            "timestamp": datetime.now().isoformat(),
            "status": self.current_mode,  # "manual" or "autonomous"
            "active": self.mission_active,
            "paused": self.mission_paused
        })
        self.status_pub.publish(status_msg)
        
        # Topic 2: Autonomous status (gps, object_detection, aruco) - only if autonomous
        if self.current_mode == "autonomous":
            auto_msg = String()
            auto_msg.data = json.dumps({
                "timestamp": datetime.now().isoformat(),
                "type": self.detection_type,  # "gps", "object_detection", or "aruco"
                "available_types": ["gps", "object_detection", "aruco"]
            })
            self.autonomous_status.publish(auto_msg)
    
    def process_udp_data(self, json_data, addr):
        """
        Process incoming UDP JSON data
        
        Expected JSON format:
        {
            "starting": {
                "latitude": float,
                "longitude": float,
                "altitude": float
            },
            "ending": {
                "latitude": float,
                "longitude": float,
                "altitude": float
            },
            "command": "start"|"stop"|"pause",
            "type": "manual"|"autonomous"|"gps"|"object_detection"|"aruco"
        }
        """
        try:
            # Extract starting coordinates
            starting = json_data.get('starting', {})
            start_lat = starting.get('latitude', 0.0)
            start_lon = starting.get('longitude', 0.0)
            start_alt = starting.get('altitude', 0.0)
            
            # Extract ending coordinates
            ending = json_data.get('ending', {})
            end_lat = ending.get('latitude', 0.0)
            end_lon = ending.get('longitude', 0.0)
            end_alt = ending.get('altitude', 0.0)
            x= end_lat
            y=end_lon
            z=end_alt
            self.get_logger().info(f"Received waypoint: x={x}, y={y}, z={z}")
            
            # Extract command and type
            command = json_data.get('command', 'none')
            mission_type = json_data.get('type', 'manual')
            
            # Topic 3: Waypoint - Publish waypoint GPS coordinates
            waypoint_msg = String()
            waypoint_msg.data = json.dumps({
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
                "timestamp": datetime.now().isoformat()
            })
            self.waypoint.publish(waypoint_msg)
            self.current_waypoint = {"starting": starting, "ending": ending}
            self.get_logger().info(f"Published waypoint data")
            
            # Handle type (manual or autonomous modes) - normalize to lowercase
            mission_type_lower = mission_type.lower()
            if mission_type_lower in ["autonomous", "gps", "object_detection", "aruco"]:
                self.current_mode = "autonomous"
                
                # If specific detection type is provided
                if mission_type_lower in ["gps", "object_detection", "aruco"]:
                    self.detection_type = mission_type_lower
                else:
                    self.detection_type = "gps"  # Default autonomous mode
                
                # Route to appropriate mission type
                if self.detection_type == "gps":
                    self.get_logger().info("[GPS MISSION] Triggered - goto_goal_2.py will auto-start")
                    # goto_goal_2.py subscribes to /mission/waypoint, so it auto-starts
                    
                elif self.detection_type == "aruco":
                    self.get_logger().info("[ARUCO MISSION] Triggering ArUco manager service")
                    # Send dashboard coordinates directly to aruco_manager
                    try:
                        x = str(round(float(end_lat), 2))
                        y = str(round(float(end_lon), 2))
                        action = json_data.get("action", "start")
                        
                        self.call_aruco_manager_service(x, y, action)
                        
                        # Publish status
                        status_msg = String()
                        status_msg.data = json.dumps({
                            "status": "aruco_started",
                            "x": x,
                            "y": y,
                            "action": action
                        })
                        self.status_pub.publish(status_msg)
                        self.get_logger().info(f" ArUco mission started with coordinates x={x}, y={y}")
                    except Exception as e:
                        self.get_logger().error(f"ArUco mission start failed: {e}")
                        status_msg = String()
                        status_msg.data = json.dumps({"status": "error", "message": str(e)})
                        self.status_pub.publish(status_msg)
                    
                elif self.detection_type == "object_detection":
                    self.get_logger().info("[OBJECT DETECTION MISSION] Waiting for implementation")
                    # Future: Add object detection service call here
                
                self.get_logger().info(f"Mode set to: {self.current_mode}, Type: {self.detection_type}")
            else:
                self.current_mode = "manual"
                self.detection_type = "none"
                self.get_logger().info(f"Mode set to: {self.current_mode}")
                
            # Handle commands (start, stop, pause) using shared execution methods
            command_success = False
            command_message = ""
            
            if command == "start":
                command_success, command_message = self.execute_start_command()
                self.get_logger().info("[UDP] Start triggered")
            elif command == "stop":
                command_success, command_message = self.execute_stop_command()
                self.get_logger().info("[UDP] Stop triggered")
            elif command == "pause":
                command_success, command_message = self.execute_pause_command()
                self.get_logger().info("[UDP] Pause triggered")
                
            self.get_logger().info(
                f"Processed: command={command}, type={mission_type}, detection={self.detection_type}"
            )
            
            # Send success response back via UDP
            response_data = {
                "status": "success" if command_success else "error",
                "message": command_message if command_message else f"Mission command '{command}' processed",
                "command": command,
                "type": mission_type,
                "mission_active": self.mission_active,
                "mission_paused": self.mission_paused,
                "timestamp": datetime.now().isoformat()
            }
            
            # Send to the sender's address and port 5005
            self.udp_helper.send(response_data, addr[0], 5005)
            
        except Exception as e:
            self.get_logger().error(f"JSON processing error: {e}")
            
            # Send error response back via UDP
            error_response = {
                "status": "error",
                "message": f"Failed to process mission: {str(e)}",
                "timestamp": datetime.now().isoformat()
            }
            
            try:
                self.udp_helper.send(error_response, addr[0], 5005)
            except:
                pass
    
    def destroy_node(self):
        """Cleanup when node is destroyed"""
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
