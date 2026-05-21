import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
import socket

UDP_IP = "192.168.1.11"      # Dashboard IP
UDP_PORT = 5005           # Dashboard UDP port

class GPSUDPBridge(Node):
    def __init__(self):
        super().__init__('gps_udp_bridge')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        qos_profile = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT
        )
        self.subscription = self.create_subscription(
            NavSatFix,
            '/mavros/global_position/global',
            self.gps_callback,
            qos_profile
        )

    def gps_callback(self, msg):
        lat = msg.latitude
        lon = msg.longitude
        udp_msg = f"{lat},{lon}"
        self.sock.sendto(udp_msg.encode(), (UDP_IP, UDP_PORT))
        self.get_logger().info(f"Sent: {udp_msg}")

def main(args=None):
    rclpy.init(args=args)
    node = GPSUDPBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
