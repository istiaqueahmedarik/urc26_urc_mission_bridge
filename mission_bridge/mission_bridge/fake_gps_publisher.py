#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
import math
import time

class FakeGPSPublisher(Node):
    def __init__(self):
        super().__init__('fake_gps_publisher')
        
        # Create publishers
        self.gps_pub = self.create_publisher(
            NavSatFix, 
            '/mavros/global_position/global',
            10
        )
        
        self.heading_pub = self.create_publisher(
            Float64,
            '/mavros/global_position/compass_hdg',
            10
        )
        
        # Starting GPS coordinates (example: somewhere on Earth)
        self.lat = 40.7128  # New York latitude
        self.lon = -74.0060  # New York longitude
        self.alt = 10.0  # 10 meters altitude
        
        self.heading = 0.0  # degrees
        
        # Movement parameters
        self.lat_step = 0.00001  # ~1 meter north per step
        self.lon_step = 0.00001  # ~1 meter east per step
        self.heading_step = 5.0  # 5 degrees per step
        
        # Timer to publish every 0.5 seconds (2 Hz)
        self.create_timer(0.5, self.publish_fake_data)
        
        self.get_logger().info(f"Fake GPS Publisher started at lat={self.lat}, lon={self.lon}, alt={self.alt}")

    def publish_fake_data(self):
        # Create and publish fake GPS data
        gps_msg = NavSatFix()
        gps_msg.header.stamp = self.get_clock().now().to_msg()
        gps_msg.header.frame_id = 'map'
        
        gps_msg.latitude = self.lat
        gps_msg.longitude = self.lon
        gps_msg.altitude = self.alt
        
        gps_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        
        self.gps_pub.publish(gps_msg)
        
        # Publish heading
        heading_msg = Float64()
        heading_msg.data = self.heading
        self.heading_pub.publish(heading_msg)
        
        self.get_logger().info(
            f"Published GPS: lat={self.lat:.6f}, lon={self.lon:.6f}, alt={self.alt:.2f}m, heading={self.heading:.1f}°"
        )
        
        # Update position for next publish (simulate rover moving)
        self.lat += self.lat_step
        self.lon += self.lon_step
        self.heading += self.heading_step
        
        # Keep heading in 0-360 range
        if self.heading >= 360.0:
            self.heading -= 360.0

def main(args=None):
    rclpy.init(args=args)
    node = FakeGPSPublisher()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('Shutting down Fake GPS Publisher...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
