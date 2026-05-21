import socket
import json
import threading
from rclpy.node import Node

class UDPHelper:
    def __init__(self, node: Node, port: int = 5006, sender_ip: str = None, callback=None):
        """
        UDP Helper for receiving JSON data.

        Args:
            node: ROS2 node for logging
            port: UDP port to listen on (default 5006)
            sender_ip: Expected sender IP address (None = accept from any)
            callback: Function to call when data is received -> callback(json_data, addr)
        """
        self.node = node
        self.port = port
        self.sender_ip = sender_ip
        self.callback = callback
        self.running = False

        # Create UDP socket
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.settimeout(1.0)  # allow periodic checks for self.running

        try:
            self.socket.bind(("0.0.0.0", self.port))
            self.node.get_logger().info(f"UDP socket bound to port {self.port}")
            if self.sender_ip:
                self.node.get_logger().info(f"Accepting UDP only from: {self.sender_ip}")
            else:
                self.node.get_logger().info("Accepting UDP from any IP")
        except Exception as e:
            self.node.get_logger().error(f"Failed to bind UDP socket: {e}")
            raise

        # Start listener thread handle
        self.listener_thread = None

    def start(self):
        """Start the UDP listener thread."""
        if not self.running:
            self.running = True
            self.listener_thread = threading.Thread(target=self._listen, daemon=True)
            self.listener_thread.start()
            self.node.get_logger().info("UDP listener started")

    def stop(self):
        """Stop the UDP listener and close socket."""
        self.running = False
        try:
            if self.socket:
                self.socket.close()
        except Exception as e:
            self.node.get_logger().warn(f"Error closing UDP socket: {e}")
        self.node.get_logger().info("UDP listener stopped")

    def _listen(self):
        """Internal listener loop."""
        while self.running:
            try:
                data, addr = self.socket.recvfrom(4096)  # blocks until data or timeout

                # Check sender IP if specified (skip if sender_ip is None)
                if self.sender_ip and addr[0] != self.sender_ip:
                    self.node.get_logger().warn(
                        f"Rejected UDP from {addr[0]} (expected {self.sender_ip})"
                    )
                    continue

                # Decode and parse JSON
                try:
                    json_str = data.decode('utf-8')
                    json_data = json.loads(json_str)
                except json.JSONDecodeError as e:
                    self.node.get_logger().error(f"Invalid JSON received from {addr}: {e}")
                    continue
                except Exception as e:
                    self.node.get_logger().error(f"Error decoding UDP payload from {addr}: {e}")
                    continue

                # Log and print received data
                self.node.get_logger().info(f"UDP received from {addr}: {json_data}")
                try:
                    print("----- UDP RECEIVED -----")
                    print(json.dumps(json_data, indent=2))
                    print(f"Sender IP: {addr[0]}, Sender port: {addr[1]}")
                    print("------------------------")
                except Exception:
                    pass

                # Call callback if provided
                if self.callback:
                    try:
                        self.callback(json_data, addr)
                    except Exception as e:
                        self.node.get_logger().error(f"Callback error: {e}")

            except socket.timeout:
                continue
            except OSError:
                # socket closed
                break
            except Exception as e:
                if self.running:
                    self.node.get_logger().error(f"UDP error: {e}")

    def send(self, data: dict, address: str, port: int):
        """
        Send JSON data via UDP.

        Args:
            data: Dictionary to send as JSON
            address: IP address to send to
            port: Port to send to
        """
        try:
            json_str = json.dumps(data)
            self.socket.sendto(json_str.encode('utf-8'), (address, port))
            self.node.get_logger().info(f"Sent UDP to {address}:{port}")
        except Exception as e:
            self.node.get_logger().error(f"Failed to send UDP: {e}")