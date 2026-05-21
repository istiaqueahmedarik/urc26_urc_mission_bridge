#!/usr/bin/env python3
import argparse
import socket
import sys

def main():
    p = argparse.ArgumentParser(description='Send a short message to an IP/port via UDP or TCP')
    p.add_argument('--ip', default='192.168.68.112', help='Destination IP (default: 192.168.68.112)')
    p.add_argument('--port', type=int, default=9000, help='Destination port (default: 9000)')
    p.add_argument('--message', default='Hello from sender', help='Message to send')
    p.add_argument('--proto', choices=['udp', 'tcp'], default='udp', help='Protocol to use (udp or tcp)')
    args = p.parse_args()

    data = args.message.encode('utf-8')

    if args.proto == 'udp':
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.sendto(data, (args.ip, args.port))
            print(f"Sent {len(data)} bytes to {args.ip}:{args.port} over UDP")
        except Exception as e:
            print('Error sending UDP:', e)
            sys.exit(1)
        finally:
            s.close()
    else:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.settimeout(5)
            s.connect((args.ip, args.port))
            s.sendall(data)
            print(f"Sent {len(data)} bytes to {args.ip}:{args.port} over TCP")
        except Exception as e:
            print('Error sending TCP:', e)
            sys.exit(1)
        finally:
            s.close()

if __name__ == '__main__':
    main()
