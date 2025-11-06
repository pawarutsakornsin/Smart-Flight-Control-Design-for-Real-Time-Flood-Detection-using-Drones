#!/usr/bin/env python3
"""
Raw uXRCE-DDS Communication Latency Test
Tests pure communication latency using a simple echo pattern with VehicleCommand
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import json
from collections import deque

from px4_msgs.msg import VehicleCommand, VehicleCommandAck

class RawUXRCELatencyTest(Node):
    def __init__(self):
        super().__init__('raw_uxrce_latency_test')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Use VehicleCommand -> VehicleCommandAck for pure communication test
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            qos_profile
        )

        self.command_ack_sub = self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack',
            self.command_ack_callback,
            qos_profile
        )

        self.pending_commands = {}  # command_id -> (send_time, command_type)
        self.latency_measurements = []
        self.command_counter = 1000  # Start from 1000 for easy identification

        print("🚀 Raw uXRCE-DDS Communication Latency Test")
        print("Uses VehicleCommand -> VehicleCommandAck for pure communication measurement")
        print("This bypasses controller cycles and measures raw message round-trip time.\n")

    def command_ack_callback(self, msg):
        receipt_time = time.time()
        command_id = msg.command
        
        if command_id in self.pending_commands:
            send_time, command_type = self.pending_commands[command_id]
            latency_ms = (receipt_time - send_time) * 1000
            
            self.latency_measurements.append({
                'command_id': int(command_id),
                'command_type': command_type,
                'sent_time': send_time,
                'receipt_time': receipt_time,
                'latency_ms': latency_ms,
                'ack_result': msg.result,
                'ack_timestamp': msg.timestamp
            })
            
            del self.pending_commands[command_id]
            
            result_str = "SUCCESS" if msg.result == 0 else f"RESULT_{msg.result}"
            print(f"✅ Command {command_id} ACK: {latency_ms:.3f}ms [{result_str}]")
        else:
            print(f"⚠️  Unexpected ACK for command {command_id}")

    def send_test_command(self, command_type=400):  # MAV_CMD_COMPONENT_ARM_DISARM = 400
        """Send a test command that will get acknowledged quickly"""
        
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds // 1000)
        msg.command = command_type
        msg.param1 = 0.0  # 0 = disarm, 1 = arm (we use 0 to avoid actual arming)
        msg.param2 = 0.0
        msg.param3 = 0.0
        msg.param4 = 0.0
        msg.param5 = 0.0
        msg.param6 = 0.0
        msg.param7 = 0.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        
        send_time = time.time()
        self.pending_commands[command_type] = (send_time, command_type)
        
        self.vehicle_command_pub.publish(msg)
        print(f"📤 Sent command {command_type} at {send_time:.6f}")
        
        self.command_counter += 1

    def send_param_request(self):
        """Send parameter request - usually gets quick response"""
        command_type = 20002  # MAV_CMD_REQUEST_PARAMETER
        
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds // 1000)
        msg.command = command_type
        msg.param1 = -1.0  # Request all parameters (or specific param index)
        msg.param2 = -1.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        
        send_time = time.time()
        self.pending_commands[command_type] = (send_time, command_type)
        
        self.vehicle_command_pub.publish(msg)
        print(f"📤 Sent param request {command_type}")

    def get_statistics(self):
        if not self.latency_measurements:
            return None
            
        latencies = [m['latency_ms'] for m in self.latency_measurements]
        
        return {
            'count': len(latencies),
            'average_ms': sum(latencies) / len(latencies),
            'min_ms': min(latencies),
            'max_ms': max(latencies),
            'pending_count': len(self.pending_commands)
        }

    def print_statistics(self):
        stats = self.get_statistics()
        
        if not stats:
            print("\n❌ No measurements yet")
            return
            
        print("\n" + "="*60)
        print("📊 RAW uXRCE-DDS LATENCY STATISTICS")
        print("="*60)
        print(f"Measurements:              {stats['count']}")
        print(f"Average latency:           {stats['average_ms']:.3f} ms")
        print(f"Minimum latency:           {stats['min_ms']:.3f} ms") 
        print(f"Maximum latency:           {stats['max_ms']:.3f} ms")
        print(f"Pending commands:          {stats['pending_count']}")
        print("="*60 + "\n")

    def save_results(self, filename):
        stats = self.get_statistics()
        
        output = {
            'statistics': stats,
            'measurements': self.latency_measurements,
            'test_info': {
                'test_type': 'raw_uxrce_dds_latency',
                'measurement_method': 'vehicle_command_ack',
                'timestamp': time.time()
            }
        }
        
        with open(filename, 'w') as f:
            json.dump(output, f, indent=2)
        
        print(f"💾 Raw latency results saved to: {filename}")

def main():
    rclpy.init()
    node = RawUXRCELatencyTest()

    import threading
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,))
    ros_thread.daemon = True
    ros_thread.start()

    print("Commands:")
    print("  c - Send arm/disarm command")
    print("  p - Send parameter request")
    print("  t - Send 10 test commands")
    print("  r - Show statistics")
    print("  w - Save results")
    print("  q - Quit\n")

    try:
        while True:
            cmd = input("Command: ").strip().lower()

            if cmd == 'c':
                node.send_test_command()

            elif cmd == 'p':
                node.send_param_request()

            elif cmd == 't':
                print("\n🧪 Sending 10 test commands...")
                for i in range(10):
                    node.send_test_command()
                    time.sleep(0.1)
                print("✅ Test complete!\n")

            elif cmd == 'r':
                node.print_statistics()

            elif cmd == 'w':
                timestamp = int(time.time())
                filename = f"raw_uxrce_latency_{timestamp}.json"
                node.save_results(filename)

            elif cmd == 'q':
                break

            else:
                print("❓ Unknown command. Use c/p/t/r/w/q\n")

    except KeyboardInterrupt:
        print("\n")
    finally:
        node.print_statistics()
        rclpy.shutdown()

if __name__ == '__main__':
    main()