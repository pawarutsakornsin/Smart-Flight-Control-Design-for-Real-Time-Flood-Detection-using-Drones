#!/usr/bin/env python3
"""
Hardware Communication Latency Test
Optimized for real PX4 hardware testing (wired vs wireless)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import json
import sys
from collections import deque

from px4_msgs.msg import VehicleCommand, VehicleCommandAck, VehicleStatus

class HardwareLatencyTest(Node):
    def __init__(self):
        super().__init__('hardware_latency_test')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publishers
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            qos_profile
        )

        # Subscribers
        self.command_ack_sub = self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack',
            self.command_ack_callback,
            qos_profile
        )
        
        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status',
            self.vehicle_status_callback,
            qos_profile
        )

        # Test state
        self.pending_commands = {}  # command_id -> (send_time, command_type)
        self.latency_measurements = []
        self.command_sequence = 1000
        self.connection_verified = False
        self.px4_armed = False
        
        # Statistics
        self.total_sent = 0
        self.total_acked = 0
        self.timeouts = 0
        
        # Connection monitoring
        self.last_status_time = 0
        self.connection_stable = False

        print("🔧 Hardware Communication Latency Test")
        print("="*60)
        print("This test measures communication latency to real PX4 hardware.")
        print("Supports both wired (USB/UART) and wireless (telemetry) connections.")
        print("="*60 + "\n")

    def vehicle_status_callback(self, msg):
        """Monitor PX4 connection and status"""
        self.last_status_time = time.time()
        self.connection_verified = True
        self.px4_armed = msg.arming_state == 2  # ARMING_STATE_ARMED
        
        if not self.connection_stable:
            self.connection_stable = True
            print("✅ PX4 connection established!")
            print(f"   Armed: {'Yes' if self.px4_armed else 'No'}")
            print(f"   System ID: {msg.system_id}")
            print(f"   Component ID: {msg.component_id}\n")

    def command_ack_callback(self, msg):
        """Process command acknowledgments"""
        receipt_time = time.time()
        command_id = msg.command
        
        if command_id in self.pending_commands:
            send_time, command_type, seq = self.pending_commands[command_id]
            latency_ms = (receipt_time - send_time) * 1000
            
            self.latency_measurements.append({
                'sequence': seq,
                'command_id': int(command_id),
                'command_type': command_type,
                'sent_time': send_time,
                'receipt_time': receipt_time,
                'latency_ms': latency_ms,
                'ack_result': msg.result,
                'ack_timestamp': msg.timestamp
            })
            
            del self.pending_commands[command_id]
            self.total_acked += 1
            
            result_str = self._get_result_string(msg.result)
            print(f"✅ #{seq} ACK: {latency_ms:.2f}ms [{result_str}]")
        else:
            print(f"⚠️  Unexpected ACK for command {command_id}")

    def _get_result_string(self, result):
        """Convert MAV_RESULT to readable string"""
        results = {
            0: "SUCCESS",
            1: "TEMPORARILY_REJECTED", 
            2: "DENIED",
            3: "UNSUPPORTED",
            4: "FAILED",
            5: "IN_PROGRESS"
        }
        return results.get(result, f"UNKNOWN_{result}")

    def send_ping_command(self):
        """Send a lightweight ping command"""
        if not self.connection_verified:
            print("❌ No PX4 connection detected. Check setup.")
            return
            
        command_id = 400  # MAV_CMD_COMPONENT_ARM_DISARM
        
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds // 1000)
        msg.command = command_id
        msg.param1 = -1.0  # Invalid value = ping without action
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
        self.command_sequence += 1
        self.pending_commands[command_id] = (send_time, command_id, self.command_sequence)
        self.total_sent += 1
        
        self.vehicle_command_pub.publish(msg)
        print(f"📤 Sent ping #{self.command_sequence}")

    def send_heartbeat_request(self):
        """Send heartbeat request - usually gets quick response"""
        if not self.connection_verified:
            print("❌ No PX4 connection detected.")
            return
            
        command_id = 511  # MAV_CMD_REQUEST_MESSAGE
        
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds // 1000)
        msg.command = command_id
        msg.param1 = 0.0  # HEARTBEAT message ID
        msg.param2 = 0.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        
        send_time = time.time()
        self.command_sequence += 1
        self.pending_commands[command_id] = (send_time, command_id, self.command_sequence)
        self.total_sent += 1
        
        self.vehicle_command_pub.publish(msg)
        print(f"📤 Sent heartbeat request #{self.command_sequence}")

    def cleanup_timeouts(self, timeout_seconds=3.0):
        """Remove commands that haven't been acknowledged"""
        current_time = time.time()
        timed_out = []
        
        for cmd_id, (send_time, cmd_type, seq) in self.pending_commands.items():
            if current_time - send_time > timeout_seconds:
                timed_out.append(cmd_id)
                
        for cmd_id in timed_out:
            del self.pending_commands[cmd_id]
            self.timeouts += 1
            print(f"⏰ Command timeout (#{self.pending_commands.get(cmd_id, ['?', '?', '?'])[2]})")

    def check_connection(self):
        """Check if PX4 connection is active"""
        if time.time() - self.last_status_time > 2.0:
            self.connection_stable = False
            print("⚠️  PX4 connection lost - check Micro-XRCE-DDS Agent")
            return False
        return True

    def get_statistics(self):
        """Calculate comprehensive statistics"""
        if not self.latency_measurements:
            return None
            
        latencies = [m['latency_ms'] for m in self.latency_measurements]
        
        # Calculate percentiles
        sorted_latencies = sorted(latencies)
        n = len(sorted_latencies)
        p50 = sorted_latencies[n//2]
        p95 = sorted_latencies[int(n*0.95)] if n > 20 else sorted_latencies[-1]
        p99 = sorted_latencies[int(n*0.99)] if n > 100 else sorted_latencies[-1]
        
        return {
            'count': len(latencies),
            'total_sent': self.total_sent,
            'total_acked': self.total_acked,
            'timeouts': self.timeouts,
            'success_rate': (self.total_acked / self.total_sent * 100) if self.total_sent > 0 else 0,
            'average_ms': sum(latencies) / len(latencies),
            'min_ms': min(latencies),
            'max_ms': max(latencies),
            'median_ms': p50,
            'p95_ms': p95,
            'p99_ms': p99,
            'std_dev_ms': self._calculate_std_dev(latencies),
            'pending_count': len(self.pending_commands)
        }

    def _calculate_std_dev(self, values):
        """Calculate standard deviation"""
        if len(values) < 2:
            return 0
        mean = sum(values) / len(values)
        variance = sum((x - mean) ** 2 for x in values) / (len(values) - 1)
        return variance ** 0.5

    def print_statistics(self):
        """Print detailed statistics"""
        stats = self.get_statistics()
        
        if not stats:
            print("\n❌ No measurements collected yet")
            return
            
        print("\n" + "="*70)
        print("📊 HARDWARE COMMUNICATION LATENCY STATISTICS")
        print("="*70)
        print(f"Commands sent:             {stats['total_sent']}")
        print(f"Acknowledgments received:  {stats['total_acked']}")
        print(f"Timeouts:                  {stats['timeouts']}")
        print(f"Success rate:              {stats['success_rate']:.1f}%")
        print(f"Pending commands:          {stats['pending_count']}")
        print("-"*70)
        print(f"Average latency:           {stats['average_ms']:.2f} ms")
        print(f"Median latency:            {stats['median_ms']:.2f} ms")
        print(f"Minimum latency:           {stats['min_ms']:.2f} ms")
        print(f"Maximum latency:           {stats['max_ms']:.2f} ms")
        print(f"95th percentile:           {stats['p95_ms']:.2f} ms")
        print(f"99th percentile:           {stats['p99_ms']:.2f} ms")
        print(f"Standard deviation:        {stats['std_dev_ms']:.2f} ms")
        print("="*70 + "\n")

    def save_results(self, filename, connection_type):
        """Save results with connection type info"""
        stats = self.get_statistics()
        
        output = {
            'statistics': stats,
            'measurements': self.latency_measurements,
            'test_info': {
                'test_type': 'hardware_communication_latency',
                'connection_type': connection_type,
                'measurement_method': 'vehicle_command_ack',
                'timestamp': time.time(),
                'px4_armed': self.px4_armed
            }
        }
        
        with open(filename, 'w') as f:
            json.dump(output, f, indent=2)
        
        print(f"💾 Results saved to: {filename}")
        return stats

def main():
    rclpy.init()
    node = HardwareLatencyTest()

    import threading
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,))
    ros_thread.daemon = True
    ros_thread.start()

    print("Waiting for PX4 connection...")
    print("Make sure Micro-XRCE-DDS Agent is running!\n")

    print("Commands:")
    print("  p - Send ping command")
    print("  h - Send heartbeat request") 
    print("  t - Run test sequence (20 pings)")
    print("  f - Fast test (50 rapid pings)")
    print("  r - Show statistics")
    print("  c - Cleanup timeouts")
    print("  s - Check connection status")
    print("  w - Save results (wired)")
    print("  wl - Save results (wireless)")
    print("  q - Quit\n")

    try:
        while True:
            cmd = input("Command: ").strip().lower()

            if cmd == 'p':
                node.send_ping_command()

            elif cmd == 'h':
                node.send_heartbeat_request()

            elif cmd == 't':
                if not node.check_connection():
                    continue
                print("\n🧪 Running test sequence (20 pings with delays)...")
                for i in range(20):
                    node.send_ping_command()
                    time.sleep(0.2)
                print("✅ Test sequence complete!\n")

            elif cmd == 'f':
                if not node.check_connection():
                    continue
                print("\n⚡ Fast test (50 rapid pings)...")
                for i in range(50):
                    node.send_ping_command()
                    time.sleep(0.05)
                print("✅ Fast test complete!\n")

            elif cmd == 'r':
                node.print_statistics()

            elif cmd == 'c':
                node.cleanup_timeouts()
                print(f"🧹 Cleaned up timeouts. Pending: {len(node.pending_commands)}")

            elif cmd == 's':
                if node.check_connection():
                    print(f"✅ Connection OK - Last status: {time.time() - node.last_status_time:.1f}s ago")
                    print(f"   Armed: {'Yes' if node.px4_armed else 'No'}")
                else:
                    print("❌ No connection")

            elif cmd == 'w':
                timestamp = int(time.time())
                filename = f"hardware_latency_wired_{timestamp}.json"
                node.save_results(filename, "wired")
                node.print_statistics()

            elif cmd == 'wl':
                timestamp = int(time.time())
                filename = f"hardware_latency_wireless_{timestamp}.json"
                node.save_results(filename, "wireless")
                node.print_statistics()

            elif cmd == 'q':
                break

            else:
                print("❓ Unknown command. Use p/h/t/f/r/c/s/w/wl/q\n")

    except KeyboardInterrupt:
        print("\n")
    finally:
        node.print_statistics()
        print("📋 Remember to test both wired and wireless connections!")
        rclpy.shutdown()

if __name__ == '__main__':
    main()