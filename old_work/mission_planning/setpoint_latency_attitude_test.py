#!/usr/bin/env python3
"""
Setpoint Latency Test using VehicleAttitude
Works around VehicleLocalPosition message size mismatch issue
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time

from px4_msgs.msg import TrajectorySetpoint, VehicleAttitude

class SetpointLatencyAttitudeTest(Node):
    def __init__(self):
        super().__init__('setpoint_latency_attitude_test')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publisher
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            qos_profile
        )

        # Subscriber - using VehicleAttitude instead of VehicleLocalPosition
        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.attitude_callback,
            qos_profile
        )

        self.last_send_time = 0
        self.last_attitude_timestamp = 0
        self.latencies = []
        self.waiting_for_response = False

        self.get_logger().info("Setpoint Latency Test Ready (using VehicleAttitude)")
        print("NOTE: This measures round-trip latency by detecting when PX4 sends")
        print("      updated attitude data after receiving a setpoint command.\n")

    def attitude_callback(self, msg):
        """Detect when attitude updates after we send a setpoint"""
        if self.waiting_for_response and msg.timestamp != self.last_attitude_timestamp:
            latency = (time.time() - self.last_send_time) * 1000
            self.latencies.append(latency)
            print(f"📍 Round-trip latency: {latency:.2f}ms (PX4 timestamp: {msg.timestamp})")
            self.waiting_for_response = False

        self.last_attitude_timestamp = msg.timestamp

    def send_setpoint(self, x, y, z):
        """Send a trajectory setpoint and record time"""
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds // 1000)
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = 0.0
        msg.yawspeed = float('nan')

        self.last_send_time = time.time()
        self.waiting_for_response = True
        self.setpoint_pub.publish(msg)
        print(f"Sent setpoint: ({x}, {y}, {z}) - waiting for PX4 response...")

    def show_stats(self):
        """Show latency statistics"""
        if self.latencies:
            avg = sum(self.latencies) / len(self.latencies)
            print(f"\n📊 Latency Statistics:")
            print(f"   Count: {len(self.latencies)}")
            print(f"   Average: {avg:.2f}ms")
            print(f"   Min: {min(self.latencies):.2f}ms")
            print(f"   Max: {max(self.latencies):.2f}ms")
        else:
            print("\nNo measurements yet - send a setpoint with 's' command")

def main():
    rclpy.init()
    node = SetpointLatencyAttitudeTest()

    import threading
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,))
    ros_thread.daemon = True
    ros_thread.start()

    print("\n🎯 Setpoint Latency Test (VehicleAttitude-based)")
    print("=" * 60)
    print("This test measures latency from sending a TrajectorySetpoint")
    print("to receiving updated telemetry from PX4.")
    print("=" * 60)
    print("\nCommands:")
    print("  s - Send setpoint and measure latency")
    print("  t - Send 10 setpoints for testing")
    print("  r - Show statistics")
    print("  q - Quit\n")

    try:
        while True:
            cmd = input("Command: ").strip().lower()
            if cmd == 's':
                # Send a test setpoint (hover at current position)
                node.send_setpoint(0, 0, -5)
                time.sleep(0.5)  # Wait for response
            elif cmd == 't':
                print("Sending 10 test setpoints...")
                for i in range(10):
                    node.send_setpoint(0, 0, -5)
                    time.sleep(0.3)  # Wait between sends
                print("Done! Check stats with 'r'")
            elif cmd == 'r':
                node.show_stats()
            elif cmd == 'q':
                break
            else:
                print("Unknown command. Use s/t/r/q")
    except KeyboardInterrupt:
        pass
    finally:
        node.show_stats()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
