#!/usr/bin/env python3
"""
Simple Setpoint Latency Test
Measures round-trip latency using VehicleLocalPosition updates as confirmation
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time

from px4_msgs.msg import TrajectorySetpoint, VehicleLocalPosition

class SimpleLatencyTest(Node):
    def __init__(self):
        super().__init__('simple_latency_test')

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

        # Subscriber
        self.position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            qos_profile
        )

        self.last_send_time = 0
        self.last_position_timestamp = 0
        self.latencies = []

        self.get_logger().info("Simple Setpoint Latency Test Ready")

    def position_callback(self, msg):
        """Detect when position updates after we send a setpoint"""
        if self.last_send_time > 0 and msg.timestamp != self.last_position_timestamp:
            latency = (time.time() - self.last_send_time) * 1000
            self.latencies.append(latency)
            print(f"📍 Round-trip latency: {latency:.2f}ms (PX4 timestamp: {msg.timestamp})")
            self.last_send_time = 0  # Reset

        self.last_position_timestamp = msg.timestamp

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
        self.setpoint_pub.publish(msg)
        print(f"Sent setpoint: ({x}, {y}, {z})")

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
            print("No measurements yet")

def main():
    rclpy.init()
    node = SimpleLatencyTest()

    import threading
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,))
    ros_thread.daemon = True
    ros_thread.start()

    print("\n🎯 Simple Setpoint Latency Test")
    print("Commands:")
    print("  s - Send setpoint and measure latency")
    print("  r - Show statistics")
    print("  q - Quit")

    try:
        while True:
            cmd = input("\nCommand: ").strip().lower()
            if cmd == 's':
                # Send a test setpoint (hover at current position)
                node.send_setpoint(0, 0, -5)
            elif cmd == 'r':
                node.show_stats()
            elif cmd == 'q':
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.show_stats()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
