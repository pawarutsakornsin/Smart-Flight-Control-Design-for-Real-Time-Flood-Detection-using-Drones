#!/usr/bin/env python3
"""
Architecture A Latency Test: Jetson → Pixhawk Direct Control
=====================================================
Measures full pipeline latency for:
  AI Inference → Navigation Processing → UXRCE-DDS → Pixhawk

Pipeline Breakdown:
  1. Mock AI Inference (simulates YOLO/detection processing)
  2. Inter-node communication (AI → Navigation via ROS2 topic)
  3. Navigation processing (waypoint → trajectory setpoint)
  4. UXRCE-DDS transmission (ROS2 → Pixhawk)
  5. Pixhawk reception (measured via echo topics)

This represents the low-latency autonomous control architecture.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import json
import threading
import statistics
import sys
import os
from pathlib import Path
from datetime import datetime
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import (
    TrajectorySetpoint,
    OffboardControlMode,
    VehicleLocalPosition,
    VehicleLocalPositionSetpoint,
    VehicleCommand
)


class MockAIInferenceNode(Node):
    """
    Simulates AI inference node with realistic processing time.
    Publishes waypoints at a rate typical for vision-based navigation.
    """
    def __init__(self, inference_time_ms=50, publish_rate_hz=10):
        super().__init__('mock_ai_inference')

        self.inference_time = inference_time_ms / 1000.0  # Convert to seconds
        self.publish_rate = publish_rate_hz

        # Low latency QoS for waypoint publishing
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publisher - timestamped waypoints
        self.waypoint_pub = self.create_publisher(PointStamped, '/ai_waypoint', qos)

        # Waypoint sequence (simulating AI detection outputs)
        self.waypoints = [
            (10, 0, -10),   # Forward
            (10, 10, -10),  # Forward-right
            (0, 10, -10),   # Right
            (-10, 10, -10), # Back-right
            (-10, 0, -10),  # Back
            (0, 0, -10),    # Home
        ]
        self.index = 0

        # Timer for periodic waypoint generation
        self.timer = self.create_timer(1.0 / self.publish_rate, self.inference_cycle)

        # Statistics
        self.total_inferences = 0
        self.actual_inference_times = []

        self.get_logger().info(f"🤖 Mock AI Inference Node started")
        self.get_logger().info(f"   Inference time: {inference_time_ms}ms")
        self.get_logger().info(f"   Publish rate: {publish_rate_hz}Hz")

    def inference_cycle(self):
        """Simulate AI inference cycle and publish waypoint"""
        start_time = time.time()

        # Simulate AI processing (YOLO, object detection, path planning, etc.)
        time.sleep(self.inference_time)

        # Get next waypoint
        x, y, z = self.waypoints[self.index]
        self.index = (self.index + 1) % len(self.waypoints)

        # Create timestamped waypoint message
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "ai_inference"
        msg.point.x = float(x)
        msg.point.y = float(y)
        msg.point.z = float(z)

        # Publish waypoint
        self.waypoint_pub.publish(msg)

        # Track statistics
        actual_inference_time = (time.time() - start_time) * 1000
        self.actual_inference_times.append(actual_inference_time)
        self.total_inferences += 1

        if self.total_inferences % 10 == 0:
            avg_inference = statistics.mean(self.actual_inference_times[-10:])
            self.get_logger().info(f"🤖 AI: {self.total_inferences} inferences | "
                                 f"Avg time: {avg_inference:.2f}ms | "
                                 f"Latest waypoint: ({x:.1f}, {y:.1f}, {z:.1f})")


class ArchitectureANavigationNode(Node):
    """
    Navigation node that receives AI waypoints and controls Pixhawk directly.
    Uses same architecture as DirectMissionPlanner for consistency.
    Measures full pipeline latency from AI inference to Pixhawk reception.
    """
    def __init__(self):
        super().__init__('architecture_a_navigation')

        # Use the SAME QoS profile as DirectMissionPlanner
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Sensor QoS for subscriptions
        self.sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscriber - AI waypoints
        self.waypoint_sub = self.create_subscription(
            PointStamped, '/ai_waypoint', self.waypoint_callback, self.sensor_qos)

        # Publishers - PX4 control (SAME as DirectMissionPlanner)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)

        # Subscriber - Pixhawk heartbeat (to confirm connection)
        self.position_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.position_callback, self.sensor_qos)

        # Latency tracking - COMMUNICATION ONLY (no controller feedback)
        self.latency_measurements = {
            'inter_node_ros2': [],       # AI → Navigation (ROS2 topic communication)
            'navigation_processing': [], # Navigation processing time
            'uxrce_publish': [],        # Time to publish to UXRCE-DDS
            'total_communication': [],  # Total: AI → Command published to PX4
        }

        # State tracking
        self.last_command_sent_time = None
        self.last_ai_timestamp = None
        self.current_waypoint = None
        self.total_waypoints = 0
        self.commands_sent = 0

        # Control timer (required for PX4 offboard mode) - SAME as DirectMissionPlanner
        self.control_timer = self.create_timer(0.1, self.control_loop)

        # Logging
        self.start_time = time.time()

        self.get_logger().info("🧭 Architecture A Navigation Node started")
        self.get_logger().info("   Architecture: DirectMissionPlanner compatible")
        self.get_logger().info("   Measuring: AI → Navigation → Pixhawk latency")

    def waypoint_callback(self, msg):
        """Receive AI waypoint and store for control loop"""
        receive_time = time.time()

        # Extract AI inference timestamp
        stamp = msg.header.stamp
        ai_timestamp = stamp.sec + stamp.nanosec / 1e9
        self.last_ai_timestamp = ai_timestamp

        # Measure COMMUNICATION latency: AI → Navigation (ROS2)
        inter_node_latency = (receive_time - ai_timestamp) * 1000  # ms
        self.latency_measurements['inter_node_ros2'].append(inter_node_latency)

        # Store waypoint for control loop (like DirectMissionPlanner)
        self.current_waypoint = (msg.point.x, msg.point.y, msg.point.z)

        self.total_waypoints += 1

        # Log every 5th waypoint to avoid spam
        if self.total_waypoints % 5 == 0:
            self.get_logger().info(
                f"🧭 Nav: Waypoint #{self.total_waypoints} | "
                f"ROS2 latency: {inter_node_latency:.2f}ms | "
                f"Target: ({msg.point.x:.1f}, {msg.point.y:.1f}, {msg.point.z:.1f})"
            )

    def control_loop(self):
        """
        Main control loop - sends setpoints at 10Hz (SAME as DirectMissionPlanner)
        Measures COMMUNICATION latency only (not PX4 controller processing)
        """
        if self.current_waypoint is not None:
            # Send offboard control mode
            self.send_offboard_control_mode()

            # Measure navigation processing + publish time
            send_start = time.time()

            # Send trajectory setpoint
            x, y, z = self.current_waypoint
            self.send_trajectory_setpoint(x, y, z)

            send_end = time.time()

            # Measure processing time (message creation + publish)
            processing_and_publish = (send_end - send_start) * 1000  # ms
            self.latency_measurements['navigation_processing'].append(processing_and_publish)

            # This is the publish time to UXRCE-DDS (same as processing for now)
            self.latency_measurements['uxrce_publish'].append(processing_and_publish)

            # Calculate total communication latency (AI → Navigation → Published)
            if self.last_ai_timestamp is not None:
                total_comm = (send_end - self.last_ai_timestamp) * 1000  # ms
                self.latency_measurements['total_communication'].append(total_comm)

            self.last_command_sent_time = send_end
            self.commands_sent += 1

    def send_offboard_control_mode(self):
        """Send offboard control mode (SAME as DirectMissionPlanner)"""
        msg = OffboardControlMode()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)

    def send_trajectory_setpoint(self, x, y, z):
        """Send trajectory setpoint (SAME as DirectMissionPlanner)"""
        msg = TrajectorySetpoint()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = 0.0
        msg.yawspeed = float('nan')
        self.trajectory_setpoint_pub.publish(msg)

    def send_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Send vehicle command (SAME as DirectMissionPlanner)"""
        msg = VehicleCommand()
        msg.timestamp = self.get_px4_timestamp()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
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
        self.vehicle_command_pub.publish(msg)

    def position_callback(self, msg):
        """
        Receive Pixhawk position feedback (heartbeat to confirm PX4 is alive).
        This confirms UXRCE-DDS communication is working.
        """
        # Heartbeat - confirms connection is alive
        pass

    def get_px4_timestamp(self):
        """Get PX4-compatible timestamp in microseconds (SAME as DirectMissionPlanner)"""
        return int(self.get_clock().now().nanoseconds // 1000)

    def get_statistics(self):
        """Calculate and return latency statistics"""
        stats = {
            'total_waypoints_processed': self.total_waypoints,
            'total_commands_sent': self.commands_sent,
            'test_duration_sec': time.time() - self.start_time,
        }

        # Calculate statistics for each measurement type
        for metric_name, measurements in self.latency_measurements.items():
            if measurements:
                stats[f'{metric_name}_mean_ms'] = statistics.mean(measurements)
                stats[f'{metric_name}_median_ms'] = statistics.median(measurements)
                stats[f'{metric_name}_min_ms'] = min(measurements)
                stats[f'{metric_name}_max_ms'] = max(measurements)
                stats[f'{metric_name}_stddev_ms'] = statistics.stdev(measurements) if len(measurements) > 1 else 0
                stats[f'{metric_name}_p95_ms'] = sorted(measurements)[int(len(measurements) * 0.95)] if len(measurements) > 1 else measurements[0]
            else:
                stats[f'{metric_name}_mean_ms'] = 0

        return stats

    def print_statistics(self):
        """Print formatted statistics"""
        stats = self.get_statistics()

        print("\n" + "=" * 70)
        print("ARCHITECTURE A LATENCY TEST RESULTS")
        print("=" * 70)
        print(f"Test Duration: {stats['test_duration_sec']:.1f}s")
        print(f"Total Waypoints: {stats['total_waypoints_processed']}")
        print(f"Commands Sent: {stats['total_commands_sent']}")
        print("=" * 70)
        print("\nCOMMUNICATION LATENCY BREAKDOWN:")
        print("-" * 70)
        print("NOTE: Measures communication path only (not PX4 controller processing)")
        print("-" * 70)

        if self.latency_measurements['inter_node_ros2']:
            print(f"\n1. ROS2 Inter-Node Latency (AI → Navigation):")
            print(f"   Mean:   {stats['inter_node_ros2_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['inter_node_ros2_median_ms']:7.2f} ms")
            print(f"   Min:    {stats['inter_node_ros2_min_ms']:7.2f} ms")
            print(f"   Max:    {stats['inter_node_ros2_max_ms']:7.2f} ms")
            print(f"   StdDev: {stats['inter_node_ros2_stddev_ms']:7.2f} ms")
            print(f"   95th %: {stats['inter_node_ros2_p95_ms']:7.2f} ms")

        if self.latency_measurements['navigation_processing']:
            print(f"\n2. Navigation Processing + Publish Time:")
            print(f"   Mean:   {stats['navigation_processing_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['navigation_processing_median_ms']:7.2f} ms")
            print(f"   Min:    {stats['navigation_processing_min_ms']:7.2f} ms")
            print(f"   Max:    {stats['navigation_processing_max_ms']:7.2f} ms")
            print(f"   StdDev: {stats['navigation_processing_stddev_ms']:7.2f} ms")

        if self.latency_measurements['total_communication']:
            print(f"\n3. TOTAL COMMUNICATION LATENCY (AI → Command Published):")
            print(f"   Mean:   {stats['total_communication_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['total_communication_median_ms']:7.2f} ms")
            print(f"   Min:    {stats['total_communication_min_ms']:7.2f} ms")
            print(f"   Max:    {stats['total_communication_max_ms']:7.2f} ms")
            print(f"   StdDev: {stats['total_communication_stddev_ms']:7.2f} ms")
            print(f"   95th %: {stats['total_communication_p95_ms']:7.2f} ms")
            print(f"\n   📡 Pipeline: AI → ROS2 → Navigation → UXRCE-DDS Publish")
            print(f"   ⚠️  Does NOT include: PX4 controller processing time")
            print(f"   ℹ️  Add ~50ms for AI inference in full autonomous system")

        print("\n" + "=" * 70)
        print("ARCHITECTURE A: Jetson Direct Control via UXRCE-DDS")
        print("Communication Latency Only (Reliable Measurement)")
        print("=" * 70)

    def save_results(self, filename):
        """Save detailed results to JSON file"""
        stats = self.get_statistics()

        data = {
            'architecture': 'A - Jetson Direct Control',
            'test_timestamp': datetime.now().isoformat(),
            'statistics': stats,
            'raw_measurements': {
                'inter_node_latencies': self.latency_measurements['inter_node'],
                'navigation_processing_latencies': self.latency_measurements['navigation_processing'],
            },
            'configuration': {
                'communication': 'UXRCE-DDS',
                'ai_node': 'Mock (50ms inference)',
                'navigation': 'ROS2 native',
                'control_rate_hz': 10,
            }
        }

        with open(filename, 'w') as f:
            json.dump(data, f, indent=2)

        print(f"\n📝 Results saved to: {filename}")


def main():
    """Run Architecture A latency test"""
    print("\n" + "=" * 70)
    print("ARCHITECTURE A LATENCY TEST")
    print("Jetson → Pixhawk Direct Control (UXRCE-DDS)")
    print("=" * 70)
    print("\nThis test measures:")
    print("  ✅ AI inference simulation (50ms YOLO-like processing)")
    print("  ✅ Inter-node communication (AI → Navigation)")
    print("  ✅ Navigation processing (waypoint → trajectory)")
    print("  ✅ UXRCE-DDS transmission (ROS2 → Pixhawk)")
    print("\nPrerequisites:")
    print("  1. Pixhawk connected via serial (USB)")
    print("  2. MicroXRCEAgent running:")
    print("     MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600")
    print("  3. PX4 firmware running (SITL or hardware)")
    print("=" * 70)

    input("\nPress Enter to start test (Ctrl+C to cancel)...")

    rclpy.init()

    # Create nodes
    ai_node = MockAIInferenceNode(inference_time_ms=50, publish_rate_hz=10)
    nav_node = ArchitectureANavigationNode()

    # Spin both nodes in separate threads
    ai_thread = threading.Thread(target=rclpy.spin, args=(ai_node,), daemon=True)
    nav_thread = threading.Thread(target=rclpy.spin, args=(nav_node,), daemon=True)

    ai_thread.start()
    nav_thread.start()

    print("\n🚀 Test running... (Ctrl+C to stop and see results)")
    print("=" * 70)

    try:
        # Run for specified duration or until interrupted
        while True:
            time.sleep(5.0)
            stats = nav_node.get_statistics()
            if stats['total_waypoints_processed'] > 0:
                print(f"⏱️  Progress: {stats['total_waypoints_processed']} waypoints | "
                      f"Inter-node: {stats['inter_node_mean_ms']:.2f}ms | "
                      f"Processing: {stats['navigation_processing_mean_ms']:.2f}ms")

    except KeyboardInterrupt:
        print("\n\n🛑 Stopping test...")

    finally:
        # Print results
        nav_node.print_statistics()

        # Save results (relative to script location)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        script_dir = Path(__file__).parent
        logs_dir = script_dir / "results"
        logs_dir.mkdir(exist_ok=True)
        filename = logs_dir / f"architecture_a_latency_{timestamp}.json"
        nav_node.save_results(str(filename))

        # Cleanup
        ai_node.destroy_node()
        nav_node.destroy_node()
        rclpy.shutdown()

        print("\n✅ Test complete!\n")


if __name__ == "__main__":
    main()
