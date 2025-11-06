#!/usr/bin/env python3
"""
Architecture A Latency Test: Jetson → Pixhawk via MAVROS
=========================================================
Measures communication latency for:
  AI Inference → Navigation Processing → MAVROS → MAVLink → Pixhawk

Pipeline Breakdown:
  1. Mock AI Inference (simulates YOLO/detection processing)
  2. Inter-node communication (AI → Navigation via ROS2 topic)
  3. Navigation processing (waypoint → position setpoint)
  4. MAVROS transmission (ROS2 → MAVLink → Pixhawk)

This represents the MAVROS-based autonomous control architecture.
Measures COMMUNICATION LATENCY ONLY (not PX4 controller processing).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import time
import json
import threading
import statistics
import sys
import os
from pathlib import Path
from datetime import datetime
from geometry_msgs.msg import PoseStamped, PointStamped
from mavros_msgs.msg import State, CommandCode
from mavros_msgs.srv import CommandLong


class MockAIInferenceNode(Node):
    """
    Simulates AI inference node with realistic processing time.
    Publishes waypoints at a rate typical for vision-based navigation.
    """
    def __init__(self, inference_time_ms=50, publish_rate_hz=10):
        super().__init__('mock_ai_inference_mavros')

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
            (10, 0, 10),   # Forward
            (10, 10, 10),  # Forward-right
            (0, 10, 10),   # Right
            (-10, 10, 10), # Back-right
            (-10, 0, 10),  # Back
            (0, 0, 10),    # Home
        ]
        self.index = 0

        # Timer for periodic waypoint generation
        self.timer = self.create_timer(1.0 / self.publish_rate, self.inference_cycle)

        # Statistics
        self.total_inferences = 0
        self.actual_inference_times = []

        self.get_logger().info(f"🤖 Mock AI Inference Node (MAVROS) started")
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


class ArchitectureAMAVROSNavigationNode(Node):
    """
    Navigation node that receives AI waypoints and controls Pixhawk via MAVROS.
    Measures communication latency from AI inference to MAVLink publish.
    """
    def __init__(self):
        super().__init__('architecture_a_mavros_navigation')

        # QoS profiles
        self.sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscriber - AI waypoints
        self.waypoint_sub = self.create_subscription(
            PointStamped, '/ai_waypoint', self.waypoint_callback, self.sensor_qos)

        # Publisher - MAVROS setpoint position
        self.setpoint_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', self.sensor_qos)

        # Subscriber - MAVROS state (to confirm connection)
        self.state_sub = self.create_subscription(
            State, '/mavros/state', self.state_callback, self.sensor_qos)

        # Service client - for dummy commands to measure Pixhawk latency
        self.command_client = self.create_client(CommandLong, '/mavros/cmd/command')

        # Latency tracking - INCLUDING PIXHAWK ROUND-TRIP
        self.latency_measurements = {
            'inter_node_ros2': [],       # AI → Navigation (ROS2 topic communication)
            'navigation_processing': [], # Navigation processing time
            'mavros_publish': [],        # Time to publish to MAVROS
            'pixhawk_roundtrip': [],     # MAVLink round-trip to Pixhawk (via dummy command)
            'total_communication': [],  # Total: AI → Command published to MAVROS
        }

        # Dummy command tracking
        self.last_dummy_command_time = 0
        self.dummy_command_interval = 2.0  # Send dummy command every 2 seconds

        # State tracking
        self.last_command_sent_time = None
        self.last_ai_timestamp = None
        self.current_waypoint = None
        self.total_waypoints = 0
        self.commands_sent = 0
        self.mavros_connected = False

        # Control timer (10Hz like DirectMissionPlanner)
        self.control_timer = self.create_timer(0.1, self.control_loop)

        # Logging
        self.start_time = time.time()

        self.get_logger().info("🧭 Architecture A Navigation Node (MAVROS) started")
        self.get_logger().info("   Measuring: AI → Navigation → MAVROS → MAVLink latency")

    def state_callback(self, msg):
        """Monitor MAVROS connection state"""
        prev_connected = self.mavros_connected
        self.mavros_connected = msg.connected

        if self.mavros_connected and not prev_connected:
            self.get_logger().info(f"✅ MAVROS connected - Mode: {msg.mode}")
        elif not self.mavros_connected and prev_connected:
            self.get_logger().warn("⚠️  MAVROS disconnected!")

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

        # Store waypoint for control loop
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
        Main control loop - sends setpoints at 10Hz
        Also periodically sends dummy commands to measure Pixhawk round-trip latency
        """
        current_time = time.time()

        if self.current_waypoint is not None:
            # Measure navigation processing + publish time
            send_start = time.time()

            # Send position setpoint via MAVROS
            x, y, z = self.current_waypoint
            self.send_position_setpoint(x, y, z)

            send_end = time.time()

            # Measure processing time (message creation + publish)
            processing_and_publish = (send_end - send_start) * 1000  # ms
            self.latency_measurements['navigation_processing'].append(processing_and_publish)
            self.latency_measurements['mavros_publish'].append(processing_and_publish)

            # Calculate total communication latency (AI → Navigation → Published to MAVROS)
            if self.last_ai_timestamp is not None:
                total_comm = (send_end - self.last_ai_timestamp) * 1000  # ms
                self.latency_measurements['total_communication'].append(total_comm)

            self.last_command_sent_time = send_end
            self.commands_sent += 1

        # Periodically send dummy command to measure Pixhawk round-trip
        if current_time - self.last_dummy_command_time > self.dummy_command_interval:
            self.measure_pixhawk_latency()
            self.last_dummy_command_time = current_time

    def send_position_setpoint(self, x, y, z):
        """Send position setpoint via MAVROS"""
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"

        # Position (NED frame for PX4)
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)

        # Orientation (quaternion - facing forward)
        msg.pose.orientation.w = 1.0
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = 0.0

        self.setpoint_pub.publish(msg)

    def measure_pixhawk_latency(self):
        """
        Measure actual Pixhawk round-trip latency using a safe dummy command.
        Uses MAV_CMD_REQUEST_MESSAGE (512) to request AUTOPILOT_VERSION -
        completely safe, no physical effect on drone.
        """
        if not self.command_client.wait_for_service(timeout_sec=0.1):
            return  # Service not ready

        # Create request - MAV_CMD_REQUEST_MESSAGE (512)
        # Param1: Message ID (148 = AUTOPILOT_VERSION)
        request = CommandLong.Request()
        request.broadcast = False
        request.command = 512  # MAV_CMD_REQUEST_MESSAGE
        request.param1 = 148.0  # AUTOPILOT_VERSION message ID
        request.param2 = 0.0
        request.param3 = 0.0
        request.param4 = 0.0
        request.param5 = 0.0
        request.param6 = 0.0
        request.param7 = 0.0

        # Send command and measure round-trip time
        send_time = time.time()
        future = self.command_client.call_async(request)

        # Use callback to measure when response arrives
        def response_callback(fut):
            try:
                response = fut.result()
                receive_time = time.time()
                latency_ms = (receive_time - send_time) * 1000

                if response.success:
                    self.latency_measurements['pixhawk_roundtrip'].append(latency_ms)

                    # Log every 5th measurement
                    if len(self.latency_measurements['pixhawk_roundtrip']) % 5 == 0:
                        self.get_logger().info(f"📡 Pixhawk round-trip: {latency_ms:.2f}ms")
            except Exception as e:
                self.get_logger().warn(f"Command response error: {e}")

        future.add_done_callback(response_callback)

    def get_statistics(self):
        """Calculate and return latency statistics"""
        stats = {
            'total_waypoints_processed': self.total_waypoints,
            'total_commands_sent': self.commands_sent,
            'test_duration_sec': time.time() - self.start_time,
            'mavros_connected': self.mavros_connected,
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
        print("ARCHITECTURE A LATENCY TEST RESULTS (MAVROS)")
        print("=" * 70)
        print(f"Test Duration: {stats['test_duration_sec']:.1f}s")
        print(f"Total Waypoints: {stats['total_waypoints_processed']}")
        print(f"Commands Sent: {stats['total_commands_sent']}")
        print(f"MAVROS Connected: {'✅ Yes' if stats['mavros_connected'] else '❌ No'}")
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
            print(f"\n3. TOTAL COMMUNICATION LATENCY (AI → MAVROS Published):")
            print(f"   Mean:   {stats['total_communication_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['total_communication_median_ms']:7.2f} ms")
            print(f"   Min:    {stats['total_communication_min_ms']:7.2f} ms")
            print(f"   Max:    {stats['total_communication_max_ms']:7.2f} ms")
            print(f"   StdDev: {stats['total_communication_stddev_ms']:7.2f} ms")
            print(f"   95th %: {stats['total_communication_p95_ms']:7.2f} ms")

        if self.latency_measurements['pixhawk_roundtrip']:
            print(f"\n4. PIXHAWK ROUND-TRIP LATENCY (Command → ACK):")
            print(f"   Mean:   {stats['pixhawk_roundtrip_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['pixhawk_roundtrip_median_ms']:7.2f} ms")
            print(f"   Min:    {stats['pixhawk_roundtrip_min_ms']:7.2f} ms")
            print(f"   Max:    {stats['pixhawk_roundtrip_max_ms']:7.2f} ms")
            print(f"   StdDev: {stats['pixhawk_roundtrip_stddev_ms']:7.2f} ms")
            print(f"   95th %: {stats['pixhawk_roundtrip_p95_ms']:7.2f} ms")
            print(f"\n   ✅ Actual MAVLink round-trip to Pixhawk (safe dummy command)")
            print(f"   📡 Includes: Jetson → MAVLink → Pixhawk → MAVLink → Jetson")
            print(f"   ℹ️  This proves the drone receives commands!")

        if self.latency_measurements['total_communication'] and self.latency_measurements['pixhawk_roundtrip']:
            # Estimate full pipeline including Pixhawk
            estimated_full = stats['total_communication_mean_ms'] + stats['pixhawk_roundtrip_mean_ms']
            print(f"\n5. ESTIMATED FULL PIPELINE (AI → Pixhawk Receipt):")
            print(f"   Mean:   {estimated_full:7.2f} ms")
            print(f"\n   📡 Pipeline: AI → ROS2 → Navigation → MAVROS → MAVLink → Pixhawk")
            print(f"   ℹ️  Add ~50ms for AI inference in full autonomous system")
            print(f"   🎯 Total autonomous latency ≈ {estimated_full + 50:.2f}ms")

        print("\n" + "=" * 70)
        print("ARCHITECTURE A: Jetson Direct Control via MAVROS")
        print("Communication Latency Only (Reliable Measurement)")
        print("=" * 70)

    def save_results(self, filename):
        """Save detailed results to JSON file"""
        stats = self.get_statistics()

        data = {
            'architecture': 'A - Jetson Direct Control (MAVROS)',
            'test_timestamp': datetime.now().isoformat(),
            'statistics': stats,
            'raw_measurements': {
                'inter_node_ros2_latencies': self.latency_measurements['inter_node_ros2'],
                'navigation_processing_latencies': self.latency_measurements['navigation_processing'],
                'total_communication_latencies': self.latency_measurements['total_communication'],
            },
            'configuration': {
                'communication': 'MAVROS + MAVLink',
                'ai_node': 'Mock (50ms inference)',
                'navigation': 'ROS2 native',
                'control_rate_hz': 10,
            }
        }

        with open(filename, 'w') as f:
            json.dump(data, f, indent=2)

        print(f"\n📝 Results saved to: {filename}")


def main():
    """Run Architecture A latency test (MAVROS version)"""
    print("\n" + "=" * 70)
    print("ARCHITECTURE A LATENCY TEST (MAVROS)")
    print("Jetson → Pixhawk via MAVROS/MAVLink")
    print("=" * 70)
    print("\nThis test measures:")
    print("  ✅ AI inference simulation (50ms YOLO-like processing)")
    print("  ✅ Inter-node communication (AI → Navigation)")
    print("  ✅ Navigation processing (waypoint → setpoint)")
    print("  ✅ MAVROS transmission (ROS2 → MAVLink → Pixhawk)")
    print("\nPrerequisites:")
    print("  1. Pixhawk connected via USB")
    print("  2. MAVROS running:")
    print("     ros2 launch mavros px4.launch fcu_url:=/dev/ttyUSB0:921600")
    print("  3. Check: ros2 topic list | grep mavros")
    print("=" * 70)

    input("\nPress Enter to start test (Ctrl+C to cancel)...")

    rclpy.init()

    # Create nodes
    ai_node = MockAIInferenceNode(inference_time_ms=50, publish_rate_hz=10)
    nav_node = ArchitectureAMAVROSNavigationNode()

    # Use MultiThreadedExecutor to avoid threading issues
    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor()
    executor.add_node(ai_node)
    executor.add_node(nav_node)

    # Spin in separate thread
    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    print("\n🚀 Test running... (Ctrl+C to stop and see results)")
    print("=" * 70)

    try:
        # Run for specified duration or until interrupted
        while True:
            time.sleep(5.0)
            stats = nav_node.get_statistics()
            if stats['total_waypoints_processed'] > 0:
                print(f"⏱️  Progress: {stats['total_waypoints_processed']} waypoints | "
                      f"ROS2: {stats['inter_node_ros2_mean_ms']:.2f}ms | "
                      f"Processing: {stats['navigation_processing_mean_ms']:.2f}ms | "
                      f"Total: {stats['total_communication_mean_ms']:.2f}ms")

    except KeyboardInterrupt:
        print("\n\n🛑 Stopping test...")

    finally:
        # Print results
        nav_node.print_statistics()

        # Save results
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        script_dir = Path(__file__).parent
        logs_dir = script_dir / "results"
        logs_dir.mkdir(exist_ok=True)
        filename = logs_dir / f"architecture_a_mavros_latency_{timestamp}.json"
        nav_node.save_results(str(filename))

        # Cleanup
        ai_node.destroy_node()
        nav_node.destroy_node()
        rclpy.shutdown()

        print("\n✅ Test complete!\n")


if __name__ == "__main__":
    main()
