#!/usr/bin/env python3
"""
Architecture B Latency Test: Jetson → QGroundControl (GCS) → Pixhawk
====================================================================
Measures communication latency for:
  AI Inference → Navigation Processing → MAVLink → QGC (Laptop) → MAVLink → Pixhawk

Pipeline Breakdown:
  1. Mock AI Inference (simulates YOLO/detection processing)
  2. Inter-node communication (AI → Navigation via ROS2 topic)
  3. Navigation processing (waypoint → MAVLink command)
  4. MAVLink transmission to QGC (Jetson → Laptop over WiFi)
  5. QGC routing (Laptop GCS → Pixhawk)
  6. Pixhawk response back through GCS to Jetson

This represents the GCS-mediated autonomous control architecture.
Measures COMMUNICATION LATENCY including GCS hop.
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
from geometry_msgs.msg import PointStamped
from pymavlink import mavutil


class MockAIInferenceNode(Node):
    """
    Simulates AI inference node with realistic processing time.
    Publishes waypoints at a rate typical for vision-based navigation.
    """
    def __init__(self, inference_time_ms=50, publish_rate_hz=10):
        super().__init__('mock_ai_inference_gcs')

        self.inference_time = inference_time_ms / 1000.0
        self.publish_rate = publish_rate_hz

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.waypoint_pub = self.create_publisher(PointStamped, '/ai_waypoint', qos)

        self.waypoints = [
            (10, 0, 10),
            (10, 10, 10),
            (0, 10, 10),
            (-10, 10, 10),
            (-10, 0, 10),
            (0, 0, 10),
        ]
        self.index = 0
        self.timer = self.create_timer(1.0 / self.publish_rate, self.inference_cycle)
        self.total_inferences = 0
        self.actual_inference_times = []

        self.get_logger().info(f"🤖 Mock AI Inference Node (GCS) started")
        self.get_logger().info(f"   Inference time: {inference_time_ms}ms")
        self.get_logger().info(f"   Publish rate: {publish_rate_hz}Hz")

    def inference_cycle(self):
        start_time = time.time()
        time.sleep(self.inference_time)

        x, y, z = self.waypoints[self.index]
        self.index = (self.index + 1) % len(self.waypoints)

        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "ai_inference"
        msg.point.x = float(x)
        msg.point.y = float(y)
        msg.point.z = float(z)

        self.waypoint_pub.publish(msg)

        actual_inference_time = (time.time() - start_time) * 1000
        self.actual_inference_times.append(actual_inference_time)
        self.total_inferences += 1

        if self.total_inferences % 10 == 0:
            avg_inference = statistics.mean(self.actual_inference_times[-10:])
            self.get_logger().info(f"🤖 AI: {self.total_inferences} inferences | "
                                 f"Avg time: {avg_inference:.2f}ms | "
                                 f"Latest waypoint: ({x:.1f}, {y:.1f}, {z:.1f})")


class ArchitectureBGCSNavigationNode(Node):
    """
    Navigation node that receives AI waypoints and sends to Pixhawk via QGC.
    Measures latency through GCS (QGroundControl) middleman.
    """
    def __init__(self, gcs_ip='192.168.1.100', gcs_port=14550):
        super().__init__('architecture_b_gcs_navigation')

        self.sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscriber - AI waypoints
        self.waypoint_sub = self.create_subscription(
            PointStamped, '/ai_waypoint', self.waypoint_callback, self.sensor_qos)

        # MAVLink connection to QGC on laptop
        self.gcs_ip = gcs_ip
        self.gcs_port = gcs_port
        self.gcs_connection = f'udpout:{gcs_ip}:{gcs_port}'
        self.mavlink_conn = None
        self.mavlink_connected = False
        self.heartbeat_received = False
        self.connect_to_gcs()

        # Latency tracking
        self.latency_measurements = {
            'inter_node_ros2': [],
            'navigation_processing': [],
            'gcs_roundtrip': [],  # Through QGC to Pixhawk and back
            'total_communication': [],
        }

        # State tracking
        self.last_command_sent_time = None
        self.last_ai_timestamp = None
        self.current_waypoint = None
        self.total_waypoints = 0
        self.commands_sent = 0
        self.last_dummy_command_time = 0
        self.dummy_command_interval = 2.0

        # Control timer
        self.control_timer = self.create_timer(0.1, self.control_loop)

        # Heartbeat timer - send heartbeat every 1 second to announce presence
        self.heartbeat_timer = self.create_timer(1.0, self.send_heartbeat)

        # MAVLink receiver thread
        self.mavlink_thread = threading.Thread(target=self.mavlink_receiver, daemon=True)
        self.mavlink_thread.start()

        self.start_time = time.time()

        self.get_logger().info("🧭 Architecture B Navigation Node (GCS) started")
        self.get_logger().info(f"   GCS Connection: {self.gcs_connection}")
        self.get_logger().info("   Measuring: AI → Navigation → QGC → Pixhawk latency")

    def connect_to_gcs(self):
        """Connect to QGroundControl on laptop via MAVLink"""
        try:
            self.get_logger().info(f"Connecting to QGC at {self.gcs_ip}:{self.gcs_port}...")
            self.mavlink_conn = mavutil.mavlink_connection(
                self.gcs_connection,
                source_system=255,  # GCS system ID
                source_component=0
            )

            self.mavlink_connected = True
            self.get_logger().info("✅ MAVLink connection initialized")
            self.get_logger().info("   Waiting for heartbeat from Pixhawk via QGC...")

        except Exception as e:
            self.get_logger().error(f"Failed to connect to QGC: {e}")
            self.mavlink_connected = False

    def send_heartbeat(self):
        """Send heartbeat to announce presence to QGC and Pixhawk"""
        if self.mavlink_conn:
            try:
                self.mavlink_conn.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, 0
                )
            except Exception as e:
                self.get_logger().warn(f"Failed to send heartbeat: {e}")

    def mavlink_receiver(self):
        """Background thread to receive MAVLink messages"""
        msg_count = {}
        while rclpy.ok():
            if self.mavlink_conn:
                try:
                    msg = self.mavlink_conn.recv_match(blocking=False, timeout=0.1)
                    if msg:
                        msg_type = msg.get_type()

                        # Count message types for debugging
                        msg_count[msg_type] = msg_count.get(msg_type, 0) + 1

                        # Check for heartbeat from Pixhawk
                        if msg_type == 'HEARTBEAT':
                            if not self.heartbeat_received:
                                self.heartbeat_received = True
                                self.get_logger().info(f"✅ Received heartbeat from system {msg.get_srcSystem()}")

                        # Log other message types periodically for debugging
                        elif msg_type == 'COMMAND_ACK':
                            self.get_logger().info(f"📨 Received COMMAND_ACK: command={msg.command}, result={msg.result}")
                        elif msg_count[msg_type] == 1:
                            # Log first occurrence of each message type
                            self.get_logger().info(f"📨 First {msg_type} message received from system {msg.get_srcSystem()}")

                except Exception as e:
                    pass
            time.sleep(0.01)

    def waypoint_callback(self, msg):
        """Receive AI waypoint"""
        receive_time = time.time()

        stamp = msg.header.stamp
        ai_timestamp = stamp.sec + stamp.nanosec / 1e9
        self.last_ai_timestamp = ai_timestamp

        inter_node_latency = (receive_time - ai_timestamp) * 1000
        self.latency_measurements['inter_node_ros2'].append(inter_node_latency)

        self.current_waypoint = (msg.point.x, msg.point.y, msg.point.z)
        self.total_waypoints += 1

        if self.total_waypoints % 5 == 0:
            self.get_logger().info(
                f"🧭 Nav: Waypoint #{self.total_waypoints} | "
                f"ROS2 latency: {inter_node_latency:.2f}ms | "
                f"Target: ({msg.point.x:.1f}, {msg.point.y:.1f}, {msg.point.z:.1f})"
            )

    def control_loop(self):
        """Main control loop - sends dummy commands through GCS"""
        current_time = time.time()

        # Periodically send dummy command through GCS to measure latency
        if current_time - self.last_dummy_command_time > self.dummy_command_interval:
            if self.mavlink_connected and self.heartbeat_received:
                self.measure_gcs_latency()
            self.last_dummy_command_time = current_time

    def measure_gcs_latency(self):
        """
        Measure GCS round-trip latency using safe dummy command.
        Command path: Jetson → QGC (laptop) → Pixhawk → QGC → Jetson
        """
        if not self.mavlink_conn:
            return

        try:
            # Send MAV_CMD_REQUEST_MESSAGE through QGC
            # This is completely safe - just requests autopilot version
            send_time = time.time()

            self.get_logger().info(f"📤 Sending MAV_CMD_REQUEST_MESSAGE to Pixhawk (system 1) via QGC...")

            self.mavlink_conn.mav.command_long_send(
                1,  # target_system (Pixhawk)
                1,  # target_component
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,  # command (512)
                0,  # confirmation
                148,  # param1: AUTOPILOT_VERSION message ID
                0, 0, 0, 0, 0, 0  # other params
            )

            # Wait for COMMAND_ACK from Pixhawk (routed through QGC)
            self.get_logger().info(f"⏳ Waiting for COMMAND_ACK (timeout: 3s)...")
            ack = self.mavlink_conn.recv_match(
                type='COMMAND_ACK',
                blocking=True,
                timeout=3.0  # Longer timeout for network + GCS routing
            )

            if ack:
                receive_time = time.time()
                latency_ms = (receive_time - send_time) * 1000

                self.latency_measurements['gcs_roundtrip'].append(latency_ms)
                self.commands_sent += 1

                self.get_logger().info(f"✅ ACK received! Command: {ack.command}, Result: {ack.result}, Latency: {latency_ms:.2f}ms")

                # Log every 3rd measurement
                if len(self.latency_measurements['gcs_roundtrip']) % 3 == 0:
                    self.get_logger().info(f"📡 GCS round-trip: {latency_ms:.2f}ms (via laptop QGC)")

            else:
                self.get_logger().warn("⚠️  No ACK received from Pixhawk via QGC (timeout)")

        except Exception as e:
            self.get_logger().warn(f"GCS command error: {e}")

    def get_statistics(self):
        """Calculate and return latency statistics"""
        stats = {
            'total_waypoints_processed': self.total_waypoints,
            'total_commands_sent': self.commands_sent,
            'test_duration_sec': time.time() - self.start_time,
            'gcs_connected': self.heartbeat_received,
        }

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
        print("ARCHITECTURE B LATENCY TEST RESULTS (via QGroundControl GCS)")
        print("=" * 70)
        print(f"Test Duration: {stats['test_duration_sec']:.1f}s")
        print(f"Total Waypoints: {stats['total_waypoints_processed']}")
        print(f"Commands Sent: {stats['total_commands_sent']}")
        print(f"GCS Connected: {'✅ Yes' if stats['gcs_connected'] else '❌ No'}")
        print(f"GCS Address: {self.gcs_ip}:{self.gcs_port}")
        print("=" * 70)
        print("\nCOMMUNICATION LATENCY BREAKDOWN (via GCS):")
        print("-" * 70)

        if self.latency_measurements['inter_node_ros2']:
            print(f"\n1. ROS2 Inter-Node Latency (AI → Navigation):")
            print(f"   Mean:   {stats['inter_node_ros2_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['inter_node_ros2_median_ms']:7.2f} ms")
            print(f"   95th %: {stats['inter_node_ros2_p95_ms']:7.2f} ms")

        if self.latency_measurements['gcs_roundtrip']:
            print(f"\n2. GCS ROUND-TRIP LATENCY (Jetson → Laptop QGC → Pixhawk → ACK):")
            print(f"   Mean:   {stats['gcs_roundtrip_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['gcs_roundtrip_median_ms']:7.2f} ms")
            print(f"   Min:    {stats['gcs_roundtrip_min_ms']:7.2f} ms")
            print(f"   Max:    {stats['gcs_roundtrip_max_ms']:7.2f} ms")
            print(f"   StdDev: {stats['gcs_roundtrip_stddev_ms']:7.2f} ms")
            print(f"   95th %: {stats['gcs_roundtrip_p95_ms']:7.2f} ms")
            print(f"\n   ✅ Full path: Jetson → WiFi → Laptop → USB → Pixhawk")
            print(f"   📡 This is the Architecture B communication overhead!")

            total_with_ai = stats['gcs_roundtrip_mean_ms'] + 50
            print(f"\n3. TOTAL AUTONOMOUS LATENCY (with AI inference):")
            print(f"   Mean:   {total_with_ai:7.2f} ms")
            print(f"   95th %: {stats['gcs_roundtrip_p95_ms'] + 50:7.2f} ms")
            print(f"\n   🎯 Full pipeline: AI (50ms) + GCS round-trip")

        print("\n" + "=" * 70)
        print("ARCHITECTURE B: GCS-Mediated Control via QGroundControl")
        print("=" * 70)

    def save_results(self, filename):
        """Save results to JSON"""
        stats = self.get_statistics()

        data = {
            'architecture': 'B - GCS-Mediated Control (QGroundControl)',
            'test_timestamp': datetime.now().isoformat(),
            'statistics': stats,
            'raw_measurements': {
                'inter_node_ros2_latencies': self.latency_measurements['inter_node_ros2'],
                'gcs_roundtrip_latencies': self.latency_measurements['gcs_roundtrip'],
            },
            'configuration': {
                'communication': 'MAVLink via QGroundControl',
                'gcs_location': f'{self.gcs_ip}:{self.gcs_port}',
                'ai_node': 'Mock (50ms inference)',
                'gcs': 'QGroundControl on laptop',
                'control_rate_hz': 0.5,  # Dummy commands at 0.5Hz
            }
        }

        with open(filename, 'w') as f:
            json.dump(data, f, indent=2)

        print(f"\n📝 Results saved to: {filename}")


def main():
    """Run Architecture B latency test"""
    import argparse

    parser = argparse.ArgumentParser(description='Architecture B Latency Test via QGC')
    parser.add_argument('--gcs-ip', type=str, default='192.168.1.100',
                       help='IP address of laptop running QGroundControl')
    parser.add_argument('--gcs-port', type=int, default=14550,
                       help='UDP port QGroundControl is listening on')
    args = parser.parse_args()

    print("\n" + "=" * 70)
    print("ARCHITECTURE B LATENCY TEST (via QGroundControl)")
    print("Jetson → Laptop (QGC) → Pixhawk")
    print("=" * 70)
    print("\nThis test measures:")
    print("  ✅ AI inference simulation (50ms)")
    print("  ✅ Inter-node communication (AI → Navigation)")
    print("  ✅ GCS round-trip latency (Jetson → Laptop QGC → Pixhawk)")
    print("\nPhysical Setup:")
    print("  Jetson ←─WiFi─→ Laptop ←─USB─→ Pixhawk")
    print("          (this)      (QGC)")
    print("\nPrerequisites:")
    print("  1. Laptop running QGroundControl")
    print("  2. Pixhawk connected to laptop via USB")
    print("  3. QGC connected and showing Pixhawk status")
    print("  4. In QGC: Application Settings → Comm Links")
    print("     - Add UDP connection")
    print("     - Type: UDP")
    print("     - Listening Port: 14550")
    print(f"\n  5. Laptop IP: {args.gcs_ip}")
    print(f"     Port: {args.gcs_port}")
    print("=" * 70)

    input("\nPress Enter to start test (Ctrl+C to cancel)...")

    rclpy.init()

    ai_node = MockAIInferenceNode(inference_time_ms=50, publish_rate_hz=10)
    nav_node = ArchitectureBGCSNavigationNode(gcs_ip=args.gcs_ip, gcs_port=args.gcs_port)

    from rclpy.executors import MultiThreadedExecutor
    executor = MultiThreadedExecutor()
    executor.add_node(ai_node)
    executor.add_node(nav_node)

    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    print("\n🚀 Test running...")
    print("   Waiting for heartbeat from Pixhawk via QGC...")
    print("=" * 70)

    try:
        while True:
            time.sleep(5.0)
            stats = nav_node.get_statistics()
            if stats['total_commands_sent'] > 0:
                print(f"⏱️  Progress: {stats['total_waypoints_processed']} waypoints | "
                      f"Commands: {stats['total_commands_sent']} | "
                      f"GCS RTT: {stats['gcs_roundtrip_mean_ms']:.2f}ms")
            elif nav_node.heartbeat_received:
                print(f"⏱️  Heartbeat received, sending commands...")
            else:
                print(f"⏱️  Waiting for heartbeat from Pixhawk via QGC...")

    except KeyboardInterrupt:
        print("\n\n🛑 Stopping test...")

    finally:
        nav_node.print_statistics()

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        script_dir = Path(__file__).parent
        logs_dir = script_dir / "results"
        logs_dir.mkdir(exist_ok=True)
        filename = logs_dir / f"architecture_b_gcs_latency_{timestamp}.json"
        nav_node.save_results(str(filename))

        ai_node.destroy_node()
        nav_node.destroy_node()
        rclpy.shutdown()

        print("\n✅ Test complete!\n")


if __name__ == "__main__":
    main()
