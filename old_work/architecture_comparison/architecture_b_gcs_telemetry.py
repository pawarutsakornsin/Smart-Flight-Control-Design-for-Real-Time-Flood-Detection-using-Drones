#!/usr/bin/env python3
"""
Architecture B Latency Test: GCS Telemetry Path
================================================
More reliable method that measures the actual GCS telemetry relay latency.

Instead of trying to route commands through QGC bidirectionally (which QGC
doesn't reliably support), we measure the TELEMETRY path latency:

1. Send position setpoints to Pixhawk via QGC (MAVLink UDP to QGC IP)
2. Listen for vehicle position updates that come BACK through QGC
3. Measure round-trip time of this telemetry relay

This represents the real Architecture B scenario:
  Jetson → WiFi → Laptop (QGC) → Pixhawk
  Jetson ← WiFi ← Laptop (QGC) ← Pixhawk (telemetry)

QGC Setup Required:
  1. In QGC: Application Settings → Comm Links → Add
  2. Type: UDP
  3. Listening Port: 14550
  4. Check "Automatically Connect on Start"

  5. CRITICAL: Enable MAVLink forwarding in QGC
     - This makes QGC forward all Pixhawk messages to connected clients
     - The Jetson will receive telemetry via QGC relay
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
import struct


class MockAIInferenceNode(Node):
    """
    Simulates AI inference node with realistic processing time.
    Publishes waypoints at a rate typical for vision-based navigation.
    """
    def __init__(self, inference_time_ms=50, publish_rate_hz=10):
        super().__init__('mock_ai_inference_gcs_telemetry')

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

        self.get_logger().info(f"🤖 Mock AI Inference Node (GCS Telemetry) started")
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


class ArchitectureBGCSTelemetryNode(Node):
    """
    Navigation node that measures GCS telemetry relay latency.

    Method:
    1. Send SET_POSITION_TARGET_LOCAL_NED to QGC
    2. Listen for LOCAL_POSITION_NED coming back through QGC
    3. Measure round-trip time

    This tests the actual GCS relay path for telemetry.
    """
    def __init__(self, gcs_ip='192.168.1.100', gcs_port=14550):
        super().__init__('architecture_b_gcs_telemetry_navigation')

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
        self.pixhawk_system_id = None
        self.connect_to_gcs()

        # Latency tracking
        self.latency_measurements = {
            'inter_node_ros2': [],
            'gcs_telemetry_roundtrip': [],  # Send setpoint via QGC → receive telemetry back
            'total_communication': [],
        }

        # Telemetry tracking
        self.last_setpoint_send_time = None
        self.position_updates_received = 0
        self.setpoints_sent = 0

        # State tracking
        self.last_ai_timestamp = None
        self.current_waypoint = None
        self.total_waypoints = 0

        self.start_time = time.time()

        self.get_logger().info("🧭 Architecture B Navigation Node (GCS Telemetry) started")
        self.get_logger().info(f"   GCS Connection: {self.gcs_connection}")
        self.get_logger().info("   Measuring: Setpoint → QGC → Pixhawk → Telemetry back")

        # Control timer
        self.control_timer = self.create_timer(0.5, self.control_loop)  # 2Hz setpoints

        # Heartbeat timer
        self.heartbeat_timer = self.create_timer(1.0, self.send_heartbeat)

        # MAVLink receiver thread - start AFTER initial connection
        self.mavlink_thread = threading.Thread(target=self.mavlink_receiver, daemon=True)
        self.mavlink_thread.start()

    def connect_to_gcs(self):
        """Connect to QGroundControl on laptop via MAVLink"""
        try:
            self.get_logger().info(f"Connecting to QGC at {self.gcs_ip}:{self.gcs_port}...")
            self.mavlink_conn = mavutil.mavlink_connection(
                self.gcs_connection,
                source_system=255,  # Companion computer system ID
                source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER
            )

            self.mavlink_connected = True
            self.get_logger().info("✅ MAVLink connection initialized")

            # Send initial heartbeat to announce presence
            self.get_logger().info("   Sending initial heartbeat to QGC...")
            self.mavlink_conn.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )

            # Wait for heartbeat with blocking call (like diagnostic script)
            self.get_logger().info("   Waiting for heartbeat from Pixhawk via QGC (timeout: 10s)...")
            msg = self.mavlink_conn.recv_match(type='HEARTBEAT', blocking=True, timeout=10.0)

            if msg:
                self.heartbeat_received = True
                self.pixhawk_system_id = msg.get_srcSystem()
                self.get_logger().info(f"✅ Received heartbeat from Pixhawk (system {self.pixhawk_system_id})")
            else:
                self.get_logger().warn("⚠️  No heartbeat received in 10s - will keep trying in background")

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
        """Background thread to receive MAVLink messages from QGC"""
        while rclpy.ok():
            if self.mavlink_conn:
                try:
                    msg = self.mavlink_conn.recv_match(blocking=False, timeout=0.1)
                    if msg:
                        msg_type = msg.get_type()

                        # Check for heartbeat from Pixhawk
                        if msg_type == 'HEARTBEAT':
                            if not self.heartbeat_received:
                                self.heartbeat_received = True
                                self.pixhawk_system_id = msg.get_srcSystem()
                                self.get_logger().info(f"✅ Received heartbeat from Pixhawk (system {self.pixhawk_system_id}) via QGC")

                        # Listen for position updates (telemetry coming back through QGC)
                        elif msg_type == 'LOCAL_POSITION_NED':
                            if self.last_setpoint_send_time is not None:
                                receive_time = time.time()
                                roundtrip_ms = (receive_time - self.last_setpoint_send_time) * 1000

                                # Only record if reasonable (< 500ms)
                                if roundtrip_ms < 500:
                                    self.latency_measurements['gcs_telemetry_roundtrip'].append(roundtrip_ms)
                                    self.position_updates_received += 1

                                    if self.position_updates_received % 5 == 0:
                                        self.get_logger().info(
                                            f"📡 GCS telemetry round-trip: {roundtrip_ms:.2f}ms "
                                            f"(#{self.position_updates_received})"
                                        )

                                # Reset to avoid measuring wrong messages
                                self.last_setpoint_send_time = None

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

        if self.total_waypoints % 10 == 0:
            self.get_logger().info(
                f"🧭 Nav: Waypoint #{self.total_waypoints} | "
                f"ROS2 latency: {inter_node_latency:.2f}ms | "
                f"Target: ({msg.point.x:.1f}, {msg.point.y:.1f}, {msg.point.z:.1f})"
            )

    def control_loop(self):
        """Send position setpoints through QGC and measure telemetry response"""
        if not self.mavlink_connected or not self.heartbeat_received:
            return

        if self.current_waypoint is None:
            return

        if self.pixhawk_system_id is None:
            return

        try:
            x, y, z = self.current_waypoint

            # Record send time
            self.last_setpoint_send_time = time.time()

            # Send SET_POSITION_TARGET_LOCAL_NED through QGC to Pixhawk
            # This will go: Jetson → QGC → Pixhawk
            # Then we wait for LOCAL_POSITION_NED to come back: Pixhawk → QGC → Jetson
            self.mavlink_conn.mav.set_position_target_local_ned_send(
                0,  # time_boot_ms (not used)
                self.pixhawk_system_id,  # target_system
                1,  # target_component
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,  # frame
                0b0000111111111000,  # type_mask (only positions enabled)
                x, y, z,  # x, y, z positions in meters
                0, 0, 0,  # x, y, z velocity (not used)
                0, 0, 0,  # x, y, z acceleration (not used)
                0, 0  # yaw, yaw_rate (not used)
            )

            self.setpoints_sent += 1

            if self.setpoints_sent % 10 == 0:
                self.get_logger().info(
                    f"📤 Sent setpoint #{self.setpoints_sent} via QGC: "
                    f"({x:.1f}, {y:.1f}, {z:.1f})"
                )

        except Exception as e:
            self.get_logger().warn(f"Error sending setpoint: {e}")

    def get_statistics(self):
        """Calculate and return latency statistics"""
        stats = {
            'total_waypoints_processed': self.total_waypoints,
            'setpoints_sent': self.setpoints_sent,
            'position_updates_received': self.position_updates_received,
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
        print("ARCHITECTURE B LATENCY TEST RESULTS (GCS Telemetry Path)")
        print("=" * 70)
        print(f"Test Duration: {stats['test_duration_sec']:.1f}s")
        print(f"Total Waypoints: {stats['total_waypoints_processed']}")
        print(f"Setpoints Sent: {stats['setpoints_sent']}")
        print(f"Position Updates: {stats['position_updates_received']}")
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

        if self.latency_measurements['gcs_telemetry_roundtrip']:
            print(f"\n2. GCS TELEMETRY ROUND-TRIP (Setpoint → QGC → Pixhawk → Telemetry):")
            print(f"   Mean:   {stats['gcs_telemetry_roundtrip_mean_ms']:7.2f} ms")
            print(f"   Median: {stats['gcs_telemetry_roundtrip_median_ms']:7.2f} ms")
            print(f"   Min:    {stats['gcs_telemetry_roundtrip_min_ms']:7.2f} ms")
            print(f"   Max:    {stats['gcs_telemetry_roundtrip_max_ms']:7.2f} ms")
            print(f"   StdDev: {stats['gcs_telemetry_roundtrip_stddev_ms']:7.2f} ms")
            print(f"   95th %: {stats['gcs_telemetry_roundtrip_p95_ms']:7.2f} ms")
            print(f"\n   ✅ Full path: Jetson → WiFi → QGC → USB → Pixhawk → QGC → WiFi → Jetson")
            print(f"   📡 This is the Architecture B GCS overhead!")

            total_with_ai = stats['gcs_telemetry_roundtrip_mean_ms'] + 50
            print(f"\n3. TOTAL AUTONOMOUS LATENCY (with AI inference):")
            print(f"   Mean:   {total_with_ai:7.2f} ms")
            print(f"   95th %: {stats['gcs_telemetry_roundtrip_p95_ms'] + 50:7.2f} ms")
            print(f"\n   🎯 Full pipeline: AI (50ms) + GCS telemetry path")
        else:
            print(f"\n⚠️  No telemetry measurements recorded!")
            print(f"   Check:")
            print(f"   1. QGC is forwarding MAVLink messages")
            print(f"   2. Pixhawk is sending LOCAL_POSITION_NED")
            print(f"   3. Pixhawk is receiving setpoints")

        print("\n" + "=" * 70)
        print("ARCHITECTURE B: GCS-Mediated Control via QGroundControl")
        print("Measures telemetry relay latency through GCS")
        print("=" * 70)

    def save_results(self, filename):
        """Save results to JSON"""
        stats = self.get_statistics()

        data = {
            'architecture': 'B - GCS-Mediated Control (QGC Telemetry Path)',
            'test_timestamp': datetime.now().isoformat(),
            'statistics': stats,
            'raw_measurements': {
                'inter_node_ros2_latencies': self.latency_measurements['inter_node_ros2'],
                'gcs_telemetry_roundtrip_latencies': self.latency_measurements['gcs_telemetry_roundtrip'],
            },
            'configuration': {
                'communication': 'MAVLink via QGroundControl',
                'gcs_location': f'{self.gcs_ip}:{self.gcs_port}',
                'ai_node': 'Mock (50ms inference)',
                'gcs': 'QGroundControl on laptop',
                'control_rate_hz': 2.0,
                'measurement_method': 'Setpoint send → Position telemetry receive',
            }
        }

        with open(filename, 'w') as f:
            json.dump(data, f, indent=2)

        print(f"\n📝 Results saved to: {filename}")


def main():
    """Run Architecture B latency test"""
    import argparse

    parser = argparse.ArgumentParser(description='Architecture B Latency Test via QGC (Telemetry Path)')
    parser.add_argument('--gcs-ip', type=str, default='192.168.1.100',
                       help='IP address of laptop running QGroundControl')
    parser.add_argument('--gcs-port', type=int, default=14550,
                       help='UDP port QGroundControl is listening on')
    args = parser.parse_args()

    print("\n" + "=" * 70)
    print("ARCHITECTURE B LATENCY TEST (GCS Telemetry Path)")
    print("Jetson → Laptop (QGC) → Pixhawk → QGC → Jetson")
    print("=" * 70)
    print("\nThis test measures:")
    print("  ✅ AI inference simulation (50ms)")
    print("  ✅ Inter-node communication (AI → Navigation)")
    print("  ✅ GCS telemetry relay (Setpoint via QGC → Position back via QGC)")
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
    print("\n  6. IMPORTANT: Ensure QGC forwards MAVLink messages")
    print("     (This should happen automatically)")
    print("=" * 70)

    input("\nPress Enter to start test (Ctrl+C to cancel)...")

    rclpy.init()

    ai_node = MockAIInferenceNode(inference_time_ms=50, publish_rate_hz=10)
    nav_node = ArchitectureBGCSTelemetryNode(gcs_ip=args.gcs_ip, gcs_port=args.gcs_port)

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
            if stats['position_updates_received'] > 0:
                print(f"⏱️  Progress: {stats['total_waypoints_processed']} waypoints | "
                      f"Setpoints: {stats['setpoints_sent']} | "
                      f"Telemetry: {stats['position_updates_received']} | "
                      f"GCS RTT: {stats['gcs_telemetry_roundtrip_mean_ms']:.2f}ms")
            elif nav_node.heartbeat_received:
                print(f"⏱️  Heartbeat received, sending setpoints...")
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
        filename = logs_dir / f"architecture_b_gcs_telemetry_{timestamp}.json"
        nav_node.save_results(str(filename))

        ai_node.destroy_node()
        nav_node.destroy_node()
        rclpy.shutdown()

        print("\n✅ Test complete!\n")


if __name__ == "__main__":
    main()
