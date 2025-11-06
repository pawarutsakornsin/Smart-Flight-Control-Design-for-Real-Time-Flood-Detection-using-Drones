#!/usr/bin/env python3
"""
Direct Mission Planner with Setpoint Receipt Latency Measurement
Low-latency ROS2 waypoint mission system with precise setpoint acknowledgement tracking.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import math
import signal
import sys
import threading
import json

from px4_msgs.msg import (
    VehicleCommand,
    TrajectorySetpoint,
    OffboardControlMode,
    VehicleLocalPositionSetpoint
)

class LatencyLogger:
    """Tracks and logs setpoint receipt latency measurements"""

    def __init__(self):
        self.measurements = []
        self.last_setpoint_sent_time = 0.0
        self.last_setpoint_timestamp = 0
        self.total_setpoints_sent = 0
        self.total_receipts_confirmed = 0

    def record_setpoint_sent(self):
        """Record when a setpoint was sent"""
        self.last_setpoint_sent_time = time.time()
        self.total_setpoints_sent += 1

    def record_setpoint_receipt(self, px4_timestamp: int):
        """Record when PX4 confirmed receipt of setpoint"""
        if self.last_setpoint_sent_time > 0 and px4_timestamp != self.last_setpoint_timestamp:
            receipt_time = time.time()
            latency = receipt_time - self.last_setpoint_sent_time

            self.measurements.append({
                'sent_time': self.last_setpoint_sent_time,
                'receipt_time': receipt_time,
                'latency_ms': latency * 1000,
                'px4_timestamp': px4_timestamp
            })

            self.total_receipts_confirmed += 1
            self.last_setpoint_timestamp = px4_timestamp
            self.last_setpoint_sent_time = 0  # Reset to avoid duplicates

            return latency * 1000  # Return latency in ms
        return None

    def get_statistics(self):
        """Calculate summary statistics"""
        if not self.measurements:
            return None

        latencies = [m['latency_ms'] for m in self.measurements]
        return {
            'avg_ms': sum(latencies) / len(latencies),
            'min_ms': min(latencies),
            'max_ms': max(latencies),
            'count': len(latencies),
            'total_sent': self.total_setpoints_sent,
            'total_confirmed': self.total_receipts_confirmed
        }

    def save_to_file(self, filename):
        """Save measurements to JSON file"""
        stats = self.get_statistics()
        output = {
            'measurements': self.measurements,
            'statistics': stats,
            'timestamp': time.time()
        }

        with open(filename, 'w') as f:
            json.dump(output, f, indent=2)

        return stats

class DirectMissionPlannerWithLatency(Node):
    def __init__(self):
        super().__init__('direct_mission_planner_latency')

        # Use the QoS that we know works for commands
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publishers
        self.vehicle_command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        self.trajectory_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.offboard_control_mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)

        # Subscribers - NEW: Subscribe to setpoint receipt confirmation
        self.setpoint_confirmation_sub = self.create_subscription(
            VehicleLocalPositionSetpoint,
            '/fmu/out/vehicle_local_position_setpoint',
            self.setpoint_confirmation_callback,
            qos_profile
        )

        # Latency tracking
        self.latency_logger = LatencyLogger()
        self.last_latency_ms = None

        self.get_logger().info("🎯 Direct Mission Planner with Latency Measurement")

        # Mission state
        self.mission_active = False
        self.current_waypoint = 0
        self.waypoints = []
        self.mission_start_time = 0
        self.waypoint_start_time = 0

        # Control timer
        self.control_timer = self.create_timer(0.1, self.control_loop)

        # Status timer
        self.status_timer = self.create_timer(3.0, self.show_mission_progress)

    def setpoint_confirmation_callback(self, msg: VehicleLocalPositionSetpoint):
        """Handle setpoint receipt confirmations from PX4"""
        latency = self.latency_logger.record_setpoint_receipt(msg.timestamp)
        if latency is not None:
            self.last_latency_ms = latency
            # Only print occasionally to avoid spam
            if self.latency_logger.total_receipts_confirmed % 10 == 0:
                self.get_logger().info(f"📍 Setpoint receipt: {latency:.2f}ms")

    def get_px4_timestamp(self):
        return int(self.get_clock().now().nanoseconds // 1000)

    def send_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)

    def send_trajectory_setpoint(self, x, y, z):
        msg = TrajectorySetpoint()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = 0.0
        msg.yawspeed = float('nan')

        # Record send time for latency measurement
        self.latency_logger.record_setpoint_sent()

        self.trajectory_setpoint_pub.publish(msg)

    def send_vehicle_command(self, command, param1=0.0, param2=0.0):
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

    def control_loop(self):
        """Main control loop - sends setpoints and manages waypoints"""
        if self.mission_active and self.waypoints:
            self.send_offboard_control_mode()

            if self.current_waypoint < len(self.waypoints):
                target_wp = self.waypoints[self.current_waypoint]
                self.send_trajectory_setpoint(target_wp[0], target_wp[1], target_wp[2])

                # Time-based waypoint advancement
                time_at_waypoint = time.time() - self.waypoint_start_time
                expected_time = target_wp[3] if len(target_wp) > 3 else 8.0

                if time_at_waypoint >= expected_time:
                    self.advance_waypoint()

    def advance_waypoint(self):
        """Move to next waypoint"""
        elapsed = time.time() - self.mission_start_time
        self.get_logger().info(f"✅ Completed waypoint {self.current_waypoint} (T+{elapsed:.1f}s)")

        self.current_waypoint += 1
        self.waypoint_start_time = time.time()

        if self.current_waypoint >= len(self.waypoints):
            total_time = time.time() - self.mission_start_time
            self.get_logger().info(f"🏁 MISSION COMPLETED! Total time: {total_time:.1f}s")
            self.mission_active = False

            # Save latency measurements
            self.save_latency_data()

            # Auto-disarm after completion
            time.sleep(2.0)
            self.send_vehicle_command(400, 0.0)  # Disarm
            print("🎯 Mission complete with latency data saved!")
        else:
            next_wp = self.waypoints[self.current_waypoint]
            next_alt = -next_wp[2]
            self.get_logger().info(f"🎯 Moving to waypoint {self.current_waypoint}: ({next_wp[0]:.1f}, {next_wp[1]:.1f}, {next_alt:.1f}m)")

    def show_mission_progress(self):
        """Show mission progress with latency stats"""
        if self.mission_active and self.waypoints:
            elapsed = time.time() - self.mission_start_time
            wp_elapsed = time.time() - self.waypoint_start_time

            current_wp = self.waypoints[self.current_waypoint]
            target_alt = -current_wp[2]
            expected_time = current_wp[3] if len(current_wp) > 3 else 8.0

            progress_pct = min(100, (wp_elapsed / expected_time) * 100)

            stats = self.latency_logger.get_statistics()

            print(f"\n📊 Mission Progress (T+{elapsed:.1f}s)")
            print(f"   Waypoint: {self.current_waypoint + 1}/{len(self.waypoints)}")
            print(f"   Target: ({current_wp[0]:4.1f}, {current_wp[1]:4.1f}, {target_alt:4.1f}m)")
            print(f"   Progress: {progress_pct:5.1f}% ({wp_elapsed:.1f}s/{expected_time:.1f}s)")

            if stats:
                print(f"\n📍 Setpoint Receipt Latency:")
                print(f"   Latest: {self.last_latency_ms:.2f}ms" if self.last_latency_ms else "   Latest: N/A")
                print(f"   Average: {stats['avg_ms']:.2f}ms")
                print(f"   Min: {stats['min_ms']:.2f}ms | Max: {stats['max_ms']:.2f}ms")
                print(f"   Sent: {stats['total_sent']} | Confirmed: {stats['total_confirmed']}")

    def save_latency_data(self):
        """Save latency measurements to file"""
        timestamp = int(time.time())
        filename = f"setpoint_latency_log_{timestamp}.json"
        stats = self.latency_logger.save_to_file(filename)

        if stats:
            print(f"\n📊 LATENCY MEASUREMENT RESULTS")
            print(f"=" * 50)
            print(f"Average latency: {stats['avg_ms']:.2f}ms")
            print(f"Min latency: {stats['min_ms']:.2f}ms")
            print(f"Max latency: {stats['max_ms']:.2f}ms")
            print(f"Total measurements: {stats['count']}")
            print(f"Total setpoints sent: {stats['total_sent']}")
            print(f"Total confirmed: {stats['total_confirmed']}")
            print(f"=" * 50)
            print(f"💾 Data saved to: {filename}")

    def create_timed_mission(self):
        """Create mission with time-based waypoint completion"""
        # Format: (x, y, z, time_seconds)
        self.waypoints = [
            (0, 0, -10, 6.0),     # Takeoff to 10m - 6 seconds
            (20, 0, -10, 10.0),   # North 20m - 10 seconds
            (20, 20, -10, 8.0),   # East 20m - 8 seconds
            (0, 20, -10, 10.0),   # South 20m - 10 seconds
            (0, 0, -10, 8.0),     # Return home - 8 seconds
            (0, 0, -2, 6.0),      # Descend - 6 seconds
        ]

        total_time = sum(wp[3] for wp in self.waypoints)
        total_distance = 0

        for i in range(1, len(self.waypoints)):
            wp1, wp2 = self.waypoints[i-1], self.waypoints[i]
            dx, dy, dz = wp2[0] - wp1[0], wp2[1] - wp1[1], wp2[2] - wp1[2]
            total_distance += math.sqrt(dx*dx + dy*dy + dz*dz)

        self.get_logger().info(f"🗺️  Timed Mission Created:")
        self.get_logger().info(f"   Pattern: 20x20m square at 10m altitude")
        self.get_logger().info(f"   Waypoints: {len(self.waypoints)}")
        self.get_logger().info(f"   Distance: {total_distance:.1f}m")
        self.get_logger().info(f"   Estimated time: {total_time:.0f}s")

        print("\n📋 Mission Plan:")
        for i, wp in enumerate(self.waypoints):
            alt = -wp[2]
            print(f"   WP{i}: ({wp[0]:4.0f}, {wp[1]:4.0f}, {alt:4.1f}m) - {wp[3]:.0f}s")

    def start_mission(self):
        """Start the mission"""
        if not self.waypoints:
            self.create_timed_mission()

        # Reset latency logger for new mission
        self.latency_logger = LatencyLogger()

        self.get_logger().info("🚀 Starting mission with latency measurement...")
        self.current_waypoint = 0
        self.mission_active = True
        self.mission_start_time = time.time()
        self.waypoint_start_time = time.time()

        print("\n🎯 Mission Active with Latency Tracking!")
        print("   ✅ Measuring setpoint receipt latency")
        print("   ✅ Real-time trajectory control")
        print("   ✅ Autonomous waypoint navigation")
        print("\n   Watch for latency measurements...")

        # Start the proven sequence
        time.sleep(1.0)  # Let setpoints start
        self.send_vehicle_command(176, 1.0, 6.0)  # Offboard mode
        time.sleep(0.5)
        self.send_vehicle_command(400, 1.0)  # Arm

    def stop_mission(self):
        """Stop mission and save data"""
        self.mission_active = False
        self.send_vehicle_command(400, 0.0)  # Disarm
        self.save_latency_data()
        self.get_logger().info("🛑 Mission stopped")

def signal_handler(sig, frame):
    print('\n🎯 Mission Planner shutting down...')
    rclpy.shutdown()
    sys.exit(0)

def main():
    signal.signal(signal.SIGINT, signal_handler)
    rclpy.init()

    try:
        planner = DirectMissionPlannerWithLatency()

        # Start ROS2
        ros_thread = threading.Thread(target=rclpy.spin, args=(planner,))
        ros_thread.daemon = True
        ros_thread.start()

        print("🎯 Direct Mission Planner with Latency Measurement")
        print("=" * 50)
        print("✅ Measures setpoint receipt latency")
        print("✅ VehicleLocalPositionSetpoint tracking")
        print("✅ Low-latency ROS2 communication")
        print("✅ Autonomous waypoint navigation")
        print("=" * 50)

        print("\nCommands:")
        print("  1 - Create square mission (20x20m)")
        print("  2 - Start mission")
        print("  3 - Stop mission")
        print("  4 - Show latency stats")
        print("  q - Quit")

        while True:
            try:
                cmd = input("\nCommand: ").strip()

                if cmd == '1':
                    planner.create_timed_mission()
                    print("✅ Mission created and ready")
                elif cmd == '2':
                    planner.start_mission()
                elif cmd == '3':
                    planner.stop_mission()
                elif cmd == '4':
                    stats = planner.latency_logger.get_statistics()
                    if stats:
                        print(f"\n📊 Current Latency Statistics:")
                        print(f"   Average: {stats['avg_ms']:.2f}ms")
                        print(f"   Min: {stats['min_ms']:.2f}ms")
                        print(f"   Max: {stats['max_ms']:.2f}ms")
                        print(f"   Measurements: {stats['count']}")
                        print(f"   Sent: {stats['total_sent']} | Confirmed: {stats['total_confirmed']}")
                    else:
                        print("No latency data yet - start mission first")
                elif cmd == 'q':
                    break
                else:
                    print("❓ Unknown command")

            except KeyboardInterrupt:
                break

    except Exception as e:
        print(f"❌ Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()
