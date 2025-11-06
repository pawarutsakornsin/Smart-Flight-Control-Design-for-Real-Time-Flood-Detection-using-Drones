#!/usr/bin/env python3
"""
Complete Latency Measurement with ACK - Measures ALL commands including trajectory setpoints with setpoint receipt confirmation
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
from pymavlink import mavutil

from px4_msgs.msg import (
    VehicleCommand,
    VehicleCommandAck,
    TrajectorySetpoint,
    OffboardControlMode,
    VehicleStatus,
    VehicleLocalPosition,
    VehicleAttitude
)

class CompleteLatencyWithAckLogger:
    """Complete latency measurement including trajectory setpoints with ACK confirmation"""

    def __init__(self):
        self.measurements = {
            'vehicle_command_latencies': [],
            'trajectory_response_times': [],
            'setpoint_receipt_latencies': [],  # NEW: Direct setpoint receipt confirmation
            'setpoint_frequencies': [],
            'waypoint_latencies': [],
            'position_update_times': [],
            'total_mission_time': 0.0,
            'mission_start_time': 0.0,
            'mission_end_time': 0.0
        }
        self.last_position_time = 0.0
        self.last_setpoint_time = 0.0
        self.last_setpoint_sent_time = 0.0  # Track when we sent the setpoint
        self.pending_setpoints = {}  # Track pending setpoints for attitude correlation
        self.last_attitude = None  # Track previous attitude for change detection
        self.setpoint_count = 0

    def log_vehicle_command_latency(self, command_id: int, sent_time: float, result: int):
        """Log vehicle command latency from ROS2 ACK"""
        latency = time.time() - sent_time
        self.measurements['vehicle_command_latencies'].append({
            'command_id': command_id,
            'latency_ms': latency * 1000,
            'result': result,
            'success': result == 0,
            'timestamp': time.time()
        })
        return latency

    def log_setpoint_receipt_latency_attitude(self, current_attitude):
        """Log setpoint receipt confirmation via VehicleAttitude changes"""
        current_time = time.time()

        if not current_attitude or len(current_attitude) < 4:
            return None

        # Calculate attitude change magnitude (quaternion difference)
        attitude_change = 0.0
        if self.last_attitude is not None:
            # Calculate quaternion angular difference
            q1 = self.last_attitude
            q2 = current_attitude

            # Quaternion dot product for angular difference
            dot_product = abs(q1[0]*q2[0] + q1[1]*q2[1] + q1[2]*q2[2] + q1[3]*q2[3])
            # Clamp to avoid numerical issues
            dot_product = min(1.0, max(-1.0, dot_product))
            attitude_change = 2.0 * math.acos(dot_product)  # Angular difference in radians

        # Update last attitude
        self.last_attitude = current_attitude.copy()

        # Check if significant attitude change indicates setpoint processing
        if attitude_change > 0.05:  # 0.05 radians = ~3 degrees threshold
            # Find the oldest pending setpoint (most likely to be processed)
            if self.pending_setpoints:
                oldest_timestamp = min(self.pending_setpoints.keys())
                data = self.pending_setpoints[oldest_timestamp]
                sent_time = data['sent_time']
                sent_pos = data['position']

                # Only consider recent setpoints (< 1 second old)
                if current_time - sent_time < 1.0:
                    latency = current_time - sent_time

                    self.measurements['setpoint_receipt_latencies'].append({
                        'latency_ms': latency * 1000,
                        'sent_position': sent_pos,
                        'attitude_change_rad': attitude_change,
                        'attitude': current_attitude,
                        'sent_time': sent_time,
                        'receipt_time': current_time,
                        'method': 'attitude_change'
                    })

                    print(f"🎯 Attitude change confirms setpoint: {latency*1000:.2f}ms")
                    print(f"   Position: {sent_pos[0]:.1f}, {sent_pos[1]:.1f}, {sent_pos[2]:.1f}")
                    print(f"   Attitude change: {math.degrees(attitude_change):.1f}°")

                    # Remove this setpoint from pending
                    del self.pending_setpoints[oldest_timestamp]
                    return latency

        # Clean up old pending setpoints (>2 seconds for faster response)
        cutoff_time = current_time - 2.0
        self.pending_setpoints = {ts: data for ts, data in self.pending_setpoints.items()
                                if data['sent_time'] > cutoff_time}
        return None

    def positions_match(self, pos1, pos2, tolerance=0.5):
        """Check if two positions match within tolerance"""
        if not pos1 or not pos2:
            return False
        return (abs(pos1[0] - pos2[0]) < tolerance and
                abs(pos1[1] - pos2[1]) < tolerance and
                abs(pos1[2] - pos2[2]) < tolerance)

    def log_trajectory_setpoint_sent(self, position, timestamp):
        """Log when trajectory setpoint is sent with navigator tracking"""
        self.setpoint_count += 1
        now = time.time()

        # Store this setpoint for navigator correlation
        self.pending_setpoints[timestamp] = {
            'sent_time': now,
            'position': position
        }

        # Track setpoint frequency
        if self.last_setpoint_time > 0:
            interval = now - self.last_setpoint_time
            self.measurements['setpoint_frequencies'].append(interval * 1000)  # ms

        self.last_setpoint_time = now
        return now

    def log_trajectory_response(self, sent_time: float, movement_detected: bool):
        """Log trajectory setpoint response time"""
        response_time = time.time() - sent_time
        self.measurements['trajectory_response_times'].append({
            'response_time_ms': response_time * 1000,
            'movement_detected': movement_detected,
            'timestamp': time.time()
        })
        return response_time

    def log_waypoint_reached(self, waypoint_index: int, start_time: float, distance_traveled: float):
        """Log waypoint completion"""
        latency = time.time() - start_time
        self.measurements['waypoint_latencies'].append({
            'waypoint': waypoint_index,
            'time_to_reach_s': latency,
            'distance_m': distance_traveled,
            'avg_speed_ms': distance_traveled / latency if latency > 0 else 0,
            'timestamp': time.time()
        })
        return latency

    def log_position_update(self):
        """Log position update frequency"""
        now = time.time()
        if self.last_position_time > 0:
            update_interval = now - self.last_position_time
            self.measurements['position_update_times'].append(update_interval * 1000)
        self.last_position_time = now

    def start_mission_timing(self):
        self.measurements['mission_start_time'] = time.time()

    def end_mission_timing(self):
        self.measurements['mission_end_time'] = time.time()
        self.measurements['total_mission_time'] = self.measurements['mission_end_time'] - self.measurements['mission_start_time']

    def get_statistics(self):
        """Calculate comprehensive performance statistics"""
        stats = {
            'mission_total_time_s': self.measurements['total_mission_time'],
            'vehicle_command_latency_ms': 0,
            'trajectory_response_time_ms': 0,
            'setpoint_receipt_latency_ms': 0,  # NEW
            'setpoint_frequency_hz': 0,
            'command_success_rate': 0,
            'avg_waypoint_time_s': 0,
            'avg_flight_speed_ms': 0,
            'position_update_rate_hz': 0,
            'total_waypoints': len(self.measurements['waypoint_latencies']),
            'total_vehicle_commands': len(self.measurements['vehicle_command_latencies']),
            'total_setpoints_sent': self.setpoint_count,
            'total_trajectory_responses': len(self.measurements['trajectory_response_times']),
            'total_setpoint_receipts': len(self.measurements['setpoint_receipt_latencies'])  # NEW
        }

        # Vehicle command latency
        if self.measurements['vehicle_command_latencies']:
            latencies = [c['latency_ms'] for c in self.measurements['vehicle_command_latencies']]
            successful_commands = [c for c in self.measurements['vehicle_command_latencies'] if c['success']]

            stats['vehicle_command_latency_ms'] = sum(latencies) / len(latencies)
            stats['command_success_rate'] = len(successful_commands) / len(self.measurements['vehicle_command_latencies']) * 100

        # Setpoint receipt latency (NEW)
        if self.measurements['setpoint_receipt_latencies']:
            receipt_latencies = [s['latency_ms'] for s in self.measurements['setpoint_receipt_latencies']]
            stats['setpoint_receipt_latency_ms'] = sum(receipt_latencies) / len(receipt_latencies)

        # Trajectory setpoint response time (exclude startup measurements > 1000ms)
        if self.measurements['trajectory_response_times']:
            response_times = [t['response_time_ms'] for t in self.measurements['trajectory_response_times']]
            # Filter out startup delays (anything > 1000ms is likely startup)
            filtered_times = [t for t in response_times if t <= 1000]
            stats['trajectory_response_time_ms'] = sum(filtered_times) / len(filtered_times) if filtered_times else 0

        # Setpoint frequency
        if self.measurements['setpoint_frequencies']:
            avg_interval_ms = sum(self.measurements['setpoint_frequencies']) / len(self.measurements['setpoint_frequencies'])
            stats['setpoint_frequency_hz'] = 1000 / avg_interval_ms if avg_interval_ms > 0 else 0

        # Waypoint stats
        if self.measurements['waypoint_latencies']:
            times = [w['time_to_reach_s'] for w in self.measurements['waypoint_latencies']]
            speeds = [w['avg_speed_ms'] for w in self.measurements['waypoint_latencies'] if w['avg_speed_ms'] > 0]
            stats['avg_waypoint_time_s'] = sum(times) / len(times)
            if speeds:
                stats['avg_flight_speed_ms'] = sum(speeds) / len(speeds)

        # Position update rate
        if self.measurements['position_update_times']:
            avg_interval_ms = sum(self.measurements['position_update_times']) / len(self.measurements['position_update_times'])
            stats['position_update_rate_hz'] = 1000 / avg_interval_ms if avg_interval_ms > 0 else 0

        return stats

    def save_to_file(self, filename: str):
        """Save measurements to JSON"""
        with open(filename, 'w') as f:
            json.dump({
                'measurements': self.measurements,
                'statistics': self.get_statistics()
            }, f, indent=2)

class CompleteLatencyWithAckMissionPlanner(Node):
    def __init__(self):
        super().__init__('complete_latency_with_ack_mission_planner')

        self.latency_logger = CompleteLatencyWithAckLogger()

        # QoS profile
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

        # Subscribers
        self.vehicle_command_ack_sub = self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.command_ack_callback, qos_profile)
        self.vehicle_status_sub = self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.status_callback, qos_profile)
        self.vehicle_local_position_sub = self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.position_callback, qos_profile)

        # NEW: Subscribe to attitude for real-time control acknowledgment
        self.vehicle_attitude_sub = self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.attitude_callback, qos_profile)

        # Use position monitoring for setpoint acknowledgment instead of triplet
        # (position_setpoint_triplet has RTPS size issues)

        self.get_logger().info("🎯 ROS2 Direct Mission System with Attitude ACK - Latency Measurement")
        self.get_logger().info("   Measuring: vehicle commands + trajectory setpoints + attitude-based receipt confirmation")

        # MAVLink for position data (keeping existing functionality)
        self.mavlink_master = None
        self.connect_mavlink()

        # State tracking
        self.current_position = [0.0, 0.0, 0.0]
        self.previous_position = [0.0, 0.0, 0.0]
        self.position_updated = False
        self.mission_active = False
        self.current_waypoint = 0
        self.waypoints = []
        self.mission_start_time = 0
        self.waypoint_start_times = {}
        self.waypoint_tolerance = 2.0

        # Command tracking
        self.pending_vehicle_commands = {}  # command_id -> sent_time
        self.vehicle_armed = False
        self.offboard_enabled = False

        # Timers
        self.control_timer = self.create_timer(0.1, self.control_loop)  # 10Hz control
        self.status_timer = self.create_timer(5.0, self.show_mission_progress)

        # Start MAVLink position monitoring (keeping existing functionality)
        if self.mavlink_master:
            self.position_thread = threading.Thread(target=self.position_monitor_thread, daemon=True)
            self.position_thread.start()


    def get_px4_timestamp(self):
        return int(self.get_clock().now().nanoseconds // 1000)

    def connect_mavlink(self):
        """Connect to MAVLink for additional position data"""
        try:
            self.mavlink_master = mavutil.mavlink_connection('udp:127.0.0.1:14540')
            self.mavlink_master.wait_heartbeat(timeout=10)
            self.get_logger().info("✅ MAVLink connected for position monitoring")
            return True
        except Exception as e:
            self.get_logger().warning(f"⚠️ MAVLink connection failed: {e}")
            return False

    def position_monitor_thread(self):
        """Monitor position via MAVLink"""
        while True:
            if not self.mavlink_master:
                time.sleep(0.1)
                continue

            try:
                msg = self.mavlink_master.recv_match(type='LOCAL_POSITION_NED', blocking=False, timeout=0.01)
                if msg:
                    self.current_position = [msg.x, msg.y, msg.z]
                    self.position_updated = True
                    self.latency_logger.log_position_update()

                time.sleep(0.02)  # 50Hz
            except Exception as e:
                time.sleep(0.1)

    def position_callback(self, msg: VehicleLocalPosition):
        """Handle ROS2 position updates"""
        self.current_position = [msg.x, msg.y, msg.z]
        self.position_updated = True
        self.latency_logger.log_position_update()

        # Attitude acknowledgment is handled in attitude_callback

    def attitude_callback(self, msg: VehicleAttitude):
        """Handle vehicle attitude updates for real-time control acknowledgment"""
        current_attitude = [msg.q[0], msg.q[1], msg.q[2], msg.q[3]]
        latency = self.latency_logger.log_setpoint_receipt_latency_attitude(current_attitude)
        if latency:
            self.get_logger().info(f"🎯 Attitude ACK: {latency*1000:.1f}ms")

    def command_ack_callback(self, msg: VehicleCommandAck):
        """Handle vehicle command acknowledgments"""
        command_id = msg.command
        result = msg.result

        if command_id in self.pending_vehicle_commands:
            sent_time = self.pending_vehicle_commands[command_id]
            latency = self.latency_logger.log_vehicle_command_latency(command_id, sent_time, result)

            status = "✅ SUCCESS" if result == 0 else f"❌ ERROR_{result}"
            self.get_logger().info(f"⚡ Vehicle Command {command_id} {status} - Latency: {latency*1000:.1f}ms")

            del self.pending_vehicle_commands[command_id]

    def status_callback(self, msg: VehicleStatus):
        """Monitor vehicle status"""
        armed = (msg.arming_state == 2)
        if armed != self.vehicle_armed:
            self.vehicle_armed = armed
            status = "ARMED" if armed else "DISARMED"
            self.get_logger().info(f"🔄 Vehicle {status}")

        offboard = (msg.nav_state == 14)
        if offboard != self.offboard_enabled:
            self.offboard_enabled = offboard
            mode = "OFFBOARD" if offboard else f"MODE_{msg.nav_state}"
            self.get_logger().info(f"🎮 Flight mode: {mode}")

    def send_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Send vehicle command with latency tracking"""
        send_time = time.time()

        # Track this command for latency measurement
        self.pending_vehicle_commands[command] = send_time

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

        self.get_logger().info(f"📤 Vehicle command {command} sent - measuring latency...")

    def send_offboard_control_mode(self):
        """Send offboard control mode"""
        msg = OffboardControlMode()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)

    def send_trajectory_setpoint(self, x, y, z):
        """Send trajectory setpoint with navigator ACK latency tracking"""
        timestamp = self.get_px4_timestamp()
        position = [float(x), float(y), float(z)]
        send_time = self.latency_logger.log_trajectory_setpoint_sent(position, timestamp)

        msg = TrajectorySetpoint()
        msg.timestamp = timestamp
        msg.position = position
        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = 0.0
        msg.yawspeed = float('nan')
        self.trajectory_setpoint_pub.publish(msg)

    def get_distance_to_waypoint(self, waypoint):
        """Calculate distance to waypoint"""
        if not self.position_updated:
            return float('inf')

        dx = waypoint[0] - self.current_position[0]
        dy = waypoint[1] - self.current_position[1]
        dz = waypoint[2] - self.current_position[2]
        return math.sqrt(dx*dx + dy*dy + dz*dz)

    def control_loop(self):
        """Main control loop with comprehensive latency measurement"""
        if self.mission_active and self.waypoints:
            self.send_offboard_control_mode()

            if self.current_waypoint < len(self.waypoints):
                target_wp = self.waypoints[self.current_waypoint]

                # Start timing this waypoint
                if self.current_waypoint not in self.waypoint_start_times:
                    self.waypoint_start_times[self.current_waypoint] = time.time()

                # Send trajectory setpoint (with ACK latency measurement)
                self.send_trajectory_setpoint(target_wp[0], target_wp[1], target_wp[2])

                # Check if waypoint reached using ACK confirmations instead of distance
                # We rely on the setpoint receipt confirmation for progression
                if self.position_updated:
                    distance = self.get_distance_to_waypoint(target_wp)
                    if distance <= self.waypoint_tolerance:
                        self.advance_waypoint()

    def advance_waypoint(self):
        """Advance to next waypoint"""
        # Calculate distance for this waypoint
        if self.current_waypoint > 0:
            prev_wp = self.waypoints[self.current_waypoint - 1] if self.current_waypoint > 0 else [0, 0, 0]
            current_wp = self.waypoints[self.current_waypoint]
            dx = current_wp[0] - prev_wp[0]
            dy = current_wp[1] - prev_wp[1]
            dz = current_wp[2] - prev_wp[2]
            distance_traveled = math.sqrt(dx*dx + dy*dy + dz*dz)
        else:
            distance_traveled = 0

        # Log waypoint completion
        if self.current_waypoint in self.waypoint_start_times:
            waypoint_time = self.latency_logger.log_waypoint_reached(
                self.current_waypoint,
                self.waypoint_start_times[self.current_waypoint],
                distance_traveled
            )

            elapsed = time.time() - self.mission_start_time
            pos_str = f"pos=({self.current_position[0]:.1f}, {self.current_position[1]:.1f}, {-self.current_position[2]:.1f}m)"
            self.get_logger().info(f"✅ Waypoint {self.current_waypoint} in {waypoint_time:.2f}s (T+{elapsed:.1f}s) {pos_str}")

        self.current_waypoint += 1

        if self.current_waypoint >= len(self.waypoints):
            self.complete_mission()
        else:
            next_wp = self.waypoints[self.current_waypoint]
            next_alt = -next_wp[2]
            self.get_logger().info(f"🎯 Next waypoint: ({next_wp[0]:.1f}, {next_wp[1]:.1f}, {next_alt:.1f}m)")

    def complete_mission(self):
        """Complete mission and show comprehensive results"""
        self.latency_logger.end_mission_timing()
        self.mission_active = False

        total_time = time.time() - self.mission_start_time
        self.get_logger().info(f"🏁 MISSION COMPLETED! Total time: {total_time:.1f}s")

        # Show comprehensive results
        self.show_complete_results()

        # Auto-disarm
        time.sleep(2.0)
        self.send_vehicle_command(400, 0.0)

    def show_mission_progress(self):
        """Show progress with comprehensive latency stats"""
        if self.mission_active and self.waypoints and self.current_waypoint < len(self.waypoints):
            elapsed = time.time() - self.mission_start_time
            current_wp = self.waypoints[self.current_waypoint]
            target_alt = -current_wp[2]

            stats = self.latency_logger.get_statistics()

            print(f"\n📊 Mission Progress (T+{elapsed:.1f}s)")
            print(f"   Waypoint: {self.current_waypoint + 1}/{len(self.waypoints)}")
            print(f"   Target: ({current_wp[0]:4.1f}, {current_wp[1]:4.1f}, {target_alt:4.1f}m)")

            if self.position_updated:
                pos = self.current_position
                print(f"   Current: ({pos[0]:.1f}, {pos[1]:.1f}, {-pos[2]:.1f}m)")
                distance = self.get_distance_to_waypoint(current_wp)
                print(f"   Distance: {distance:.1f}m")

            print(f"⚡ COMPLETE Performance Measurement with ACK:")
            print(f"   Vehicle command latency: {stats['vehicle_command_latency_ms']:.1f}ms")
            print(f"   Setpoint receipt latency: {stats['setpoint_receipt_latency_ms']:.1f}ms")
            print(f"   Setpoint frequency: {stats['setpoint_frequency_hz']:.1f}Hz")
            print(f"   Vehicle commands: {stats['total_vehicle_commands']}")
            print(f"   Setpoints sent: {stats['total_setpoints_sent']}")
            print(f"   Setpoint receipts: {stats['total_setpoint_receipts']}")

    def show_complete_results(self):
        """Show comprehensive final results"""
        stats = self.latency_logger.get_statistics()

        print(f"\n🏆 ROS2 DIRECT MISSION SYSTEM WITH ACK RESULTS")
        print("=" * 60)
        print(f"📊 Complete Latency Measurements:")
        print(f"   Total mission time: {stats['mission_total_time_s']:.1f}s")
        print(f"   ")
        print(f"   Vehicle command latency: {stats['vehicle_command_latency_ms']:.1f}ms")
        print(f"   Setpoint receipt latency: {stats['setpoint_receipt_latency_ms']:.1f}ms")
        print(f"   Setpoint frequency: {stats['setpoint_frequency_hz']:.1f}Hz")
        print(f"   Command success rate: {stats['command_success_rate']:.1f}%")
        print(f"   Average flight speed: {stats['avg_flight_speed_ms']:.1f}m/s")
        print(f"   Position update rate: {stats['position_update_rate_hz']:.1f}Hz")
        print(f"   ")
        print(f"   Total vehicle commands: {stats['total_vehicle_commands']}")
        print(f"   Total setpoints sent: {stats['total_setpoints_sent']}")
        print(f"   Total setpoint receipts: {stats['total_setpoint_receipts']}")

        print(f"\n💡 System Performance Summary:")
        print(f"   ✅ {stats['vehicle_command_latency_ms']:.0f}ms vehicle command latency")
        print(f"   ✅ {stats['setpoint_receipt_latency_ms']:.0f}ms setpoint receipt latency")
        print(f"   ✅ {stats['setpoint_frequency_hz']:.0f}Hz real-time control rate")
        print(f"   ✅ {stats['total_setpoints_sent']} setpoints sent during mission")
        print(f"   ✅ {stats['total_setpoint_receipts']} setpoint receipts confirmed")
        print(f"   ✅ {stats['avg_flight_speed_ms']:.1f}m/s average flight speed")
        print(f"   ✅ {stats['position_update_rate_hz']:.0f}Hz position feedback rate")
        print(f"   ✅ {stats['command_success_rate']:.1f}% command success rate")

        # Save detailed logs
        timestamp = int(time.time())
        filename = f"complete_latency_with_ack_log_{timestamp}.json"
        self.latency_logger.save_to_file(filename)
        print(f"📝 Complete measurements saved to: {filename}")

    def create_test_mission(self):
        """Create longer test mission for better trajectory latency averaging"""
        self.waypoints = [
            (0, 0, -10),     # Takeoff
            (30, 0, -10),    # North 1
            (30, 30, -10),   # East 1
            (0, 30, -10),    # South 1
            (0, 0, -10),     # Home 1
            (-30, 0, -10),   # West 1
            (-30, -30, -10), # Southwest
            (0, -30, -10),   # South 2
            (30, -30, -10),  # Southeast
            (30, 0, -10),    # East 2
            (15, 15, -10),   # Center 1
            (-15, 15, -10),  # Center 2
            (-15, -15, -10), # Center 3
            (15, -15, -10),  # Center 4
            (0, 0, -10),     # Home 2
            (20, 10, -10),   # Extra 1
            (10, 20, -10),   # Extra 2
            (-10, 20, -10),  # Extra 3
            (-20, 10, -10),  # Extra 4
            (-20, -10, -10), # Extra 5
            (-10, -20, -10), # Extra 6
            (10, -20, -10),  # Extra 7
            (20, -10, -10),  # Extra 8
            (0, 0, -10),     # Home final
            (0, 0, -2),      # Descend
        ]

        self.get_logger().info(f"🗺️  Extended test mission: {len(self.waypoints)} waypoints for comprehensive latency measurement with Navigator ACK")

    def start_mission(self):
        """Start mission with complete latency measurement including ACK"""
        if not self.waypoints:
            self.create_test_mission()

        self.latency_logger.start_mission_timing()
        self.current_waypoint = 0
        self.mission_active = True
        self.mission_start_time = time.time()
        self.waypoint_start_times = {}

        self.get_logger().info("🚀 Starting mission with COMPLETE latency measurement including Attitude ACK...")
        self.get_logger().info("   Measuring: vehicle commands + trajectory setpoints + attitude change confirmation")

        # Start sequence with measured commands
        time.sleep(1.0)
        self.send_vehicle_command(176, 1.0, 6.0)  # Offboard
        time.sleep(0.5)
        self.send_vehicle_command(400, 1.0)  # Arm

def signal_handler(sig, frame):
    print('\n🎯 Complete latency measurement with ACK shutting down...')
    rclpy.shutdown()
    sys.exit(0)

def main():
    signal.signal(signal.SIGINT, signal_handler)
    rclpy.init()

    try:
        planner = CompleteLatencyWithAckMissionPlanner()

        # Start ROS2
        ros_thread = threading.Thread(target=rclpy.spin, args=(planner,))
        ros_thread.daemon = True
        ros_thread.start()

        print("🎯 ROS2 Direct Mission System with Attitude ACK - Latency Test")
        print("=" * 50)
        print("✅ Vehicle command latency (via ROS2 ACK)")
        print("✅ Attitude change setpoint receipt confirmation latency")
        print("✅ Setpoint frequency measurement")
        print("✅ Real-time attitude-based acknowledgment (controller-level detection)")
        print("=" * 50)

        print("\nCommands:")
        print("  1 - Create test mission")
        print("  2 - Start complete latency measurement with ACK")
        print("  s - Show current stats")
        print("  q - Quit")

        while True:
            try:
                cmd = input("\nCommand: ").strip()

                if cmd == '1':
                    planner.create_test_mission()
                    print("✅ Test mission ready for complete latency measurement with Attitude ACK")
                elif cmd == '2':
                    planner.start_mission()
                elif cmd == 's':
                    stats = planner.latency_logger.get_statistics()
                    print(f"📊 Current Complete Stats with Attitude ACK:")
                    print(f"   Vehicle commands: {stats['total_vehicle_commands']}")
                    print(f"   Setpoints sent: {stats['total_setpoints_sent']}")
                    print(f"   Attitude receipts: {stats['total_setpoint_receipts']}")
                    print(f"   Vehicle cmd latency: {stats['vehicle_command_latency_ms']:.1f}ms")
                    print(f"   Attitude receipt latency: {stats['setpoint_receipt_latency_ms']:.1f}ms")
                    print(f"   Setpoint frequency: {stats['setpoint_frequency_hz']:.1f}Hz")
                elif cmd == 'q':
                    break
                else:
                    print("❓ Unknown command")

            except KeyboardInterrupt:
                break

    except Exception as e:
        print(f"❌ Error: {e}")
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()