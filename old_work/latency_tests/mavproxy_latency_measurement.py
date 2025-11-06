#!/usr/bin/env python3
"""
MAVProxy-based Latency Measurement - Same metrics as complete_latency_measurement.py
Measures vehicle commands, trajectory setpoints, response times, and waypoint performance
"""

import time
import math
import json
import threading
import signal
import sys
from pymavlink import mavutil

class MAVProxyLatencyLogger:
    """MAVProxy latency measurement matching ROS2 version"""

    def __init__(self):
        self.measurements = {
            'vehicle_command_latencies': [],
            'trajectory_response_times': [],
            'setpoint_frequencies': [],
            'waypoint_latencies': [],
            'position_update_times': [],
            'total_mission_time': 0.0,
            'mission_start_time': 0.0,
            'mission_end_time': 0.0
        }
        self.last_position_time = 0.0
        self.last_setpoint_time = 0.0
        self.setpoint_count = 0

    def log_vehicle_command_latency(self, command_id: int, sent_time: float, result: int):
        """Log vehicle command latency from MAVLink ACK"""
        latency = time.time() - sent_time
        self.measurements['vehicle_command_latencies'].append({
            'command_id': command_id,
            'latency_ms': latency * 1000,
            'result': result,
            'success': result == 0,
            'timestamp': time.time()
        })
        return latency

    def log_trajectory_setpoint_sent(self):
        """Log when trajectory setpoint is sent"""
        self.setpoint_count += 1
        now = time.time()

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
            'setpoint_frequency_hz': 0,
            'command_success_rate': 0,
            'avg_waypoint_time_s': 0,
            'avg_flight_speed_ms': 0,
            'position_update_rate_hz': 0,
            'total_waypoints': len(self.measurements['waypoint_latencies']),
            'total_vehicle_commands': len(self.measurements['vehicle_command_latencies']),
            'total_setpoints_sent': self.setpoint_count,
            'total_trajectory_responses': len(self.measurements['trajectory_response_times'])
        }

        # Vehicle command latency
        if self.measurements['vehicle_command_latencies']:
            latencies = [c['latency_ms'] for c in self.measurements['vehicle_command_latencies']]
            successful_commands = [c for c in self.measurements['vehicle_command_latencies'] if c['success']]

            stats['vehicle_command_latency_ms'] = sum(latencies) / len(latencies)
            stats['command_success_rate'] = len(successful_commands) / len(self.measurements['vehicle_command_latencies']) * 100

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

class MAVProxyLatencyMissionPlanner:
    def __init__(self, connection_string='udp:127.0.0.1:14550'):
        self.latency_logger = MAVProxyLatencyLogger()

        # MAVLink connection
        print(f"🔗 Connecting to MAVProxy at {connection_string}...")
        self.master = mavutil.mavlink_connection(connection_string)

        # Wait for heartbeat
        print("⏳ Waiting for heartbeat...")
        self.master.wait_heartbeat(timeout=10)
        print("✅ MAVProxy connected!")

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
        self.pending_trajectory_setpoints = []  # list of sent_times for response measurement
        self.vehicle_armed = False
        self.vehicle_mode = None

        # Movement detection
        self.movement_threshold = 0.1  # 10cm movement to detect response

        # Control timing
        self.control_rate = 10.0  # 10Hz
        self.last_control_time = 0.0
        self.last_status_time = 0.0

        # Start message processing thread
        self.running = True
        self.message_thread = threading.Thread(target=self.message_loop, daemon=True)
        self.message_thread.start()

        print("🎯 MAVProxy Mission System - Latency Measurement")
        print("   Measuring: vehicle commands + trajectory setpoints + response times")

    def message_loop(self):
        """Process incoming MAVLink messages"""
        while self.running:
            try:
                msg = self.master.recv_match(blocking=False, timeout=0.01)
                if msg:
                    self.handle_message(msg)

                # Run control loop at fixed rate
                now = time.time()
                if now - self.last_control_time >= (1.0 / self.control_rate):
                    self.control_loop()
                    self.last_control_time = now

                # Show status every 5 seconds
                if now - self.last_status_time >= 5.0:
                    self.show_mission_progress()
                    self.last_status_time = now

                time.sleep(0.001)  # Small sleep to prevent busy wait

            except Exception as e:
                print(f"❌ Message loop error: {e}")
                time.sleep(0.1)

    def handle_message(self, msg):
        """Handle incoming MAVLink messages"""
        if msg.get_type() == 'LOCAL_POSITION_NED':
            self.current_position = [msg.x, msg.y, msg.z]
            self.position_updated = True
            self.latency_logger.log_position_update()
            self.check_trajectory_response()

        elif msg.get_type() == 'COMMAND_ACK':
            command_id = msg.command
            result = msg.result

            if command_id in self.pending_vehicle_commands:
                sent_time = self.pending_vehicle_commands[command_id]
                latency = self.latency_logger.log_vehicle_command_latency(command_id, sent_time, result)

                status = "✅ SUCCESS" if result == 0 else f"❌ ERROR_{result}"
                print(f"⚡ Vehicle Command {command_id} {status} - Latency: {latency*1000:.1f}ms")

                del self.pending_vehicle_commands[command_id]

        elif msg.get_type() == 'HEARTBEAT':
            # Track arming state
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed != self.vehicle_armed:
                self.vehicle_armed = armed
                status = "ARMED" if armed else "DISARMED"
                print(f"🔄 Vehicle {status}")

            # Track flight mode
            if hasattr(msg, 'custom_mode'):
                if msg.custom_mode != self.vehicle_mode:
                    self.vehicle_mode = msg.custom_mode
                    print(f"🎮 Flight mode: {msg.custom_mode}")

    def send_vehicle_command(self, command, param1=0.0, param2=0.0, param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0):
        """Send vehicle command with latency tracking"""
        send_time = time.time()

        # Track this command for latency measurement
        self.pending_vehicle_commands[command] = send_time

        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            command,
            0,  # confirmation
            param1, param2, param3, param4, param5, param6, param7
        )

        print(f"📤 Vehicle command {command} sent - measuring latency...")

    def send_offboard_mode(self):
        """Send offboard mode signal (equivalent to ROS2 OffboardControlMode)"""
        # This keeps the vehicle in offboard mode - no specific MAVLink message needed
        # Position targets automatically maintain offboard mode
        pass

    def send_position_target(self, x, y, z):
        """Send position target with latency tracking"""
        send_time = self.latency_logger.log_trajectory_setpoint_sent()

        # Store current position for movement detection
        self.previous_position = self.current_position.copy()

        # Only track trajectory response after flight has stabilized (skip first 5 seconds)
        if self.mission_active and (send_time - self.mission_start_time) > 5.0:
            self.pending_trajectory_setpoints.append({
                'sent_time': send_time,
                'target': [x, y, z],
                'start_position': self.previous_position.copy()
            })

        # Keep only recent setpoints (last 5 seconds)
        cutoff_time = send_time - 5.0
        self.pending_trajectory_setpoints = [sp for sp in self.pending_trajectory_setpoints if sp['sent_time'] > cutoff_time]

        # Send SET_POSITION_TARGET_LOCAL_NED message
        self.master.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms (ignored)
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,  # type_mask - only use position
            x, y, z,  # position
            0, 0, 0,  # velocity (ignored)
            0, 0, 0,  # acceleration (ignored)
            0, 0  # yaw, yaw_rate (ignored)
        )

    def check_trajectory_response(self):
        """Check for vehicle response to trajectory setpoints"""
        if not self.position_updated or not self.pending_trajectory_setpoints:
            return

        current_time = time.time()

        # Check each pending setpoint for response
        completed_setpoints = []

        for setpoint in self.pending_trajectory_setpoints:
            # Calculate movement since setpoint was sent
            start_pos = setpoint['start_position']
            dx = self.current_position[0] - start_pos[0]
            dy = self.current_position[1] - start_pos[1]
            dz = self.current_position[2] - start_pos[2]
            movement = math.sqrt(dx*dx + dy*dy + dz*dz)

            # Check if significant movement detected
            if movement > self.movement_threshold:
                response_time = self.latency_logger.log_trajectory_response(setpoint['sent_time'], True)
                completed_setpoints.append(setpoint)

            # Timeout old setpoints (no response after 2 seconds)
            elif current_time - setpoint['sent_time'] > 2.0:
                self.latency_logger.log_trajectory_response(setpoint['sent_time'], False)
                completed_setpoints.append(setpoint)

        # Remove completed setpoints
        for completed in completed_setpoints:
            if completed in self.pending_trajectory_setpoints:
                self.pending_trajectory_setpoints.remove(completed)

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
            # Send offboard mode signal continuously (like ROS2 version)
            self.send_offboard_mode()

            if self.current_waypoint < len(self.waypoints):
                target_wp = self.waypoints[self.current_waypoint]

                # Start timing this waypoint
                if self.current_waypoint not in self.waypoint_start_times:
                    self.waypoint_start_times[self.current_waypoint] = time.time()

                # Send position target (with latency measurement)
                self.send_position_target(target_wp[0], target_wp[1], target_wp[2])

                # Check if waypoint reached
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
            print(f"✅ Waypoint {self.current_waypoint} in {waypoint_time:.2f}s (T+{elapsed:.1f}s) {pos_str}")

        self.current_waypoint += 1

        if self.current_waypoint >= len(self.waypoints):
            self.complete_mission()
        else:
            next_wp = self.waypoints[self.current_waypoint]
            next_alt = -next_wp[2]
            print(f"🎯 Next waypoint: ({next_wp[0]:.1f}, {next_wp[1]:.1f}, {next_alt:.1f}m)")

    def complete_mission(self):
        """Complete mission and show comprehensive results"""
        self.latency_logger.end_mission_timing()
        self.mission_active = False

        total_time = time.time() - self.mission_start_time
        print(f"🏁 MISSION COMPLETED! Total time: {total_time:.1f}s")

        # Show comprehensive results
        self.show_complete_results()

        # Auto-disarm
        time.sleep(2.0)
        self.send_vehicle_command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)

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

            print(f"⚡ MAVProxy Performance Measurement:")
            print(f"   Vehicle command latency: {stats['vehicle_command_latency_ms']:.1f}ms")
            print(f"   Trajectory response time: {stats['trajectory_response_time_ms']:.1f}ms")
            print(f"   Setpoint frequency: {stats['setpoint_frequency_hz']:.1f}Hz")
            print(f"   Vehicle commands: {stats['total_vehicle_commands']}")
            print(f"   Setpoints sent: {stats['total_setpoints_sent']}")
            print(f"   Trajectory responses: {stats['total_trajectory_responses']}")

    def show_complete_results(self):
        """Show comprehensive final results"""
        stats = self.latency_logger.get_statistics()

        print(f"\n🏆 MAVPROXY MISSION SYSTEM RESULTS")
        print("=" * 60)
        print(f"📊 Complete Latency Measurements:")
        print(f"   Total mission time: {stats['mission_total_time_s']:.1f}s")
        print(f"   ")
        print(f"   Vehicle command latency: {stats['vehicle_command_latency_ms']:.1f}ms")
        print(f"   Trajectory response time: {stats['trajectory_response_time_ms']:.1f}ms")
        print(f"   Setpoint frequency: {stats['setpoint_frequency_hz']:.1f}Hz")
        print(f"   Command success rate: {stats['command_success_rate']:.1f}%")
        print(f"   Average flight speed: {stats['avg_flight_speed_ms']:.1f}m/s")
        print(f"   Position update rate: {stats['position_update_rate_hz']:.1f}Hz")
        print(f"   ")
        print(f"   Total vehicle commands: {stats['total_vehicle_commands']}")
        print(f"   Total setpoints sent: {stats['total_setpoints_sent']}")
        print(f"   Total trajectory responses: {stats['total_trajectory_responses']}")

        print(f"\n💡 System Performance Summary:")
        print(f"   ✅ {stats['vehicle_command_latency_ms']:.0f}ms vehicle command latency")
        print(f"   ✅ {stats['trajectory_response_time_ms']:.0f}ms trajectory response time")
        print(f"   ✅ {stats['setpoint_frequency_hz']:.0f}Hz real-time control rate")
        print(f"   ✅ {stats['total_setpoints_sent']} setpoints sent during mission")
        print(f"   ✅ {stats['avg_flight_speed_ms']:.1f}m/s average flight speed")
        print(f"   ✅ {stats['position_update_rate_hz']:.0f}Hz position feedback rate")
        print(f"   ✅ {stats['command_success_rate']:.1f}% command success rate")

        # Save detailed logs
        timestamp = int(time.time())
        filename = f"/home/mixer/TEEP/logs/mavproxy/mavproxy_latency_log_{timestamp}.json"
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

        print(f"🗺️  Extended test mission: {len(self.waypoints)} waypoints for comprehensive latency measurement")

    def start_mission(self):
        """Start mission with complete latency measurement"""
        if not self.waypoints:
            self.create_test_mission()

        self.latency_logger.start_mission_timing()
        self.current_waypoint = 0
        self.mission_active = True
        self.mission_start_time = time.time()
        self.waypoint_start_times = {}

        print("🚀 Starting mission with COMPLETE latency measurement...")
        print("   Measuring: vehicle commands + trajectory setpoints + responses")
        print(f"   Current position: ({self.current_position[0]:.1f}, {self.current_position[1]:.1f}, {-self.current_position[2]:.1f}m)")

        # Start sequence with measured commands (matching ROS2 version)
        time.sleep(1.0)
        self.send_vehicle_command(176, 1.0, 6.0)  # Offboard mode (MAV_CMD_DO_SET_MODE)
        time.sleep(0.5)
        self.send_vehicle_command(400, 1.0)  # Arm (MAV_CMD_COMPONENT_ARM_DISARM)
        # No takeoff command - just like ROS2 version

    def shutdown(self):
        """Clean shutdown"""
        self.running = False
        if hasattr(self, 'message_thread'):
            self.message_thread.join(timeout=1.0)
        self.master.close()

def signal_handler(sig, frame):
    print('\n🎯 MAVProxy latency measurement shutting down...')
    global planner
    if planner:
        planner.shutdown()
    sys.exit(0)

def main():
    global planner
    planner = None

    signal.signal(signal.SIGINT, signal_handler)

    try:
        # Connect to MAVProxy
        planner = MAVProxyLatencyMissionPlanner('udp:127.0.0.1:14550')

        print("🎯 MAVProxy Mission System - Latency Test")
        print("=" * 50)
        print("✅ Vehicle command latency (via MAVLink ACK)")
        print("✅ Trajectory setpoint response time")
        print("✅ Setpoint frequency measurement")
        print("✅ Movement detection for response timing")
        print("=" * 50)

        print("\nCommands:")
        print("  1 - Create test mission")
        print("  2 - Start complete latency measurement")
        print("  s - Show current stats")
        print("  q - Quit")

        while True:
            try:
                cmd = input("\nCommand: ").strip()

                if cmd == '1':
                    planner.create_test_mission()
                    print("✅ Test mission ready for complete latency measurement")
                elif cmd == '2':
                    planner.start_mission()
                elif cmd == 's':
                    stats = planner.latency_logger.get_statistics()
                    print(f"📊 Current MAVProxy Stats:")
                    print(f"   Vehicle commands: {stats['total_vehicle_commands']}")
                    print(f"   Setpoints sent: {stats['total_setpoints_sent']}")
                    print(f"   Trajectory responses: {stats['total_trajectory_responses']}")
                    print(f"   Vehicle cmd latency: {stats['vehicle_command_latency_ms']:.1f}ms")
                    print(f"   Trajectory response: {stats['trajectory_response_time_ms']:.1f}ms")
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
        if planner:
            planner.shutdown()

if __name__ == "__main__":
    main()