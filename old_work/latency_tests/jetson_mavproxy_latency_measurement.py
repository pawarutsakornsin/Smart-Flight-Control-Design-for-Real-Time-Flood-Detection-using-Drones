#!/usr/bin/env python3
"""
Jetson MAVProxy Latency Measurement - Measures latency via MAVProxy over Tailscale
This version uses pymavlink directly to send commands through MAVProxy connection
"""

import time
import math
import signal
import sys
import json
from pymavlink import mavutil

class JetsonLatencyLogger:
    """Latency measurement for MAVProxy commands"""

    def __init__(self):
        self.measurements = {
            'command_latencies': [],
            'waypoint_latencies': [],
            'position_update_times': [],
            'total_mission_time': 0.0,
            'mission_start_time': 0.0,
            'mission_end_time': 0.0
        }
        self.last_position_time = 0.0

    def log_command_latency(self, command_name: str, sent_time: float, ack_received: bool):
        """Log command latency"""
        latency = time.time() - sent_time
        self.measurements['command_latencies'].append({
            'command': command_name,
            'latency_ms': latency * 1000,
            'ack_received': ack_received,
            'timestamp': time.time()
        })
        return latency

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
        """Calculate performance statistics"""
        stats = {
            'mission_total_time_s': self.measurements['total_mission_time'],
            'command_latency_ms': 0,
            'avg_waypoint_time_s': 0,
            'avg_flight_speed_ms': 0,
            'position_update_rate_hz': 0,
            'total_waypoints': len(self.measurements['waypoint_latencies']),
            'total_commands': len(self.measurements['command_latencies']),
        }

        # Command latency
        if self.measurements['command_latencies']:
            latencies = [c['latency_ms'] for c in self.measurements['command_latencies']]
            stats['command_latency_ms'] = sum(latencies) / len(latencies)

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

class JetsonMissionPlanner:
    def __init__(self, connection_string='udp:0.0.0.0:14550'):
        self.latency_logger = JetsonLatencyLogger()

        # Connect to MAVProxy/PX4 over Tailscale
        print(f"🔌 Connecting to PX4 via MAVProxy at {connection_string}...")
        self.master = mavutil.mavlink_connection(connection_string)

        # Wait for heartbeat
        print("⏳ Waiting for heartbeat...")
        self.master.wait_heartbeat()
        print(f"✅ Connected! System {self.master.target_system} Component {self.master.target_component}")

        # State tracking
        self.current_position = [0.0, 0.0, 0.0]
        self.mission_active = False
        self.current_waypoint = 0
        self.waypoints = []
        self.mission_start_time = 0
        self.waypoint_start_times = {}
        self.waypoint_tolerance = 2.0

    def wait_for_command_ack(self, command, timeout=5.0):
        """Wait for command acknowledgment"""
        start_time = time.time()
        while time.time() - start_time < timeout:
            msg = self.master.recv_match(type='COMMAND_ACK', blocking=False, timeout=0.1)
            if msg and msg.command == command:
                return True, msg.result
        return False, None

    def send_command_with_latency(self, command_name, mav_command, param1=0, param2=0, param3=0, param4=0, param5=0, param6=0, param7=0):
        """Send MAVLink command with latency measurement"""
        send_time = time.time()

        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mav_command,
            0,  # confirmation
            param1, param2, param3, param4, param5, param6, param7
        )

        # Wait for ACK
        ack_received, result = self.wait_for_command_ack(mav_command, timeout=5.0)

        latency = self.latency_logger.log_command_latency(command_name, send_time, ack_received)

        if ack_received:
            status = "✅ SUCCESS" if result == 0 else f"❌ ERROR_{result}"
            print(f"⚡ {command_name} {status} - Latency: {latency*1000:.1f}ms")
        else:
            print(f"⚠️ {command_name} - No ACK received")

        return ack_received

    def update_position(self):
        """Update current position from telemetry"""
        msg = self.master.recv_match(type='LOCAL_POSITION_NED', blocking=False)
        if msg:
            self.current_position = [msg.x, msg.y, msg.z]
            self.latency_logger.log_position_update()
            return True
        return False

    def get_distance_to_waypoint(self, waypoint):
        """Calculate distance to waypoint"""
        dx = waypoint[0] - self.current_position[0]
        dy = waypoint[1] - self.current_position[1]
        dz = waypoint[2] - self.current_position[2]
        return math.sqrt(dx*dx + dy*dy + dz*dz)

    def goto_waypoint(self, x, y, z):
        """Send position target (NED frame)"""
        # MAV_FRAME_LOCAL_NED = 1
        # POSITION_TARGET_TYPEMASK - only position (0b0000111111111000 = 0x0DF8 = 3576)
        # We want positions only, so we set bits for velocities, accelerations, etc.
        type_mask = 0b0000111111111000

        self.master.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms
            self.master.target_system,
            self.master.target_component,
            1,  # MAV_FRAME_LOCAL_NED
            type_mask,
            x, y, z,  # position
            0, 0, 0,  # velocity
            0, 0, 0,  # acceleration
            0, 0      # yaw, yaw_rate
        )

    def control_loop(self):
        """Main control loop"""
        if not self.mission_active or not self.waypoints:
            return

        # Update position
        self.update_position()

        if self.current_waypoint < len(self.waypoints):
            target_wp = self.waypoints[self.current_waypoint]

            # Start timing this waypoint
            if self.current_waypoint not in self.waypoint_start_times:
                self.waypoint_start_times[self.current_waypoint] = time.time()

            # Send position target
            self.goto_waypoint(target_wp[0], target_wp[1], target_wp[2])

            # Check if waypoint reached
            distance = self.get_distance_to_waypoint(target_wp)
            if distance <= self.waypoint_tolerance:
                self.advance_waypoint()

    def advance_waypoint(self):
        """Advance to next waypoint"""
        # Calculate distance for this waypoint
        if self.current_waypoint > 0:
            prev_wp = self.waypoints[self.current_waypoint - 1]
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
        """Complete mission and show results"""
        self.latency_logger.end_mission_timing()
        self.mission_active = False

        total_time = time.time() - self.mission_start_time
        print(f"🏁 MISSION COMPLETED! Total time: {total_time:.1f}s")

        # Show results
        self.show_results()

        # Auto-disarm
        time.sleep(2.0)
        self.send_command_with_latency("DISARM", mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    def show_results(self):
        """Show final results"""
        stats = self.latency_logger.get_statistics()

        print(f"\n🏆 JETSON MAVPROXY MISSION RESULTS")
        print("=" * 60)
        print(f"📊 Latency Measurements:")
        print(f"   Total mission time: {stats['mission_total_time_s']:.1f}s")
        print(f"   Command latency: {stats['command_latency_ms']:.1f}ms")
        print(f"   Average flight speed: {stats['avg_flight_speed_ms']:.1f}m/s")
        print(f"   Position update rate: {stats['position_update_rate_hz']:.1f}Hz")
        print(f"   Total commands: {stats['total_commands']}")
        print(f"   Total waypoints: {stats['total_waypoints']}")

        # Save detailed logs
        timestamp = int(time.time())
        filename = f"/home/orin/mixer/TEEP/logs/mavproxy/jetson_latency_log_{timestamp}.json"
        import os
        os.makedirs(os.path.dirname(filename), exist_ok=True)
        self.latency_logger.save_to_file(filename)
        print(f"📝 Measurements saved to: {filename}")

    def create_test_mission(self):
        """Create test mission (same as original)"""
        self.waypoints = [
            (0, 0, -10),     # Takeoff
            (30, 0, -10),    # North
            (30, 30, -10),   # East
            (0, 30, -10),    # South
            (0, 0, -10),     # Home
            (0, 0, -2),      # Descend
        ]

        print(f"🗺️  Test mission: {len(self.waypoints)} waypoints")

    def start_mission(self):
        """Start mission with latency measurement"""
        if not self.waypoints:
            self.create_test_mission()

        self.latency_logger.start_mission_timing()
        self.current_waypoint = 0
        self.mission_active = True
        self.mission_start_time = time.time()
        self.waypoint_start_times = {}

        print("🚀 Starting mission with latency measurement...")

        # Send initial position setpoints (required before switching to OFFBOARD)
        print("📍 Sending initial position setpoints...")
        initial_wp = self.waypoints[0]
        for i in range(10):
            self.goto_waypoint(initial_wp[0], initial_wp[1], initial_wp[2])
            time.sleep(0.1)

        # Set mode to OFFBOARD
        print("🎮 Switching to OFFBOARD mode...")
        self.send_command_with_latency(
            "SET_MODE_OFFBOARD",
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            6  # PX4 OFFBOARD mode = 6
        )

        time.sleep(0.5)

        # Arm
        print("🔓 Arming...")
        self.send_command_with_latency(
            "ARM",
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            1  # 1 = arm
        )

        # Start control loop
        print("✅ Mission started - running control loop...")
        while self.mission_active:
            self.control_loop()
            time.sleep(0.1)  # 10Hz control rate

def signal_handler(sig, frame):
    print('\n🎯 Jetson latency measurement shutting down...')
    sys.exit(0)

def main():
    signal.signal(signal.SIGINT, signal_handler)

    try:
        # Connect to MAVProxy on Jetson (listening on 14550)
        planner = JetsonMissionPlanner(connection_string='udp:0.0.0.0:14550')

        print("🎯 Jetson MAVProxy Mission System - Latency Test")
        print("=" * 50)
        print("Connection: MAVProxy over Tailscale")
        print("WSL PX4 SITL -> Tailscale -> Jetson MAVProxy")
        print("=" * 50)

        print("\nCommands:")
        print("  1 - Create test mission")
        print("  2 - Start mission with latency measurement")
        print("  s - Show current stats")
        print("  q - Quit")

        while True:
            try:
                cmd = input("\nCommand: ").strip()

                if cmd == '1':
                    planner.create_test_mission()
                    print("✅ Test mission ready")
                elif cmd == '2':
                    planner.start_mission()
                elif cmd == 's':
                    stats = planner.latency_logger.get_statistics()
                    print(f"📊 Current Stats:")
                    print(f"   Commands: {stats['total_commands']}")
                    print(f"   Waypoints: {stats['total_waypoints']}")
                    print(f"   Command latency: {stats['command_latency_ms']:.1f}ms")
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

if __name__ == "__main__":
    main()
