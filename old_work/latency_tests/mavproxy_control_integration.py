#!/usr/bin/env python3
"""
MAVProxy Control Integration Script
Integrates MAVProxy for drone control with latency measurement capabilities
Based on existing ROS2 control patterns and MAVProxy testing plan
"""

import time
import json
import sys
import threading
from datetime import datetime
from pymavlink import mavutil
import argparse


class MAVProxyController:
    """MAVProxy-based drone controller with latency measurement"""

    def __init__(self, connection_string="tcp:127.0.0.1:14550", system_id=1, component_id=1):
        """
        Initialize MAVProxy controller

        Args:
            connection_string: MAVProxy forwarded connection (default: tcp:127.0.0.1:14550)
            system_id: MAVLink system ID
            component_id: MAVLink component ID
        """
        self.connection_string = connection_string
        self.system_id = system_id
        self.component_id = component_id
        self.connection = None
        self.is_connected = False
        self.vehicle_armed = False
        self.current_mode = None
        self.vehicle_status = {}

        # Latency tracking
        self.latency_results = []
        self.command_timestamps = {}

        # Control state
        self.target_position = [0.0, 0.0, -10.0]  # NED coordinates
        self.target_velocity = [0.0, 0.0, 0.0]
        self.control_active = False

        print(f"MAVProxy Controller initialized for connection: {connection_string}")

    def connect(self, timeout=30):
        """Connect to drone via MAVProxy"""
        try:
            print(f"Connecting to MAVProxy at {self.connection_string}...")
            self.connection = mavutil.mavlink_connection(
                self.connection_string,
                source_system=self.system_id,
                source_component=self.component_id
            )

            # Wait for heartbeat
            print("Waiting for heartbeat...")
            start_time = time.time()
            while time.time() - start_time < timeout:
                msg = self.connection.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
                if msg:
                    print(f"✅ Connected to system {msg.get_srcSystem()}")
                    self.is_connected = True
                    self._start_message_handler()
                    return True

            print("❌ Connection timeout")
            return False

        except Exception as e:
            print(f"❌ Connection failed: {e}")
            return False

    def _start_message_handler(self):
        """Start background message handler thread"""
        self.message_thread = threading.Thread(target=self._message_handler, daemon=True)
        self.message_thread.start()

    def _message_handler(self):
        """Handle incoming MAVLink messages"""
        while self.is_connected:
            try:
                msg = self.connection.recv_match(blocking=False, timeout=0.1)
                if msg:
                    self._process_message(msg)
            except Exception as e:
                print(f"Message handler error: {e}")
                time.sleep(0.1)

    def _process_message(self, msg):
        """Process received MAVLink messages"""
        msg_type = msg.get_type()

        if msg_type == 'HEARTBEAT':
            self.vehicle_armed = (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0
            self.current_mode = msg.custom_mode

        elif msg_type == 'COMMAND_ACK':
            self._handle_command_ack(msg)

        elif msg_type == 'LOCAL_POSITION_NED':
            self.vehicle_status['position'] = [msg.x, msg.y, msg.z]
            self.vehicle_status['velocity'] = [msg.vx, msg.vy, msg.vz]

        elif msg_type == 'ATTITUDE':
            self.vehicle_status['attitude'] = {
                'roll': msg.roll,
                'pitch': msg.pitch,
                'yaw': msg.yaw
            }

    def _handle_command_ack(self, msg):
        """Handle command acknowledgments for latency measurement"""
        command_id = msg.command
        result = msg.result

        if command_id in self.command_timestamps:
            latency = (time.time() - self.command_timestamps[command_id]) * 1000  # ms

            self.latency_results.append({
                'command': command_id,
                'latency_ms': latency,
                'result': result,
                'timestamp': datetime.now().isoformat(),
                'success': result == mavutil.mavlink.MAV_RESULT_ACCEPTED
            })

            print(f"Command {command_id} ACK: {latency:.1f}ms (result: {result})")
            del self.command_timestamps[command_id]

    def send_command_long(self, command, param1=0, param2=0, param3=0, param4=0, param5=0, param6=0, param7=0):
        """Send MAVLink command with latency tracking"""
        if not self.is_connected:
            print("❌ Not connected")
            return False

        # Track command timestamp for latency measurement
        self.command_timestamps[command] = time.time()

        self.connection.mav.command_long_send(
            self.connection.target_system,
            self.connection.target_component,
            command,
            0,  # confirmation
            param1, param2, param3, param4, param5, param6, param7
        )
        return True

    def arm(self):
        """Arm the vehicle"""
        print("🔧 Arming vehicle...")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            1,  # arm
            0, 0, 0, 0, 0, 0
        )

    def disarm(self):
        """Disarm the vehicle"""
        print("🔧 Disarming vehicle...")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,  # disarm
            0, 0, 0, 0, 0, 0
        )

    def set_mode(self, mode_name):
        """Set vehicle flight mode"""
        mode_mapping = {
            'MANUAL': 0,
            'STABILIZE': 1,
            'ACRO': 2,
            'ALTCTL': 3,
            'POSCTL': 4,
            'OFFBOARD': 5,
            'AUTO': 6,
            'RTL': 7,
            'LAND': 8
        }

        if mode_name not in mode_mapping:
            print(f"❌ Unknown mode: {mode_name}")
            return False

        print(f"🔧 Setting mode to {mode_name}")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            1,  # base mode
            mode_mapping[mode_name],  # custom mode
            0, 0, 0, 0, 0
        )

    def takeoff(self, altitude=10.0):
        """Takeoff to specified altitude"""
        print(f"🚁 Taking off to {altitude}m...")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, altitude
        )

    def land(self):
        """Land the vehicle"""
        print("🛬 Landing...")
        return self.send_command_long(
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0, 0, 0, 0, 0, 0, 0
        )

    def goto_position(self, x, y, z, yaw=0):
        """Send position setpoint (NED coordinates)"""
        if not self.is_connected:
            return False

        self.target_position = [x, y, z]

        self.connection.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,  # type_mask (position only)
            x, y, z,  # position
            0, 0, 0,  # velocity
            0, 0, 0,  # acceleration
            yaw, 0    # yaw, yaw_rate
        )
        return True

    def set_velocity(self, vx, vy, vz, yaw_rate=0):
        """Send velocity setpoint"""
        if not self.is_connected:
            return False

        self.target_velocity = [vx, vy, vz]

        self.connection.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms
            self.connection.target_system,
            self.connection.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111000111,  # type_mask (velocity only)
            0, 0, 0,  # position
            vx, vy, vz,  # velocity
            0, 0, 0,  # acceleration
            0, yaw_rate  # yaw, yaw_rate
        )
        return True

    def start_offboard_control(self):
        """Start offboard control mode"""
        print("🎮 Starting offboard control...")
        self.control_active = True

        # Set offboard mode
        self.set_mode('OFFBOARD')

        # Start control loop
        self.control_thread = threading.Thread(target=self._offboard_control_loop, daemon=True)
        self.control_thread.start()

    def stop_offboard_control(self):
        """Stop offboard control mode"""
        print("🛑 Stopping offboard control...")
        self.control_active = False
        self.set_mode('POSCTL')  # Return to position control

    def _offboard_control_loop(self):
        """Offboard control loop at 10Hz"""
        rate = 10  # Hz
        period = 1.0 / rate

        while self.control_active:
            start_time = time.time()

            # Send current target position to maintain offboard mode
            self.goto_position(*self.target_position)

            # Sleep to maintain rate
            elapsed = time.time() - start_time
            sleep_time = max(0, period - elapsed)
            time.sleep(sleep_time)

    def run_latency_test(self, num_cycles=10, delay_between_cycles=2):
        """Run comprehensive latency test"""
        print(f"\n🧪 Running MAVProxy latency test ({num_cycles} cycles)")
        print("=" * 50)

        self.latency_results = []

        for i in range(num_cycles):
            print(f"\nCycle {i+1}/{num_cycles}")

            # Test ARM command
            if not self.vehicle_armed:
                self.arm()
                time.sleep(1)

            # Test mode changes
            self.set_mode('POSCTL')
            time.sleep(0.5)
            self.set_mode('ALTCTL')
            time.sleep(0.5)

            # Test parameter request (if needed)
            # self.request_parameter('SYS_AUTOSTART')

            if i < num_cycles - 1:
                time.sleep(delay_between_cycles)

        # Generate results
        self._analyze_latency_results()

    def _analyze_latency_results(self):
        """Analyze and display latency test results"""
        if not self.latency_results:
            print("❌ No latency data collected")
            return

        successful_results = [r for r in self.latency_results if r['success']]
        latencies = [r['latency_ms'] for r in successful_results]

        if not latencies:
            print("❌ No successful commands")
            return

        stats = {
            'test_configuration': 'mavproxy_integration',
            'timestamp': datetime.now().isoformat(),
            'total_commands': len(self.latency_results),
            'successful_commands': len(successful_results),
            'success_rate': (len(successful_results) / len(self.latency_results)) * 100,
            'avg_latency_ms': sum(latencies) / len(latencies),
            'min_latency_ms': min(latencies),
            'max_latency_ms': max(latencies),
            'std_deviation': (sum((x - sum(latencies)/len(latencies))**2 for x in latencies) / len(latencies))**0.5
        }

        print(f"\n📊 MAVProxy Latency Test Results")
        print("=" * 40)
        print(f"Commands sent: {stats['total_commands']}")
        print(f"Success rate: {stats['success_rate']:.1f}%")
        print(f"Average latency: {stats['avg_latency_ms']:.1f}ms")
        print(f"Min latency: {stats['min_latency_ms']:.1f}ms")
        print(f"Max latency: {stats['max_latency_ms']:.1f}ms")
        print(f"Std deviation: {stats['std_deviation']:.1f}ms")

        # Save results
        filename = f"mavproxy_latency_results_{int(time.time())}.json"
        with open(filename, 'w') as f:
            json.dump(stats, f, indent=2)
        print(f"\n💾 Results saved to {filename}")

    def print_status(self):
        """Print current vehicle status"""
        print(f"\n📊 Vehicle Status")
        print("=" * 30)
        print(f"Connected: {'✅' if self.is_connected else '❌'}")
        print(f"Armed: {'✅' if self.vehicle_armed else '❌'}")
        print(f"Mode: {self.current_mode}")
        print(f"Control Active: {'✅' if self.control_active else '❌'}")

        if 'position' in self.vehicle_status:
            pos = self.vehicle_status['position']
            print(f"Position: [{pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}]")

        if 'velocity' in self.vehicle_status:
            vel = self.vehicle_status['velocity']
            print(f"Velocity: [{vel[0]:.1f}, {vel[1]:.1f}, {vel[2]:.1f}]")

    def interactive_mode(self):
        """Interactive control mode"""
        print("\n🎮 MAVProxy Interactive Control Mode")
        print("Commands: arm, disarm, takeoff, land, goto, vel, status, latency, offboard, stop, quit")

        while True:
            try:
                cmd = input("\nmavproxy> ").strip().lower()

                if cmd == 'quit' or cmd == 'exit':
                    break
                elif cmd == 'arm':
                    self.arm()
                elif cmd == 'disarm':
                    self.disarm()
                elif cmd == 'takeoff':
                    alt = float(input("Altitude (m): ") or "10")
                    self.takeoff(alt)
                elif cmd == 'land':
                    self.land()
                elif cmd == 'goto':
                    x = float(input("X (m): ") or "0")
                    y = float(input("Y (m): ") or "0")
                    z = float(input("Z (m): ") or "-10")
                    self.goto_position(x, y, z)
                elif cmd == 'vel':
                    vx = float(input("VX (m/s): ") or "0")
                    vy = float(input("VY (m/s): ") or "0")
                    vz = float(input("VZ (m/s): ") or "0")
                    self.set_velocity(vx, vy, vz)
                elif cmd == 'status':
                    self.print_status()
                elif cmd == 'latency':
                    cycles = int(input("Test cycles (default 10): ") or "10")
                    self.run_latency_test(cycles)
                elif cmd == 'offboard':
                    self.start_offboard_control()
                elif cmd == 'stop':
                    self.stop_offboard_control()
                else:
                    print("Unknown command")

            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"Error: {e}")

        self.stop_offboard_control()
        print("\n👋 Exiting MAVProxy control")


def main():
    parser = argparse.ArgumentParser(description='MAVProxy Control Integration')
    parser.add_argument('--connection', default='tcp:127.0.0.1:14550',
                       help='MAVProxy connection string (default: tcp:127.0.0.1:14550)')
    parser.add_argument('--test', action='store_true',
                       help='Run latency test only')
    parser.add_argument('--cycles', type=int, default=10,
                       help='Number of test cycles (default: 10)')

    args = parser.parse_args()

    # Create controller
    controller = MAVProxyController(args.connection)

    # Connect
    if not controller.connect():
        print("❌ Failed to connect to MAVProxy")
        sys.exit(1)

    try:
        if args.test:
            # Run latency test only
            controller.run_latency_test(args.cycles)
        else:
            # Interactive mode
            controller.interactive_mode()

    except KeyboardInterrupt:
        print("\n🛑 Interrupted by user")
    finally:
        controller.stop_offboard_control()


if __name__ == "__main__":
    main()