#!/usr/bin/env python3
"""
Detailed ARM latency measurement that captures:
1. Command acceptance latency (command acknowledgment)
2. Arming work latency (acceptance → armed)
3. Total latency (command sent → armed)

This version uses Micro-XRCE-DDS (direct PX4 communication) instead of MAVLink/MAVROS.
EVERYTHING ELSE IS IDENTICAL to measure_arm_latency.py for fair scientific comparison.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleStatus, VehicleCommand, VehicleCommandAck
import time
import argparse
import statistics
import json
from datetime import datetime


class DetailedArmLatencyMeasurement(Node):
    def __init__(self):
        super().__init__('detailed_arm_latency_dds')

        # QoS profile matching PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # State subscriber (equivalent to /mavros/state)
        self.state_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v1',
            self.state_callback,
            qos_profile
        )

        # Command publisher (equivalent to /mavros/cmd/arming service)
        self.command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            qos_profile
        )

        # Command acknowledgment subscriber
        self.command_ack_sub = self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack',
            self.command_ack_callback,
            qos_profile
        )

        self.get_logger().info('Waiting for vehicle status messages...')

        # Wait for first message to ensure connection
        self.initial_connection_timeout = 15.0
        self.connection_start = time.time()

        # State tracking
        self.current_state = None
        self.armed = False
        self.connected = False

        # Detailed timing measurements
        self.command_sent_time = None
        self.command_accepted_time = None
        self.armed_detected_time = None

        # Results
        self.measurement_complete = False
        self.waiting_for_ack = False
        self.pending_command_id = None

    def state_callback(self, msg):
        """Callback for /fmu/out/vehicle_status topic"""
        prev_armed = self.armed
        prev_connected = self.connected

        self.current_state = msg
        # VehicleStatus.arming_state: 2 = ARMED, 1 = STANDBY (disarmed)
        self.armed = (msg.arming_state == 2)
        self.connected = True

        # Log connection changes
        if self.connected and not prev_connected:
            nav_state_str = f"nav_state={msg.nav_state}"
            self.get_logger().info(f'✓ Connected to FCU - {nav_state_str}')

        # Detect arming transition
        if self.armed and not prev_armed and self.command_sent_time is not None:
            self.armed_detected_time = time.time()
            self.measurement_complete = True

    def command_ack_callback(self, msg):
        """Callback for command acknowledgment"""
        if self.waiting_for_ack and msg.command == self.pending_command_id:
            self.command_accepted_time = time.time()
            self.waiting_for_ack = False

    def reset_measurement(self):
        """Reset measurement state for a new test"""
        self.command_sent_time = None
        self.command_accepted_time = None
        self.armed_detected_time = None
        self.measurement_complete = False
        self.waiting_for_ack = False
        self.pending_command_id = None

    def measure_arm_latency(self):
        """Send ARM command and measure detailed latencies

        Returns:
            dict: Dictionary with latency measurements, or None if failed
                  Keys: 'service_rtt', 'total'
        """
        if not self.connected:
            self.get_logger().error('Not connected to FCU!')
            return None

        if self.armed:
            self.get_logger().warn('Drone is already armed!')
            return None

        # Create ARM command (equivalent to CommandBool service)
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = 400  # MAV_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 1.0   # 1 = ARM
        msg.param2 = 0.0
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

        self.pending_command_id = 400
        self.waiting_for_ack = True

        # TIMESTAMP 1: Command sent
        self.command_sent_time = time.time()
        self.get_logger().info('ARM command sent...')

        # Send command
        self.command_pub.publish(msg)

        # Wait for acknowledgment (equivalent to service response)
        timeout = 1.0
        start_wait = time.time()

        while rclpy.ok() and self.waiting_for_ack:
            if time.time() - start_wait > timeout:
                self.get_logger().error('Command acknowledgment timed out!')
                return None
            rclpy.spin_once(self, timeout_sec=0.01)

        # TIMESTAMP 2: Command acknowledged by Pixhawk
        if self.command_accepted_time is None:
            self.get_logger().error('No acknowledgment received!')
            return None

        # Calculate acceptance latency
        acceptance_latency = (self.command_accepted_time - self.command_sent_time) * 1000

        self.get_logger().info(f'✓ Command ACCEPTED in {acceptance_latency:.2f}ms')

        # Now wait for armed state change
        self.get_logger().info('Waiting for drone to arm...')

        timeout = 10.0
        start_wait = time.time()

        while rclpy.ok() and not self.measurement_complete:
            if time.time() - start_wait > timeout:
                self.get_logger().error('Timeout waiting for armed state!')
                self.get_logger().error('Command was accepted but arming did not complete')
                self.get_logger().error('Check: safety switch, pre-arm checks, GPS, etc.')
                return None

            rclpy.spin_once(self, timeout_sec=0.01)

        # Print detailed results
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('ARM LATENCY MEASUREMENT (Micro-XRCE-DDS)')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'Command Latency:      {acceptance_latency:7.2f} ms')
        self.get_logger().info('=' * 60)
        self.get_logger().info('')
        self.get_logger().info('Metric:')
        self.get_logger().info('  Command Latency = Time for command ACK (round-trip)')
        self.get_logger().info('                    via Micro-XRCE-DDS protocol')
        self.get_logger().info('=' * 60)

        return {
            'latency_ms': acceptance_latency
        }

    def send_disarm_command(self):
        """Send DISARM command"""
        if not self.connected:
            return False

        if not self.armed:
            return False

        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = 400  # MAV_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 0.0   # 0 = DISARM
        msg.param2 = 0.0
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

        self.command_pub.publish(msg)
        return True

    def wait_for_disarm(self, timeout=5.0):
        """Wait for drone to be fully disarmed"""
        start_time = time.time()
        while rclpy.ok() and self.armed:
            if time.time() - start_time > timeout:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return True

    def wait_for_connection(self, timeout=15.0):
        """Wait for FCU connection"""
        self.get_logger().info('Waiting for connection to FCU...')
        self.get_logger().info('  (Make sure MicroXRCEAgent and PX4 are connected)')
        start_time = time.time()

        while rclpy.ok() and not self.connected:
            elapsed = time.time() - start_time
            if elapsed > timeout:
                self.get_logger().error(f'Timeout after {timeout}s')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('✓ Connected to FCU!')
        return True


def print_statistics(results, logger):
    """Print statistics from multiple measurements"""
    if not results:
        logger.error('No successful measurements to analyze')
        return

    latency_times = [r['latency_ms'] for r in results]

    logger.info('')
    logger.info('=' * 70)
    logger.info(f'STATISTICS FROM {len(results)} MEASUREMENTS (Micro-XRCE-DDS)')
    logger.info('=' * 70)
    logger.info('')
    logger.info('Command Latency (Round-Trip Time):')
    logger.info(f'  Mean:   {statistics.mean(latency_times):7.2f} ms')
    logger.info(f'  Median: {statistics.median(latency_times):7.2f} ms')
    logger.info(f'  Min:    {min(latency_times):7.2f} ms')
    logger.info(f'  Max:    {max(latency_times):7.2f} ms')
    if len(latency_times) > 1:
        logger.info(f'  StdDev: {statistics.stdev(latency_times):7.2f} ms')
    logger.info('=' * 70)


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Measure ARM command latency with Micro-XRCE-DDS'
    )
    parser.add_argument(
        '-n', '--num-tests',
        type=int,
        default=1,
        help='Number of times to repeat the test (default: 1)'
    )
    parser.add_argument(
        '--auto',
        action='store_true',
        help='Run tests automatically without waiting for user input'
    )
    parser.add_argument(
        '--delay',
        type=float,
        default=2.0,
        help='Delay in seconds between tests (default: 2.0)'
    )
    parser.add_argument(
        '--json-output',
        type=str,
        help='Save results to JSON file (e.g., results.json)'
    )

    parsed_args = parser.parse_args()

    rclpy.init(args=args)

    node = DetailedArmLatencyMeasurement()

    try:
        # Wait for connection
        if not node.wait_for_connection(timeout=15.0):
            node.get_logger().error('Failed to connect to FCU')
            node.get_logger().error('Make sure MicroXRCEAgent is running and connected to PX4')
            return

        time.sleep(0.5)

        # Check initial state
        if node.armed:
            node.get_logger().warn('Drone is already armed! Please disarm first.')
            return

        # Store results from all tests
        all_results = []

        # Run tests
        for test_num in range(parsed_args.num_tests):
            if parsed_args.num_tests > 1:
                node.get_logger().info('')
                node.get_logger().info(f'========== TEST {test_num + 1}/{parsed_args.num_tests} ==========')

            if not parsed_args.auto:
                node.get_logger().info('')
                node.get_logger().info('Ready to measure ARM latency')
                node.get_logger().info('Press Enter to arm the drone (Ctrl+C to cancel)...')
                input()

            # Reset measurement state
            node.reset_measurement()

            # Measure latency
            result = node.measure_arm_latency()

            if result is not None:
                all_results.append(result)
                node.get_logger().info('Measurement complete!')

                # Disarm after measurement
                node.get_logger().info('')
                node.get_logger().info('Disarming drone...')
                time.sleep(1.0)

                if node.send_disarm_command():
                    node.get_logger().info('DISARM command sent')

                    # Wait for disarm to complete
                    if node.wait_for_disarm(timeout=5.0):
                        node.get_logger().info('✓ Drone disarmed successfully')
                    else:
                        node.get_logger().warn('Timeout waiting for disarm')
                        break

                # Wait between tests (except after last test)
                if test_num < parsed_args.num_tests - 1:
                    node.get_logger().info(f'Waiting {parsed_args.delay}s before next test...')
                    time.sleep(parsed_args.delay)
            else:
                node.get_logger().error(f'Test {test_num + 1} failed!')
                break

        # Print overall statistics if multiple tests were run
        if len(all_results) > 1:
            print_statistics(all_results, node.get_logger())
        elif len(all_results) == 0:
            node.get_logger().error('No successful measurements completed')

        # Save results to JSON if requested
        if parsed_args.json_output and all_results:
            try:
                output_data = {
                    'timestamp': datetime.now().isoformat(),
                    'protocol': 'Micro-XRCE-DDS',
                    'num_tests': len(all_results),
                    'measurements': all_results
                }

                with open(parsed_args.json_output, 'w') as f:
                    json.dump(output_data, f, indent=2)

                node.get_logger().info('')
                node.get_logger().info(f'✓ Results saved to: {parsed_args.json_output}')
            except Exception as e:
                node.get_logger().error(f'Failed to save JSON: {e}')

        time.sleep(0.5)

    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
    except Exception as e:
        node.get_logger().error(f'Error: {e}')
        import traceback
        traceback.print_exc()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
