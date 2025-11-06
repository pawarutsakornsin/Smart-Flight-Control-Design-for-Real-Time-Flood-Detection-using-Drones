#!/usr/bin/env python3
"""
Detailed ARM latency measurement that captures:
1. Command acceptance latency (service response)
2. Arming work latency (acceptance → armed)
3. Total latency (command sent → armed)

This separates protocol overhead from arming process time.
"""

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool
import time
import argparse
import statistics
import json
from datetime import datetime


class DetailedArmLatencyMeasurement(Node):
    def __init__(self):
        super().__init__('detailed_arm_latency')

        # State subscriber
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # Service client
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')

        self.get_logger().info('Waiting for /mavros/cmd/arming service...')
        while not self.arm_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not available, waiting...')

        self.get_logger().info('Service available!')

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

    def state_callback(self, msg):
        """Callback for /mavros/state topic"""
        prev_armed = self.armed
        prev_connected = self.connected

        self.current_state = msg
        self.armed = msg.armed
        self.connected = msg.connected

        # Log connection changes
        if self.connected and not prev_connected:
            self.get_logger().info(f'✓ Connected to FCU - Mode: {msg.mode}')
        elif not self.connected and prev_connected:
            self.get_logger().warn('✗ Lost connection to FCU!')

        # Detect arming transition
        if self.armed and not prev_armed and self.command_sent_time is not None:
            self.armed_detected_time = time.time()
            self.measurement_complete = True

    def reset_measurement(self):
        """Reset measurement state for a new test"""
        self.command_sent_time = None
        self.command_accepted_time = None
        self.armed_detected_time = None
        self.measurement_complete = False

    def measure_arm_latency(self):
        """Send ARM command and measure detailed latencies

        Returns:
            dict: Dictionary with latency measurements, or None if failed
                  Keys: 'acceptance', 'arming_work', 'total'
        """
        if not self.connected:
            self.get_logger().error('Not connected to FCU!')
            return None

        if self.armed:
            self.get_logger().warn('Drone is already armed!')
            return None

        # Create request
        request = CommandBool.Request()
        request.value = True

        # TIMESTAMP 1: Command sent
        self.command_sent_time = time.time()
        self.get_logger().info('ARM command sent...')

        # Send command and wait for service response
        future = self.arm_client.call_async(request)

        # Wait for service response (synchronously with timeout)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        # TIMESTAMP 2: Command acknowledged by Pixhawk
        self.command_accepted_time = time.time()

        if future.result() is None:
            self.get_logger().error('Service call timed out!')
            return None

        response = future.result()

        # Calculate acceptance latency
        acceptance_latency = (self.command_accepted_time - self.command_sent_time) * 1000

        if response.success:
            self.get_logger().info(f'✓ Command ACCEPTED in {acceptance_latency:.2f}ms')
        else:
            self.get_logger().error(f'✗ Command REJECTED in {acceptance_latency:.2f}ms')
            self.get_logger().error(f'  Result code: {response.result}')
            return None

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

        # TIMESTAMP 3: Armed state detected
        # Calculate latencies
        total_latency = (self.armed_detected_time - self.command_sent_time) * 1000

        # Print detailed results
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('ARM LATENCY MEASUREMENT')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'Service RTT:          {acceptance_latency:7.2f} ms')
        self.get_logger().info(f'Total Latency:        {total_latency:7.2f} ms')
        self.get_logger().info('=' * 60)
        self.get_logger().info('')
        self.get_logger().info('Metrics:')
        self.get_logger().info('  Service RTT    = Time for command ACK (round-trip)')
        self.get_logger().info('  Total Latency  = Time from command sent to armed state')
        self.get_logger().info('')
        self.get_logger().info('NOTE: With high-latency connections (e.g., telemetry radio),')
        self.get_logger().info('      the Pixhawk may arm during the service call, making')
        self.get_logger().info('      "Total - RTT" an unreliable metric for Pixhawk work.')
        self.get_logger().info('=' * 60)

        return {
            'service_rtt': acceptance_latency,
            'total': total_latency
        }

    def send_disarm_command(self):
        """Send DISARM command"""
        if not self.connected:
            return False

        if not self.armed:
            return False

        request = CommandBool.Request()
        request.value = False

        future = self.arm_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)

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
        self.get_logger().info('  (Make sure MAVROS and Pixhawk are connected)')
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

    service_rtt_times = [r['service_rtt'] for r in results]
    total_times = [r['total'] for r in results]

    logger.info('')
    logger.info('=' * 70)
    logger.info(f'STATISTICS FROM {len(results)} MEASUREMENTS')
    logger.info('=' * 70)
    logger.info('')
    logger.info('Service RTT (Round-Trip Time):')
    logger.info(f'  Mean:   {statistics.mean(service_rtt_times):7.2f} ms')
    logger.info(f'  Median: {statistics.median(service_rtt_times):7.2f} ms')
    logger.info(f'  Min:    {min(service_rtt_times):7.2f} ms')
    logger.info(f'  Max:    {max(service_rtt_times):7.2f} ms')
    if len(service_rtt_times) > 1:
        logger.info(f'  StdDev: {statistics.stdev(service_rtt_times):7.2f} ms')
    logger.info('')
    logger.info('Total Latency (Command → Armed):')
    logger.info(f'  Mean:   {statistics.mean(total_times):7.2f} ms')
    logger.info(f'  Median: {statistics.median(total_times):7.2f} ms')
    logger.info(f'  Min:    {min(total_times):7.2f} ms')
    logger.info(f'  Max:    {max(total_times):7.2f} ms')
    if len(total_times) > 1:
        logger.info(f'  StdDev: {statistics.stdev(total_times):7.2f} ms')
    logger.info('=' * 70)


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Measure ARM command latency with detailed breakdown'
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
            node.get_logger().error('Make sure MAVROS is running and connected to Pixhawk')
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
