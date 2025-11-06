#!/usr/bin/env python3
"""
ROS2 node to measure latency between sending ARM command and drone actually arming.
Runs multiple trials and collects statistics.
Connects to physical Pixhawk via MAVROS.
"""

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool
import time
import sys
import statistics
from datetime import datetime


class ArmLatencyMultiTrial(Node):
    def __init__(self, num_trials=10, delay_between_trials=3.0):
        super().__init__('arm_latency_multi_trial')

        self.num_trials = num_trials
        self.delay_between_trials = delay_between_trials

        # State subscriber to monitor armed status
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # Service client to send arm/disarm commands
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')

        # Wait for service to be available
        self.get_logger().info('Waiting for /mavros/cmd/arming service...')
        while not self.arm_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not available, waiting...')

        self.get_logger().info('Service available!')

        # State tracking
        self.current_state = None
        self.armed = False
        self.connected = False

        # Latency measurement for current trial
        self.arm_command_sent_time = None
        self.arm_detected_time = None
        self.disarm_command_sent_time = None
        self.disarm_detected_time = None
        self.current_latency = None
        self.waiting_for_arm = False
        self.waiting_for_disarm = False

        # Results storage
        self.latencies = []
        self.disarm_latencies = []
        self.failed_trials = []

    def state_callback(self, msg):
        """Callback for /mavros/state topic"""
        prev_armed = self.armed
        prev_connected = self.connected

        self.current_state = msg
        self.armed = msg.armed
        self.connected = msg.connected

        # Log connection status changes
        if self.connected and not prev_connected:
            self.get_logger().info(f'✓ Connected to FCU - Mode: {msg.mode}')
        elif not self.connected and prev_connected:
            self.get_logger().warn('✗ Lost connection to FCU!')

        # Detect arming transition
        if self.armed and not prev_armed and self.waiting_for_arm:
            self.arm_detected_time = time.time()
            self.current_latency = (self.arm_detected_time - self.arm_command_sent_time) * 1000
            self.waiting_for_arm = False

        # Detect disarming transition
        if not self.armed and prev_armed and self.waiting_for_disarm:
            self.disarm_detected_time = time.time()
            disarm_latency = (self.disarm_detected_time - self.disarm_command_sent_time) * 1000
            self.disarm_latencies.append(disarm_latency)
            self.waiting_for_disarm = False

    def send_arm_command(self):
        """Send the ARM command via MAVROS service"""
        if not self.connected:
            self.get_logger().error('Cannot send ARM command - not connected to FCU!')
            return False

        if self.armed:
            self.get_logger().warn('Drone is already armed!')
            return False

        request = CommandBool.Request()
        request.value = True

        self.arm_command_sent_time = time.time()
        self.waiting_for_arm = True
        self.current_latency = None

        future = self.arm_client.call_async(request)
        return True

    def send_disarm_command(self):
        """Send the DISARM command via MAVROS service"""
        if not self.connected:
            self.get_logger().error('Cannot send DISARM command - not connected to FCU!')
            return False

        if not self.armed:
            self.get_logger().warn('Drone is already disarmed!')
            return False

        request = CommandBool.Request()
        request.value = False

        self.disarm_command_sent_time = time.time()
        self.waiting_for_disarm = True

        future = self.arm_client.call_async(request)
        return True

    def wait_for_connection(self, timeout=15.0):
        """Wait for connection to FCU"""
        self.get_logger().info('Waiting for connection to FCU...')
        start_time = time.time()
        rate = self.create_rate(10)

        while rclpy.ok() and not self.connected:
            elapsed = time.time() - start_time
            if elapsed > timeout:
                self.get_logger().error(f'Timeout waiting for FCU connection after {timeout}s')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('✓ Connected to FCU!')
        return True

    def run_single_trial(self, trial_num):
        """Run a single arm/disarm cycle and measure latency"""
        self.get_logger().info('')
        self.get_logger().info(f'=== Trial {trial_num}/{self.num_trials} ===')

        # Make sure we're disarmed before starting
        if self.armed:
            self.get_logger().warn('Drone is armed, disarming first...')
            self.send_disarm_command()
            timeout = 5.0
            start_time = time.time()
            while rclpy.ok() and self.armed:
                if time.time() - start_time > timeout:
                    self.get_logger().error('Failed to disarm before trial')
                    return None
                rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(1.0)

        # Send arm command
        if not self.send_arm_command():
            self.get_logger().error('Failed to send ARM command')
            return None

        # Wait for arming with timeout
        timeout = 10.0
        start_time = time.time()

        while rclpy.ok() and self.waiting_for_arm:
            if time.time() - start_time > timeout:
                self.get_logger().error(f'Timeout waiting for ARM (trial {trial_num})')
                self.failed_trials.append(trial_num)
                return None
            rclpy.spin_once(self, timeout_sec=0.01)

        # Check if we got a latency measurement
        if self.current_latency is None:
            self.get_logger().error(f'No latency measured (trial {trial_num})')
            self.failed_trials.append(trial_num)
            return None

        self.get_logger().info(f'✓ Armed! Latency: {self.current_latency:.2f} ms')

        # Wait a moment then disarm
        time.sleep(0.5)
        self.send_disarm_command()

        # Wait for disarming
        timeout = 5.0
        start_time = time.time()

        while rclpy.ok() and self.waiting_for_disarm:
            if time.time() - start_time > timeout:
                self.get_logger().warn(f'Timeout waiting for DISARM (trial {trial_num})')
                break
            rclpy.spin_once(self, timeout_sec=0.01)

        if not self.armed:
            self.get_logger().info('✓ Disarmed')
        else:
            self.get_logger().warn('Failed to disarm - may need manual intervention')

        return self.current_latency

    def run_trials(self):
        """Run multiple trials and collect statistics"""
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'Starting {self.num_trials} trials with {self.delay_between_trials}s delay between trials')
        self.get_logger().info('=' * 60)

        for i in range(1, self.num_trials + 1):
            latency = self.run_single_trial(i)

            if latency is not None:
                self.latencies.append(latency)

            # Wait between trials (except after last trial)
            if i < self.num_trials:
                self.get_logger().info(f'Waiting {self.delay_between_trials}s before next trial...')
                time.sleep(self.delay_between_trials)

        # Print results
        self.print_results()

    def print_results(self):
        """Print statistics from all trials"""
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('RESULTS')
        self.get_logger().info('=' * 60)

        if not self.latencies:
            self.get_logger().error('No successful trials!')
            return

        # Arm latency statistics
        self.get_logger().info('')
        self.get_logger().info('ARM Latency Statistics:')
        self.get_logger().info(f'  Successful trials: {len(self.latencies)}/{self.num_trials}')
        self.get_logger().info(f'  Min:    {min(self.latencies):.2f} ms')
        self.get_logger().info(f'  Max:    {max(self.latencies):.2f} ms')
        self.get_logger().info(f'  Mean:   {statistics.mean(self.latencies):.2f} ms')
        self.get_logger().info(f'  Median: {statistics.median(self.latencies):.2f} ms')

        if len(self.latencies) > 1:
            self.get_logger().info(f'  StdDev: {statistics.stdev(self.latencies):.2f} ms')

        # Show individual results
        self.get_logger().info('')
        self.get_logger().info('Individual ARM latencies:')
        for i, lat in enumerate(self.latencies, 1):
            trial_num = i if i not in self.failed_trials else i + len([f for f in self.failed_trials if f < i])
            self.get_logger().info(f'  Trial {trial_num}: {lat:.2f} ms')

        # Disarm latency statistics
        if self.disarm_latencies:
            self.get_logger().info('')
            self.get_logger().info('DISARM Latency Statistics:')
            self.get_logger().info(f'  Min:    {min(self.disarm_latencies):.2f} ms')
            self.get_logger().info(f'  Max:    {max(self.disarm_latencies):.2f} ms')
            self.get_logger().info(f'  Mean:   {statistics.mean(self.disarm_latencies):.2f} ms')
            self.get_logger().info(f'  Median: {statistics.median(self.disarm_latencies):.2f} ms')

        if self.failed_trials:
            self.get_logger().info('')
            self.get_logger().info(f'Failed trials: {self.failed_trials}')

        self.get_logger().info('')
        self.get_logger().info('=' * 60)


def main(args=None):
    rclpy.init(args=args)

    # Parse command line arguments
    num_trials = 10
    delay = 3.0

    if len(sys.argv) > 1:
        try:
            num_trials = int(sys.argv[1])
        except ValueError:
            print(f"Invalid number of trials: {sys.argv[1]}")
            return

    if len(sys.argv) > 2:
        try:
            delay = float(sys.argv[2])
        except ValueError:
            print(f"Invalid delay: {sys.argv[2]}")
            return

    node = ArmLatencyMultiTrial(num_trials=num_trials, delay_between_trials=delay)

    try:
        # Wait for connection to FCU
        if not node.wait_for_connection(timeout=15.0):
            node.get_logger().error('Failed to connect to FCU. Make sure MAVROS is running.')
            return

        time.sleep(0.5)

        # Check initial state
        if node.armed:
            node.get_logger().warn('Drone is armed! Disarming before starting trials...')
            node.send_disarm_command()
            time.sleep(2.0)
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.armed:
                node.get_logger().error('Failed to disarm. Please disarm manually first.')
                return

        # Run the trials
        node.run_trials()

        # Keep node alive briefly to ensure last messages are received
        time.sleep(0.5)

    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
    except Exception as e:
        node.get_logger().error(f'Error: {e}')
        import traceback
        traceback.print_exc()
    finally:
        # Try to disarm if still armed
        if node.armed:
            node.get_logger().info('Ensuring drone is disarmed before exit...')
            node.send_disarm_command()
            time.sleep(1.0)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
