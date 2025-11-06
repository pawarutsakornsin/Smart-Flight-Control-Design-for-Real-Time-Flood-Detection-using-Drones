#!/usr/bin/env python3
"""
Test if longer delays between trials reduce ARM latency.
Tests the hypothesis that a safety timer needs to fully expire.
"""

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool
import time
import sys


class DelayHypothesisTest(Node):
    def __init__(self):
        super().__init__('delay_hypothesis_test')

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

        # State tracking
        self.current_state = None
        self.armed = False
        self.connected = False

        # Latency measurement
        self.arm_command_sent_time = None
        self.arm_detected_time = None
        self.disarm_command_sent_time = None
        self.disarm_detected_time = None
        self.current_latency = None
        self.waiting_for_arm = False
        self.waiting_for_disarm = False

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
        if self.armed and not prev_armed and self.waiting_for_arm:
            self.arm_detected_time = time.time()
            self.current_latency = (self.arm_detected_time - self.arm_command_sent_time) * 1000
            self.waiting_for_arm = False

        # Detect disarming transition
        if not self.armed and prev_armed and self.waiting_for_disarm:
            self.disarm_detected_time = time.time()
            self.waiting_for_disarm = False

    def send_arm_command(self):
        """Send ARM command"""
        if not self.connected:
            self.get_logger().error('Not connected to FCU!')
            return False

        if self.armed:
            self.get_logger().warn('Already armed!')
            return False

        request = CommandBool.Request()
        request.value = True

        self.arm_command_sent_time = time.time()
        self.waiting_for_arm = True
        self.current_latency = None

        future = self.arm_client.call_async(request)
        return True

    def send_disarm_command(self):
        """Send DISARM command"""
        if not self.connected:
            self.get_logger().error('Not connected to FCU!')
            return False

        if not self.armed:
            self.get_logger().warn('Already disarmed!')
            return False

        request = CommandBool.Request()
        request.value = False

        self.disarm_command_sent_time = time.time()
        self.waiting_for_disarm = True

        future = self.arm_client.call_async(request)
        return True

    def wait_for_connection(self, timeout=15.0):
        """Wait for FCU connection"""
        self.get_logger().info('Waiting for connection to FCU...')
        start_time = time.time()

        while rclpy.ok() and not self.connected:
            elapsed = time.time() - start_time
            if elapsed > timeout:
                self.get_logger().error(f'Timeout after {timeout}s')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('✓ Connected!')
        return True

    def run_trial_with_delay(self, trial_num, delay_after_disarm):
        """Run one arm/disarm cycle with specified delay"""
        self.get_logger().info('')
        self.get_logger().info(f'=== Trial {trial_num} (delay: {delay_after_disarm}s) ===')

        # Ensure disarmed
        if self.armed:
            self.send_disarm_command()
            timeout = 5.0
            start_time = time.time()
            while rclpy.ok() and self.armed:
                if time.time() - start_time > timeout:
                    self.get_logger().error('Failed to disarm')
                    return None
                rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.5)

        # Send ARM command
        if not self.send_arm_command():
            return None

        # Wait for arming
        timeout = 10.0
        start_time = time.time()

        while rclpy.ok() and self.waiting_for_arm:
            if time.time() - start_time > timeout:
                self.get_logger().error('ARM timeout')
                return None
            rclpy.spin_once(self, timeout_sec=0.01)

        if self.current_latency is None:
            self.get_logger().error('No latency measured')
            return None

        self.get_logger().info(f'✓ ARM latency: {self.current_latency:.2f} ms')

        # Disarm
        time.sleep(0.5)
        disarm_start = time.time()
        self.send_disarm_command()

        # Wait for disarming
        timeout = 5.0
        start_time = time.time()

        while rclpy.ok() and self.waiting_for_disarm:
            if time.time() - start_time > timeout:
                self.get_logger().warn('DISARM timeout')
                break
            rclpy.spin_once(self, timeout_sec=0.01)

        disarm_latency = (time.time() - disarm_start) * 1000
        self.get_logger().info(f'✓ DISARM latency: {disarm_latency:.2f} ms')

        # Record when disarm completed
        disarm_complete_time = time.time()

        # Wait the specified delay
        self.get_logger().info(f'Waiting {delay_after_disarm}s before next trial...')
        time.sleep(delay_after_disarm)

        # Calculate time elapsed since disarm
        time_since_disarm = time.time() - disarm_complete_time
        self.get_logger().info(f'Time since disarm complete: {time_since_disarm:.2f}s')

        return self.current_latency


def main(args=None):
    rclpy.init(args=args)

    node = DelayHypothesisTest()

    try:
        # Wait for connection
        if not node.wait_for_connection(timeout=15.0):
            node.get_logger().error('Failed to connect to FCU')
            return

        time.sleep(0.5)

        # Ensure disarmed initially
        if node.armed:
            node.get_logger().warn('Drone armed, disarming first...')
            node.send_disarm_command()
            time.sleep(2.0)
            rclpy.spin_once(node, timeout_sec=0.1)

        node.get_logger().info('')
        node.get_logger().info('=' * 60)
        node.get_logger().info('DELAY HYPOTHESIS TEST')
        node.get_logger().info('Testing if longer delays reduce ARM latency')
        node.get_logger().info('=' * 60)

        # Test different delays
        test_delays = [
            (1, 0.5),   # Trial 1: 0.5 second delay (should hit timer)
            (2, 1.0),   # Trial 2: 1.0 second delay (timer might just expire)
            (3, 2.0),   # Trial 3: 2.0 second delay (timer should be expired)
            (4, 3.0),   # Trial 4: 3.0 second delay (your current setting)
            (5, 5.0),   # Trial 5: 5.0 second delay (definitely expired)
            (6, 10.0),  # Trial 6: 10.0 second delay (very long)
        ]

        results = []

        for trial_num, delay in test_delays:
            latency = node.run_trial_with_delay(trial_num, delay)
            if latency is not None:
                results.append((delay, latency))

        # Print summary
        node.get_logger().info('')
        node.get_logger().info('=' * 60)
        node.get_logger().info('RESULTS SUMMARY')
        node.get_logger().info('=' * 60)
        node.get_logger().info('')
        node.get_logger().info('Delay (s) | ARM Latency (ms)')
        node.get_logger().info('-' * 30)

        for delay, latency in results:
            node.get_logger().info(f'{delay:8.1f}  | {latency:8.2f}')

        # Analysis
        node.get_logger().info('')
        node.get_logger().info('ANALYSIS:')

        if len(results) >= 2:
            min_latency = min(lat for _, lat in results)
            max_latency = max(lat for _, lat in results)

            if max_latency - min_latency < 50:  # Less than 50ms difference
                node.get_logger().info('✗ Delay has minimal effect on latency')
                node.get_logger().info('  → Suggests safety timer is NOT the primary cause')
                node.get_logger().info('  → Likely different issue (see analysis below)')
            else:
                node.get_logger().info('✓ Delay DOES affect latency')
                node.get_logger().info('  → Safety timer hypothesis confirmed')

                # Find threshold
                for i in range(len(results) - 1):
                    if results[i][1] > 500 and results[i+1][1] < 500:
                        threshold = (results[i][0] + results[i+1][0]) / 2
                        node.get_logger().info(f'  → Timer expires around {threshold:.1f}s after disarm')

        node.get_logger().info('')
        time.sleep(0.5)

    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
    except Exception as e:
        node.get_logger().error(f'Error: {e}')
        import traceback
        traceback.print_exc()
    finally:
        # Ensure disarmed
        if node.armed:
            node.get_logger().info('Disarming before exit...')
            node.send_disarm_command()
            time.sleep(1.0)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
