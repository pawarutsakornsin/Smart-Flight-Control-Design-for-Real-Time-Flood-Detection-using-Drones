#!/usr/bin/env python3
"""
ROS2 node to measure latency between sending ARM command and drone actually arming.
Connects to physical Pixhawk via MAVROS.
"""

import rclpy
from rclpy.node import Node
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool
from std_msgs.msg import Header
import time
import sys


class ArmLatencyMeasurement(Node):
    def __init__(self):
        super().__init__('arm_latency_measurement')

        # State subscriber to monitor armed status
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # Service client to send arm command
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

        # Latency measurement
        self.arm_command_sent_time = None
        self.arm_detected_time = None
        self.latency_measured = False

    def state_callback(self, msg):
        """Callback for /mavros/state topic"""
        prev_armed = self.armed
        prev_connected = self.connected

        self.current_state = msg
        self.armed = msg.armed
        self.connected = msg.connected

        # Log connection status changes
        if self.connected and not prev_connected:
            self.get_logger().info(f'✓ Connected to FCU - Mode: {msg.mode}, System Status: {msg.system_status}')
        elif not self.connected and prev_connected:
            self.get_logger().warn('✗ Lost connection to FCU! Check USB cable and Pixhawk power.')

        # Detect arming transition and calculate latency
        if self.armed and not prev_armed and self.arm_command_sent_time is not None:
            self.arm_detected_time = time.time()
            latency_ms = (self.arm_detected_time - self.arm_command_sent_time) * 1000

            self.get_logger().info('=' * 60)
            self.get_logger().info(f'DRONE ARMED!')
            self.get_logger().info(f'Latency: {latency_ms:.2f} ms')
            self.get_logger().info(f'Command sent at: {self.arm_command_sent_time:.6f}')
            self.get_logger().info(f'Armed detected at: {self.arm_detected_time:.6f}')
            self.get_logger().info('=' * 60)

            self.latency_measured = True

    def send_arm_command(self):
        """Send the ARM command via MAVROS service"""
        if not self.connected:
            self.get_logger().error('Cannot send ARM command - not connected to FCU!')
            return False

        if self.armed:
            self.get_logger().warn('Drone is already armed!')
            return False

        # Create service request
        request = CommandBool.Request()
        request.value = True

        self.get_logger().info('Sending ARM command...')

        # Record time immediately before sending command
        self.arm_command_sent_time = time.time()

        # Send the command asynchronously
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

        # Create service request
        request = CommandBool.Request()
        request.value = False

        self.get_logger().info('Sending DISARM command...')

        # Send the command asynchronously
        future = self.arm_client.call_async(request)

        return True

    def wait_for_connection(self, timeout=10.0):
        """Wait for connection to FCU"""
        self.get_logger().info('Waiting for connection to FCU...')
        self.get_logger().info('  (Make sure Pixhawk is powered and USB cable is connected)')
        start_time = time.time()

        rate = self.create_rate(10)  # 10 Hz
        last_status_time = start_time

        while rclpy.ok() and not self.connected:
            elapsed = time.time() - start_time

            # Print status every 2 seconds
            if time.time() - last_status_time > 2.0:
                self.get_logger().info(f'  Still waiting... ({elapsed:.0f}s elapsed)')
                last_status_time = time.time()

            if elapsed > timeout:
                self.get_logger().error(f'Timeout waiting for FCU connection after {timeout}s')
                self.get_logger().error('Troubleshooting steps:')
                self.get_logger().error('  1. Check if Pixhawk LEDs are on (powered)')
                self.get_logger().error('  2. Unplug and replug USB cable')
                self.get_logger().error('  3. Restart MAVROS: pkill mavros_node && ros2 launch mavros px4.launch fcu_url:=serial:///dev/ttyACM0:115200')
                self.get_logger().error('  4. Try different baud rate (57600 or 921600)')
                return False

            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('✓ Connected to FCU!')
        return True


def main(args=None):
    rclpy.init(args=args)

    node = ArmLatencyMeasurement()

    try:
        # Wait for connection to FCU
        if not node.wait_for_connection(timeout=15.0):
            node.get_logger().error('Failed to connect to FCU. Make sure MAVROS is running and connected to Pixhawk.')
            return

        # Give a moment for state to stabilize
        time.sleep(0.5)

        # Check current state
        if node.armed:
            node.get_logger().warn('Drone is already armed! Please disarm first.')
            return

        node.get_logger().info('')
        node.get_logger().info('Ready to send ARM command')
        node.get_logger().info('Press Enter to arm the drone (Ctrl+C to cancel)...')
        input()

        # Send the arm command
        if node.send_arm_command():
            node.get_logger().info('ARM command sent! Waiting for drone to arm...')

            # Spin and wait for latency measurement
            timeout = 10.0
            start_time = time.time()

            while rclpy.ok() and not node.latency_measured:
                if time.time() - start_time > timeout:
                    node.get_logger().error(f'Timeout waiting for ARM confirmation after {timeout}s')
                    node.get_logger().error('Drone did not arm. Check:')
                    node.get_logger().error('  - Pixhawk safety switch')
                    node.get_logger().error('  - Pre-arm checks (GPS, calibration, etc.)')
                    node.get_logger().error('  - Check MAVROS connection')
                    break

                rclpy.spin_once(node, timeout_sec=0.01)

            # Disarm the drone after measurement
            if node.latency_measured:
                node.get_logger().info('')
                node.get_logger().info('Latency measurement complete. Disarming drone...')
                time.sleep(1.0)  # Brief pause before disarming

                if node.send_disarm_command():
                    node.get_logger().info('DISARM command sent')
                    # Wait a moment to confirm disarm
                    time.sleep(1.0)
                    rclpy.spin_once(node, timeout_sec=0.1)

                    if not node.armed:
                        node.get_logger().info('✓ Drone disarmed successfully')
                    else:
                        node.get_logger().warn('Drone may still be armed - check status')

        # Keep node alive for a moment to ensure last messages are received
        time.sleep(0.5)

    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
    except Exception as e:
        node.get_logger().error(f'Error: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
