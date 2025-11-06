#!/usr/bin/env python3
"""
Network Latency Comparison Test: Wired vs Wireless
Measures ONLY the communication latency by using round-trip ping on DDS topics.
This isolates network performance from PX4 processing delays.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import json
import statistics
from collections import deque

from px4_msgs.msg import Timesync

class NetworkLatencyTest(Node):
    """
    Tests pure network latency using Timesync messages.
    Timesync is designed for timestamp synchronization and echoes back immediately.
    """

    def __init__(self):
        super().__init__('network_latency_test')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Timesync publisher (sends to PX4)
        self.timesync_pub = self.create_publisher(
            Timesync,
            '/fmu/in/timesync',
            qos_profile
        )

        # Timesync subscriber (receives from PX4)
        self.timesync_sub = self.create_subscription(
            Timesync,
            '/fmu/out/timesync_status',
            self.timesync_callback,
            qos_profile
        )

        # Latency tracking
        self.pending_pings = {}  # {timestamp: send_time}
        self.latencies = []
        self.total_sent = 0
        self.total_received = 0

        # Statistics tracking
        self.current_test_name = "unknown"
        self.test_results = {}

        self.get_logger().info("Network Latency Test Ready")
        print("\n" + "="*70)
        print("NETWORK LATENCY COMPARISON TEST")
        print("="*70)
        print("This measures PURE communication latency (network + DDS)")
        print("by using Timesync round-trip ping.")
        print("="*70 + "\n")

    def timesync_callback(self, msg: Timesync):
        """
        Timesync response from PX4.
        PX4 echoes back timesync messages immediately with minimal processing.
        """
        # Match with sent ping
        if msg.timestamp in self.pending_pings:
            send_time = self.pending_pings.pop(msg.timestamp)
            receive_time = time.time()
            latency_ms = (receive_time - send_time) * 1000

            self.latencies.append(latency_ms)
            self.total_received += 1

            if self.total_received % 10 == 0:
                print(f"  Ping #{self.total_received}: {latency_ms:.3f}ms")

    def send_ping(self):
        """Send a timesync ping to measure round-trip latency"""
        msg = Timesync()
        # Use high-resolution timestamp as unique ID
        msg.timestamp = int(time.time() * 1_000_000)  # microseconds
        msg.sys_id = 1
        msg.seq = self.total_sent

        send_time = time.time()
        self.pending_pings[msg.timestamp] = send_time
        self.total_sent += 1

        self.timesync_pub.publish(msg)

    def run_test(self, test_name: str, num_pings: int = 100, interval: float = 0.05):
        """
        Run a latency test.

        Args:
            test_name: Name of test (e.g., "wired", "wifi_5ghz")
            num_pings: Number of pings to send
            interval: Time between pings in seconds
        """
        print(f"\n{'='*70}")
        print(f"Running test: {test_name}")
        print(f"{'='*70}")
        print(f"Sending {num_pings} pings with {interval}s interval...")

        self.current_test_name = test_name
        self.latencies = []
        self.pending_pings = {}
        self.total_sent = 0
        self.total_received = 0

        start_time = time.time()

        for i in range(num_pings):
            self.send_ping()
            time.sleep(interval)

        # Wait for remaining responses (max 2 seconds)
        print("Waiting for remaining responses...")
        wait_start = time.time()
        while len(self.pending_pings) > 0 and (time.time() - wait_start) < 2.0:
            time.sleep(0.01)

        duration = time.time() - start_time

        # Calculate statistics
        if self.latencies:
            stats = {
                'test_name': test_name,
                'num_pings_sent': self.total_sent,
                'num_pings_received': self.total_received,
                'packet_loss_percent': ((self.total_sent - self.total_received) / self.total_sent * 100) if self.total_sent > 0 else 0,
                'latency_avg_ms': statistics.mean(self.latencies),
                'latency_min_ms': min(self.latencies),
                'latency_max_ms': max(self.latencies),
                'latency_stdev_ms': statistics.stdev(self.latencies) if len(self.latencies) > 1 else 0,
                'latency_median_ms': statistics.median(self.latencies),
                'test_duration_s': duration,
                'raw_latencies': self.latencies
            }

            self.test_results[test_name] = stats
            self.print_test_results(stats)
        else:
            print("❌ No responses received!")
            self.test_results[test_name] = {
                'test_name': test_name,
                'error': 'No responses received'
            }

    def print_test_results(self, stats):
        """Print test results"""
        print(f"\n{'='*70}")
        print(f"RESULTS: {stats['test_name']}")
        print(f"{'='*70}")
        print(f"Pings sent:        {stats['num_pings_sent']}")
        print(f"Pings received:    {stats['num_pings_received']}")
        print(f"Packet loss:       {stats['packet_loss_percent']:.1f}%")
        print(f"Average latency:   {stats['latency_avg_ms']:.3f} ms")
        print(f"Median latency:    {stats['latency_median_ms']:.3f} ms")
        print(f"Min latency:       {stats['latency_min_ms']:.3f} ms")
        print(f"Max latency:       {stats['latency_max_ms']:.3f} ms")
        print(f"Std deviation:     {stats['latency_stdev_ms']:.3f} ms")
        print(f"{'='*70}\n")

    def compare_results(self):
        """Compare multiple test results"""
        if len(self.test_results) < 2:
            print("Need at least 2 tests to compare!")
            return

        print("\n" + "="*70)
        print("COMPARISON SUMMARY")
        print("="*70)

        # Sort by average latency
        sorted_tests = sorted(
            [(name, data) for name, data in self.test_results.items() if 'latency_avg_ms' in data],
            key=lambda x: x[1]['latency_avg_ms']
        )

        print(f"\n{'Test Name':<20} {'Avg (ms)':<12} {'Min (ms)':<12} {'Max (ms)':<12} {'Loss %':<10}")
        print("-" * 70)

        for name, data in sorted_tests:
            print(f"{name:<20} {data['latency_avg_ms']:<12.3f} {data['latency_min_ms']:<12.3f} "
                  f"{data['latency_max_ms']:<12.3f} {data['packet_loss_percent']:<10.1f}")

        if len(sorted_tests) >= 2:
            fastest = sorted_tests[0]
            slowest = sorted_tests[-1]

            diff_ms = slowest[1]['latency_avg_ms'] - fastest[1]['latency_avg_ms']
            diff_percent = (diff_ms / fastest[1]['latency_avg_ms']) * 100

            print("\n" + "="*70)
            print(f"Fastest: {fastest[0]} ({fastest[1]['latency_avg_ms']:.3f}ms)")
            print(f"Slowest: {slowest[0]} ({slowest[1]['latency_avg_ms']:.3f}ms)")
            print(f"Difference: {diff_ms:.3f}ms ({diff_percent:.1f}% slower)")
            print("="*70)

    def save_results(self, filename: str):
        """Save all test results to JSON"""
        output = {
            'test_results': self.test_results,
            'timestamp': time.time(),
            'test_type': 'network_latency_comparison'
        }

        with open(filename, 'w') as f:
            json.dump(output, f, indent=2)

        print(f"\n💾 Results saved to: {filename}")

def main():
    rclpy.init()
    node = NetworkLatencyTest()

    import threading
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,))
    ros_thread.daemon = True
    ros_thread.start()

    print("\nCOMMANDS:")
    print("  t <name> - Run test with given name (e.g., 't wired')")
    print("  c - Compare all test results")
    print("  s - Save results to file")
    print("  h - Show this help")
    print("  q - Quit\n")

    print("EXAMPLE USAGE:")
    print("  1. Connect via ethernet cable")
    print("  2. Run: 't ethernet'")
    print("  3. Switch to WiFi")
    print("  4. Run: 't wifi_5ghz'")
    print("  5. Run: 'c' to compare")
    print("  6. Run: 's' to save\n")

    try:
        while True:
            cmd = input("Command: ").strip()

            if cmd.startswith('t '):
                test_name = cmd[2:].strip()
                if test_name:
                    node.run_test(test_name, num_pings=100, interval=0.05)
                else:
                    print("❌ Please provide a test name (e.g., 't wired')")

            elif cmd == 'c':
                node.compare_results()

            elif cmd == 's':
                timestamp = int(time.time())
                filename = f"network_latency_comparison_{timestamp}.json"
                node.save_results(filename)
                node.compare_results()

            elif cmd == 'h':
                print("\nCOMMANDS:")
                print("  t <name> - Run test with given name")
                print("  c - Compare all test results")
                print("  s - Save results to file")
                print("  h - Show this help")
                print("  q - Quit\n")

            elif cmd == 'q':
                break

            else:
                print("❓ Unknown command. Type 'h' for help.\n")

    except KeyboardInterrupt:
        print("\n")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
