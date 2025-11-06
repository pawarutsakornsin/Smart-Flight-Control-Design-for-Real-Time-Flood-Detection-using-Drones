#!/usr/bin/env python3
"""
Compare ARM latency across different connection methods:
- Serial (USB)
- UDP (WiFi/Ethernet)
- TCP (WiFi/Ethernet)
- Serial wireless (telemetry radio)

This script runs the latency test with different MAVROS connection methods
and compares the results.
"""

import subprocess
import time
import argparse
import json
import os
from datetime import datetime


class ConnectionMethodComparison:
    def __init__(self, num_tests=10, auto_mode=True, delay=2.0):
        self.num_tests = num_tests
        self.auto_mode = auto_mode
        self.delay = delay
        self.results = {}

    def test_connection_method(self, method_name, fcu_url):
        """
        Test a specific connection method

        Args:
            method_name: Human-readable name (e.g., "Serial USB", "UDP WiFi")
            fcu_url: MAVROS fcu_url parameter (e.g., "serial:///dev/ttyACM0:115200")

        Returns:
            dict: Results from all test runs
        """
        print(f"\n{'='*70}")
        print(f"Testing: {method_name}")
        print(f"FCU URL: {fcu_url}")
        print(f"{'='*70}\n")

        # Step 1: Launch MAVROS with the specified connection
        print(f"Step 1: Launching MAVROS with {method_name}...")
        mavros_cmd = [
            'ros2', 'launch', 'mavros', 'px4.launch',
            f'fcu_url:={fcu_url}'
        ]

        print(f"Command: {' '.join(mavros_cmd)}")
        print("Please launch MAVROS manually with the above command in another terminal")
        print("Press Enter when MAVROS is connected and ready...")
        input()

        # Step 2: Run latency tests
        print(f"\nStep 2: Running {self.num_tests} latency tests...")
        test_cmd = [
            'python3',
            'scripts/measure_arm_latency_detailed.py',
            '-n', str(self.num_tests),
            '--delay', str(self.delay)
        ]

        if self.auto_mode:
            test_cmd.append('--auto')

        print(f"Command: {' '.join(test_cmd)}")
        print("\nStarting tests in 3 seconds...")
        time.sleep(3)

        # Run the test and capture output
        try:
            result = subprocess.run(
                test_cmd,
                capture_output=True,
                text=True,
                timeout=300  # 5 minute timeout
            )

            # Parse the output to extract statistics
            output = result.stdout
            stats = self.parse_statistics(output)

            if stats:
                self.results[method_name] = {
                    'fcu_url': fcu_url,
                    'stats': stats,
                    'timestamp': datetime.now().isoformat()
                }
                print(f"\n✓ {method_name} test complete!")
                return stats
            else:
                print(f"\n✗ Failed to parse results for {method_name}")
                return None

        except subprocess.TimeoutExpired:
            print(f"\n✗ Test timed out for {method_name}")
            return None
        except Exception as e:
            print(f"\n✗ Error running test for {method_name}: {e}")
            return None

    def parse_statistics(self, output):
        """
        Parse the statistics output from measure_arm_latency_detailed.py

        Returns:
            dict: Parsed statistics or None if parsing failed
        """
        stats = {}
        lines = output.split('\n')

        current_metric = None
        for line in lines:
            if 'Command Acceptance' in line:
                current_metric = 'acceptance'
                stats[current_metric] = {}
            elif 'Arming Work' in line:
                current_metric = 'arming_work'
                stats[current_metric] = {}
            elif 'Total Latency' in line:
                current_metric = 'total'
                stats[current_metric] = {}
            elif current_metric and 'Mean:' in line:
                try:
                    value = float(line.split()[1])
                    stats[current_metric]['mean'] = value
                except (ValueError, IndexError):
                    pass
            elif current_metric and 'Median:' in line:
                try:
                    value = float(line.split()[1])
                    stats[current_metric]['median'] = value
                except (ValueError, IndexError):
                    pass
            elif current_metric and 'Min:' in line:
                try:
                    value = float(line.split()[1])
                    stats[current_metric]['min'] = value
                except (ValueError, IndexError):
                    pass
            elif current_metric and 'Max:' in line:
                try:
                    value = float(line.split()[1])
                    stats[current_metric]['max'] = value
                except (ValueError, IndexError):
                    pass
            elif current_metric and 'StdDev:' in line:
                try:
                    value = float(line.split()[1])
                    stats[current_metric]['stddev'] = value
                except (ValueError, IndexError):
                    pass

        return stats if stats else None

    def print_comparison(self):
        """Print comparison of all tested methods"""
        if not self.results:
            print("\nNo results to compare!")
            return

        print("\n" + "="*80)
        print("CONNECTION METHOD COMPARISON SUMMARY")
        print("="*80 + "\n")

        # Print table header
        print(f"{'Method':<25} {'Mean (ms)':<12} {'Median (ms)':<12} {'StdDev (ms)':<12}")
        print("-" * 80)

        # Print results for each method
        for method_name, data in self.results.items():
            stats = data['stats']
            if 'total' in stats and 'mean' in stats['total']:
                mean = stats['total'].get('mean', 'N/A')
                median = stats['total'].get('median', 'N/A')
                stddev = stats['total'].get('stddev', 'N/A')

                print(f"{method_name:<25} {mean:<12.2f} {median:<12.2f} {stddev:<12.2f}")

        print("-" * 80)

        # Detailed breakdown
        print("\nDETAILED BREAKDOWN:")
        print("="*80)

        for method_name, data in self.results.items():
            print(f"\n{method_name}:")
            print(f"  Connection: {data['fcu_url']}")
            stats = data['stats']

            for metric in ['acceptance', 'arming_work', 'total']:
                if metric in stats:
                    metric_name = metric.replace('_', ' ').title()
                    print(f"\n  {metric_name}:")
                    for key, value in stats[metric].items():
                        print(f"    {key.capitalize():<10}: {value:>8.2f} ms")

        print("\n" + "="*80)

    def save_results(self, filename='connection_comparison_results.json'):
        """Save results to JSON file"""
        filepath = os.path.join('scripts', filename)
        with open(filepath, 'w') as f:
            json.dump(self.results, f, indent=2)
        print(f"\nResults saved to: {filepath}")


def main():
    parser = argparse.ArgumentParser(
        description='Compare ARM latency across different connection methods'
    )
    parser.add_argument(
        '-n', '--num-tests',
        type=int,
        default=10,
        help='Number of tests per connection method (default: 10)'
    )
    parser.add_argument(
        '--delay',
        type=float,
        default=2.0,
        help='Delay between tests in seconds (default: 2.0)'
    )
    parser.add_argument(
        '--methods',
        nargs='+',
        choices=['serial', 'udp', 'tcp', 'telemetry'],
        default=['serial'],
        help='Connection methods to test'
    )
    parser.add_argument(
        '--serial-port',
        default='/dev/ttyACM0',
        help='Serial port for USB connection (default: /dev/ttyACM0)'
    )
    parser.add_argument(
        '--serial-baud',
        default='115200',
        help='Serial baud rate (default: 115200)'
    )
    parser.add_argument(
        '--udp-addr',
        default='127.0.0.1:14540',
        help='UDP address for wireless connection (default: 127.0.0.1:14540)'
    )
    parser.add_argument(
        '--tcp-addr',
        default='127.0.0.1:5760',
        help='TCP address for wireless connection (default: 127.0.0.1:5760)'
    )
    parser.add_argument(
        '--telemetry-port',
        default='/dev/ttyUSB0',
        help='Serial port for telemetry radio (default: /dev/ttyUSB0)'
    )
    parser.add_argument(
        '--telemetry-baud',
        default='57600',
        help='Telemetry radio baud rate (default: 57600)'
    )
    parser.add_argument(
        '--output',
        default='connection_comparison_results.json',
        help='Output JSON file (default: connection_comparison_results.json)'
    )

    args = parser.parse_args()

    # Create comparison object
    comparison = ConnectionMethodComparison(
        num_tests=args.num_tests,
        auto_mode=True,
        delay=args.delay
    )

    # Define connection methods to test
    methods = {}

    if 'serial' in args.methods:
        methods['Serial USB'] = f"serial://{args.serial_port}:{args.serial_baud}"

    if 'udp' in args.methods:
        methods['UDP Wireless'] = f"udp://:{args.udp_addr}"

    if 'tcp' in args.methods:
        methods['TCP Wireless'] = f"tcp://{args.tcp_addr}"

    if 'telemetry' in args.methods:
        methods['Serial Telemetry Radio'] = f"serial://{args.telemetry_port}:{args.telemetry_baud}"

    # Run tests for each method
    print("\n" + "="*80)
    print("CONNECTION METHOD LATENCY COMPARISON")
    print("="*80)
    print(f"\nTests per method: {args.num_tests}")
    print(f"Delay between tests: {args.delay}s")
    print(f"Methods to test: {', '.join(methods.keys())}")
    print("\n" + "="*80)

    for method_name, fcu_url in methods.items():
        comparison.test_connection_method(method_name, fcu_url)

        print("\nReady for next method...")
        print("Press Enter to continue (or Ctrl+C to stop)...")
        try:
            input()
        except KeyboardInterrupt:
            print("\n\nStopped by user")
            break

    # Print and save comparison
    comparison.print_comparison()
    comparison.save_results(args.output)


if __name__ == '__main__':
    main()
