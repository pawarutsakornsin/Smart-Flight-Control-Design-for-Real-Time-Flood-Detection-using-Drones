#!/usr/bin/env python3
"""
Automated ARM Latency Testing Script
Runs all three measurement protocols with specified number of iterations.
"""

import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
import argparse


class Colors:
    """Terminal colors for output"""
    RED = '\033[0;31m'
    GREEN = '\033[0;32m'
    YELLOW = '\033[1;33m'
    BLUE = '\033[0;34m'
    BOLD = '\033[1m'
    NC = '\033[0m'  # No Color


def log(msg, color=Colors.GREEN):
    """Print log message with timestamp"""
    timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    print(f"{color}[{timestamp}]{Colors.NC} {msg}")


def log_error(msg):
    """Print error message"""
    log(f"ERROR: {msg}", Colors.RED)


def log_warning(msg):
    """Print warning message"""
    log(f"WARNING: {msg}", Colors.YELLOW)


def log_info(msg):
    """Print info message"""
    log(f"INFO: {msg}", Colors.BLUE)


def check_process(process_name):
    """Check if a process is running"""
    try:
        result = subprocess.run(
            ['pgrep', '-f', process_name],
            capture_output=True,
            text=True
        )
        return result.returncode == 0
    except Exception:
        return False


def run_command(cmd, log_file=None):
    """Run a command and stream output"""
    try:
        process = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            universal_newlines=True
        )

        # Stream output
        for line in process.stdout:
            print(line, end='')
            if log_file:
                log_file.write(line)

        process.wait()
        return process.returncode == 0

    except Exception as e:
        log_error(f"Command failed: {e}")
        return False


def run_tests(num_tests=100, delay=1.0, output_dir=None):
    """Run all latency tests"""

    # Create output directory
    if output_dir is None:
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        output_dir = Path(f'results_{timestamp}')
    else:
        output_dir = Path(output_dir)

    output_dir.mkdir(exist_ok=True)

    log_file_path = output_dir / 'test_run.log'

    print()
    print("=" * 80)
    print("           ARM LATENCY MEASUREMENT - AUTOMATED TEST SUITE")
    print("=" * 80)
    print()
    print("Configuration:")
    print(f"  • Number of tests per protocol: {num_tests}")
    print(f"  • Delay between tests: {delay}s")
    print(f"  • Output directory: {output_dir}")
    print()
    print("This will run three protocols:")
    print("  1. DDS (Micro-XRCE-DDS)")
    print("  2. MAVLink (MAVROS)")
    print("  3. Hybrid (MAVLink commands + DDS telemetry)")
    print()
    print("=" * 80)
    print()

    with open(log_file_path, 'w') as log_file:
        log_file.write(f"Test started at: {datetime.now()}\n")
        log_file.write(f"Configuration: {num_tests} tests, {delay}s delay\n")
        log_file.write("=" * 80 + "\n\n")

        log("Starting automated test suite...")
        log(f"Output directory: {output_dir}")

        # ==================== Test 1: DDS ====================
        print()
        log("========== TEST 1/3: DDS (Micro-XRCE-DDS) ==========")
        print()

        log_info("Checking if MicroXRCEAgent is running...")
        if not check_process("MicroXRCEAgent"):
            log_error("MicroXRCEAgent is not running!")
            log_error("Please start it with:")
            log_error("  ./MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600")
            return False
        log("✓ MicroXRCEAgent is running")

        log_info(f"Starting DDS latency test ({num_tests} iterations)...")
        cmd = [
            'python3', 'measure_arm_latency_dds.py',
            '--auto',
            '--num-tests', str(num_tests),
            '--delay', str(delay),
            '--json-output', str(output_dir / 'dds_results.json')
        ]

        if not run_command(cmd, log_file):
            log_error("DDS test failed!")
            return False

        log("✓ DDS test completed successfully")
        log_info("Waiting 5 seconds before next test...")
        time.sleep(5)

        # ==================== Test 2: MAVLink ====================
        print()
        log("========== TEST 2/3: MAVLink (MAVROS) ==========")
        print()

        log_info("Checking if MAVROS is running...")
        if not check_process("mavros_node"):
            log_error("MAVROS is not running!")
            log_error("Please start it with:")
            log_error("  ros2 launch mavros px4.launch fcu_url:=serial:///dev/ttyUSB0:921600")
            return False
        log("✓ MAVROS is running")

        log_info(f"Starting MAVLink latency test ({num_tests} iterations)...")
        cmd = [
            'python3', 'measure_arm_latency_mavproxy.py',
            '--auto',
            '--num-tests', str(num_tests),
            '--delay', str(delay),
            '--json-output', str(output_dir / 'mavlink_results.json')
        ]

        if not run_command(cmd, log_file):
            log_error("MAVLink test failed!")
            return False

        log("✓ MAVLink test completed successfully")
        log_info("Waiting 5 seconds before next test...")
        time.sleep(5)

        # ==================== Test 3: Hybrid ====================
        print()
        log("========== TEST 3/3: Hybrid (MAVLink + DDS) ==========")
        print()

        log_info("Checking if both MAVROS and MicroXRCEAgent are running...")
        if not check_process("mavros_node"):
            log_error("MAVROS is not running!")
            return False
        if not check_process("MicroXRCEAgent"):
            log_error("MicroXRCEAgent is not running!")
            return False
        log("✓ Both MAVROS and MicroXRCEAgent are running")

        log_info(f"Starting Hybrid latency test ({num_tests} iterations)...")
        cmd = [
            'python3', 'measure_arm_latency_hybrid.py',
            '--auto',
            '--num-tests', str(num_tests),
            '--delay', str(delay),
            '--json-output', str(output_dir / 'hybrid_results.json')
        ]

        if not run_command(cmd, log_file):
            log_error("Hybrid test failed!")
            return False

        log("✓ Hybrid test completed successfully")

        # ==================== Generate Reports ====================
        print()
        log("========== Generating Reports ==========")
        print()

        log_info("Generating Excel spreadsheet...")
        cmd = [
            'python3', 'json_to_excel.py',
            '-d', str(output_dir),
            '-o', str(output_dir / 'latency_results.xlsx')
        ]
        run_command(cmd, log_file)

        log_info("Generating plots...")
        cmd = [
            'python3', 'plot_latency_analysis.py',
            '-d', str(output_dir),
            '-o', str(output_dir / 'plots')
        ]
        run_command(cmd, log_file)

        log_info("Generating presentation plots...")
        cmd = [
            'python3', 'plot_presentation_summary.py',
            '-d', str(output_dir),
            '-o', str(output_dir / 'plots')
        ]
        run_command(cmd, log_file)

        log_info("Generating statistics summary...")
        cmd = ['python3', 'show_stats.py', str(output_dir)]
        result = subprocess.run(cmd, capture_output=True, text=True)
        stats_file = output_dir / 'statistics_summary.txt'
        with open(stats_file, 'w') as f:
            f.write(result.stdout)

    # ==================== Summary ====================
    print()
    print("=" * 80)
    log("✓✓✓ ALL TESTS COMPLETED SUCCESSFULLY ✓✓✓")
    print("=" * 80)
    print()
    print(f"Results saved to: {output_dir}/")
    print()
    print("Generated files:")
    print("  • dds_results.json           - DDS measurements")
    print("  • mavlink_results.json       - MAVLink measurements")
    print("  • hybrid_results.json        - Hybrid measurements")
    print("  • latency_results.xlsx       - Excel spreadsheet")
    print("  • plots/                     - All visualization plots")
    print("  • statistics_summary.txt     - Statistics summary")
    print("  • test_run.log              - Complete test log")
    print()
    print("Quick statistics:")

    # Show statistics
    subprocess.run(['python3', 'show_stats.py', str(output_dir)])

    print()
    print("=" * 80)

    return True


def main():
    parser = argparse.ArgumentParser(
        description='Automated ARM latency testing for all protocols'
    )
    parser.add_argument(
        '-n', '--num-tests',
        type=int,
        default=100,
        help='Number of tests per protocol (default: 100)'
    )
    parser.add_argument(
        '--delay',
        type=float,
        default=1.0,
        help='Delay in seconds between tests (default: 1.0)'
    )
    parser.add_argument(
        '-o', '--output-dir',
        type=str,
        help='Output directory (default: results_TIMESTAMP)'
    )
    parser.add_argument(
        '--check-only',
        action='store_true',
        help='Only check if required processes are running'
    )

    args = parser.parse_args()

    if args.check_only:
        print("Checking required processes...")
        print()

        print("Checking MicroXRCEAgent...", end=' ')
        if check_process("MicroXRCEAgent"):
            print(f"{Colors.GREEN}✓ Running{Colors.NC}")
        else:
            print(f"{Colors.RED}✗ Not running{Colors.NC}")

        print("Checking MAVROS...", end=' ')
        if check_process("mavros_node"):
            print(f"{Colors.GREEN}✓ Running{Colors.NC}")
        else:
            print(f"{Colors.RED}✗ Not running{Colors.NC}")

        print()
        return

    # Run tests
    success = run_tests(
        num_tests=args.num_tests,
        delay=args.delay,
        output_dir=args.output_dir
    )

    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()
