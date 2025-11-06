#!/usr/bin/env python3
"""
MAVROS Setup Checker
Verifies prerequisites for MAVROS connection to Pixhawk
"""

import subprocess
import sys
import os
from pathlib import Path
import serial.tools.list_ports


def check_serial_devices():
    """Check for connected Pixhawk (serial devices)"""
    print("\n📡 Checking for Pixhawk serial connection...")

    ports = serial.tools.list_ports.comports()
    pixhawk_ports = []

    for port in ports:
        # Common Pixhawk identifiers
        if 'USB' in port.device or 'ACM' in port.device:
            print(f"   Found: {port.device} - {port.description}")
            pixhawk_ports.append(port.device)

    if not pixhawk_ports:
        print("   No serial devices found")
        print("   → Connect Pixhawk via USB")
        return False

    return True


def check_micro_xrce_agent():
    """Check if MicroXRCEAgent is running"""
    print("\n🔧 Checking for MicroXRCEAgent...")

    try:
        result = subprocess.run(['pgrep', '-f', 'MicroXRCEAgent'],
                              capture_output=True, text=True)
        if result.returncode == 0:
            pids = result.stdout.strip().split('\n')
            print(f"   MicroXRCEAgent is running (PID: {', '.join(pids)})")
            return True
        else:
            print("   MicroXRCEAgent is NOT running")
            print("   → Start it with:")
            print("      MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600")
            print("      (or /dev/ttyACM0 depending on your device)")
            return False
    except FileNotFoundError:
        print("   MicroXRCEAgent not found in PATH")
        print("   → Install Micro-XRCE-DDS-Agent")
        return False


def check_ros2_topics():
    """Check if PX4 ROS2 topics are available"""
    print("\nChecking for PX4 ROS2 topics...")

    try:
        result = subprocess.run(['ros2', 'topic', 'list'],
                              capture_output=True, text=True, timeout=5)

        topics = result.stdout
        required_topics = [
            '/fmu/in/trajectory_setpoint',
            '/fmu/in/offboard_control_mode',
            '/fmu/out/vehicle_local_position'
        ]

        all_present = True
        for topic in required_topics:
            if topic in topics:
                print(f"   {topic}")
            else:
                print(f"   {topic} (missing)")
                all_present = False

        if not all_present:
            print("\n   → Make sure:")
            print("      1. MicroXRCEAgent is running")
            print("      2. PX4 is running (SITL or hardware)")
            print("      3. PX4 uxrce_dds_client is started")
            return False

        return True

    except subprocess.TimeoutExpired:
        print("   Timeout checking topics")
        return False
    except FileNotFoundError:
        print("   ros2 command not found")
        print("   → Source ROS2 workspace")
        return False


def check_px4_msgs():
    """Check if px4_msgs package is available"""
    print("\n📦 Checking for px4_msgs package...")

    try:
        result = subprocess.run(['ros2', 'pkg', 'list'],
                              capture_output=True, text=True, timeout=5)

        if 'px4_msgs' in result.stdout:
            print("   px4_msgs package found")
            return True
        else:
            print("   px4_msgs package not found")
            print("   → Build px4_msgs in your ROS2 workspace")
            return False

    except subprocess.TimeoutExpired:
        print("   Timeout checking packages")
        return False
    except FileNotFoundError:
        print("   ros2 command not found")
        return False


def check_dependencies():
    """Check Python dependencies"""
    print("\n🐍 Checking Python dependencies...")

    dependencies = ['rclpy', 'geometry_msgs']
    all_present = True

    for dep in dependencies:
        try:
            __import__(dep)
            print(f"   {dep}")
        except ImportError:
            print(f"   {dep} (missing)")
            all_present = False

    if not all_present:
        print("   → Install missing dependencies:")
        print("      pip3 install rclpy geometry-msgs")

    return all_present


def check_log_directory():
    """Check if results directory exists (relative to script)"""
    print("\n📁 Checking results directory...")

    script_dir = Path(__file__).parent
    log_dir = script_dir / "results"

    if log_dir.exists():
        print(f"   {log_dir} exists")

        # Check if writable
        if os.access(log_dir, os.W_OK):
            print("   Directory is writable")
            return True
        else:
            print("   Directory is not writable")
            return False
    else:
        print(f"    {log_dir} does not exist")
        print("   → Creating directory...")
        try:
            log_dir.mkdir(exist_ok=True)
            print("   Created successfully")
            return True
        except Exception as e:
            print(f"   Failed to create: {e}")
            return False


def main():
    print("\n" + "=" * 70)
    print("MAVROS SETUP CHECKER")
    print("Jetson → Pixhawk MAVROS Connection Verification")
    print("=" * 70)

    checks = {
        'Serial Devices': check_serial_devices(),
        'MicroXRCEAgent': check_micro_xrce_agent(),
        'ROS2 Topics': check_ros2_topics(),
        'px4_msgs Package': check_px4_msgs(),
        'Python Dependencies': check_dependencies(),
        'Log Directory': check_log_directory(),
    }

    print("\n" + "=" * 70)
    print("SUMMARY")
    print("=" * 70)

    all_passed = True
    for check_name, passed in checks.items():
        status = "PASS" if passed else "FAIL"
        print(f"{check_name:.<30} {status}")
        if not passed:
            all_passed = False

    print("=" * 70)

    if all_passed:
        print("\nAll checks passed! MAVROS setup verified.")
        print("\nYou can now:")
        print("   - Launch MAVROS: ros2 launch mavros px4.launch fcu_url:=serial:///dev/ttyACM0:115200")
        print("   - Run mission planner or other MAVROS-based scripts")
        return 0
    else:
        print("\nSome checks failed. Fix the issues above before using MAVROS.")
        return 1


if __name__ == "__main__":
    sys.exit(main())
