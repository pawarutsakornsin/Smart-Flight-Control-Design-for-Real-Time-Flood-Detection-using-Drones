#!/usr/bin/env python3
"""
MAVROS Setup Checker
Verifies prerequisites for running Architecture A latency test with MAVROS
"""

import subprocess
import sys
import os
from pathlib import Path


def check_mavros_running():
    """Check if MAVROS node is running"""
    print("\n🔧 Checking for MAVROS...")

    try:
        result = subprocess.run(['ros2', 'node', 'list'],
                              capture_output=True, text=True, timeout=5)

        if '/mavros' in result.stdout:
            print("   ✅ MAVROS node is running")
            return True
        else:
            print("   ❌ MAVROS node is NOT running")
            print("   → Start it with:")
            print("      ros2 launch mavros px4.launch fcu_url:=/dev/ttyUSB0:921600")
            print("      (or adjust device and baudrate)")
            return False

    except subprocess.TimeoutExpired:
        print("   ❌ Timeout checking nodes")
        return False
    except FileNotFoundError:
        print("   ❌ ros2 command not found")
        return False


def check_mavros_topics():
    """Check if MAVROS topics are available"""
    print("\n📊 Checking for MAVROS topics...")

    try:
        result = subprocess.run(['ros2', 'topic', 'list'],
                              capture_output=True, text=True, timeout=5)

        topics = result.stdout
        required_topics = [
            '/mavros/state',
            '/mavros/setpoint_position/local',
            '/mavros/local_position/pose',
        ]

        all_present = True
        for topic in required_topics:
            if topic in topics:
                print(f"   ✅ {topic}")
            else:
                print(f"   ❌ {topic} (missing)")
                all_present = False

        if not all_present:
            print("\n   → Make sure:")
            print("      1. MAVROS is running")
            print("      2. Pixhawk is connected and responding")
            print("      3. Check: ros2 topic list | grep mavros")
            return False

        return True

    except subprocess.TimeoutExpired:
        print("   ❌ Timeout checking topics")
        return False
    except FileNotFoundError:
        print("   ❌ ros2 command not found")
        return False


def check_mavros_connection():
    """Check if MAVROS is connected to Pixhawk"""
    print("\n📡 Checking MAVROS connection...")

    try:
        result = subprocess.run(
            ['ros2', 'topic', 'echo', '/mavros/state', '--once'],
            capture_output=True, text=True, timeout=3
        )

        if 'connected: true' in result.stdout or 'connected:\n- true' in result.stdout:
            print("   ✅ MAVROS is connected to Pixhawk")
            # Try to extract mode
            if 'mode:' in result.stdout:
                mode_line = [line for line in result.stdout.split('\n') if 'mode:' in line]
                if mode_line:
                    print(f"   ℹ️  {mode_line[0].strip()}")
            return True
        else:
            print("   ⚠️  MAVROS is NOT connected to Pixhawk")
            print("   → Check:")
            print("      1. Pixhawk is powered on")
            print("      2. USB cable is connected")
            print("      3. Correct device in MAVROS launch: /dev/ttyUSB0")
            return False

    except subprocess.TimeoutExpired:
        print("   ❌ Timeout waiting for /mavros/state")
        print("   → MAVROS might not be running")
        return False
    except Exception as e:
        print(f"   ❌ Error checking connection: {e}")
        return False


def check_mavros_msgs():
    """Check if mavros_msgs package is available"""
    print("\n📦 Checking for mavros_msgs package...")

    try:
        result = subprocess.run(['ros2', 'pkg', 'list'],
                              capture_output=True, text=True, timeout=5)

        if 'mavros_msgs' in result.stdout:
            print("   ✅ mavros_msgs package found")
            return True
        else:
            print("   ❌ mavros_msgs package not found")
            print("   → Install MAVROS:")
            print("      sudo apt install ros-${ROS_DISTRO}-mavros")
            print("      sudo apt install ros-${ROS_DISTRO}-mavros-msgs")
            return False

    except subprocess.TimeoutExpired:
        print("   ❌ Timeout checking packages")
        return False
    except FileNotFoundError:
        print("   ❌ ros2 command not found")
        return False


def check_dependencies():
    """Check Python dependencies"""
    print("\n🐍 Checking Python dependencies...")

    dependencies = ['rclpy', 'geometry_msgs']
    all_present = True

    for dep in dependencies:
        try:
            __import__(dep)
            print(f"   ✅ {dep}")
        except ImportError:
            print(f"   ❌ {dep} (missing)")
            all_present = False

    if not all_present:
        print("   → Install missing dependencies:")
        print("      pip3 install rclpy")

    return all_present


def check_results_directory():
    """Check if results directory exists"""
    print("\n📁 Checking results directory...")

    script_dir = Path(__file__).parent
    results_dir = script_dir / "results"

    if results_dir.exists():
        print(f"   ✅ {results_dir} exists")
        if os.access(results_dir, os.W_OK):
            print("   ✅ Directory is writable")
            return True
        else:
            print("   ❌ Directory is not writable")
            return False
    else:
        print(f"   ⚠️  {results_dir} does not exist")
        print("   → Creating directory...")
        try:
            results_dir.mkdir(exist_ok=True)
            print("   ✅ Created successfully")
            return True
        except Exception as e:
            print(f"   ❌ Failed to create: {e}")
            return False


def main():
    print("\n" + "=" * 70)
    print("ARCHITECTURE A SETUP CHECKER (MAVROS)")
    print("Jetson → Pixhawk via MAVROS Test")
    print("=" * 70)

    checks = {
        'MAVROS Running': check_mavros_running(),
        'MAVROS Topics': check_mavros_topics(),
        'MAVROS Connection': check_mavros_connection(),
        'mavros_msgs Package': check_mavros_msgs(),
        'Python Dependencies': check_dependencies(),
        'Results Directory': check_results_directory(),
    }

    print("\n" + "=" * 70)
    print("SUMMARY")
    print("=" * 70)

    all_passed = True
    for check_name, passed in checks.items():
        status = "✅ PASS" if passed else "❌ FAIL"
        print(f"{check_name:.<30} {status}")
        if not passed:
            all_passed = False

    print("=" * 70)

    if all_passed:
        print("\n✅ All checks passed! Ready to run Architecture A test (MAVROS).")
        print("\nRun the test with:")
        print("   python3 architecture_a_mavros.py")
        return 0
    else:
        print("\n❌ Some checks failed. Fix the issues above before running the test.")
        print("\nQuick start MAVROS:")
        print("   ros2 launch mavros px4.launch fcu_url:=/dev/ttyUSB0:921600")
        return 1


if __name__ == "__main__":
    sys.exit(main())
