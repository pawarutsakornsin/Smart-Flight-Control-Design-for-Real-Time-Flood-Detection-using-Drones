#!/usr/bin/env python3
"""
GCS Setup Checker for Architecture B
Verifies prerequisites for running Architecture B latency test with QGroundControl
"""

import subprocess
import sys
import os
import socket
import time
from pathlib import Path


def check_network_connectivity(gcs_ip='192.168.1.100'):
    """Check if laptop (GCS) is reachable from Jetson"""
    print(f"\n🌐 Checking network connectivity to GCS ({gcs_ip})...")

    try:
        # Try ping
        result = subprocess.run(['ping', '-c', '3', '-W', '2', gcs_ip],
                              capture_output=True, text=True, timeout=10)

        if result.returncode == 0:
            print(f"   ✅ Can ping GCS at {gcs_ip}")
            # Extract average latency if possible
            for line in result.stdout.split('\n'):
                if 'avg' in line or 'min/avg/max' in line:
                    print(f"   ℹ️  {line.strip()}")
            return True
        else:
            print(f"   ❌ Cannot ping GCS at {gcs_ip}")
            print(f"   → Check:")
            print(f"      1. GCS IP is correct: {gcs_ip}")
            print(f"      2. Both devices on same network")
            print(f"      3. Windows firewall allows ICMP (ping)")
            print(f"      4. Run on GCS: netsh advfirewall firewall add rule name=\"Allow ICMPv4 In\" protocol=icmpv4:8,any dir=in action=allow")
            return False

    except subprocess.TimeoutExpired:
        print(f"   ❌ Ping timeout to {gcs_ip}")
        return False
    except Exception as e:
        print(f"   ❌ Error pinging: {e}")
        return False


def check_udp_port_listening(gcs_ip='192.168.1.100', port=14550):
    """Check if GCS is listening on MAVLink UDP port"""
    print(f"\n📡 Checking if GCS is listening on UDP port {port}...")

    try:
        # Try to send a UDP packet and see if port is open
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(2.0)

        # Send a small test packet
        test_data = b'\xfe\x00\x00\x00\x00\x00'  # Minimal MAVLink-like packet
        sock.sendto(test_data, (gcs_ip, port))

        print(f"   ✅ Can send UDP packets to {gcs_ip}:{port}")
        print(f"   ℹ️  Note: This doesn't confirm QGC is listening, only that packets can be sent")

        sock.close()
        return True

    except socket.timeout:
        print(f"   ⚠️  UDP socket timeout (expected - no response from QGC)")
        print(f"   ℹ️  This is normal if QGC isn't running yet")
        return True  # Not a failure - QGC might not be running
    except socket.error as e:
        print(f"   ❌ Socket error: {e}")
        return False
    except Exception as e:
        print(f"   ❌ Error: {e}")
        return False


def check_local_ip():
    """Check Jetson's local IP address"""
    print("\n🖥️  Checking Jetson's network configuration...")

    try:
        # Get hostname
        hostname = socket.gethostname()
        print(f"   ℹ️  Hostname: {hostname}")

        # Get local IP
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        local_ip = s.getsockname()[0]
        s.close()

        print(f"   ✅ Jetson IP: {local_ip}")
        print(f"   ℹ️  Use this IP when configuring QGC connection")
        return True

    except Exception as e:
        print(f"   ⚠️  Could not determine local IP: {e}")
        print(f"   → Run: ip addr show")
        return False


def check_pymavlink():
    """Check if pymavlink is installed"""
    print("\n🐍 Checking Python dependencies...")

    try:
        import pymavlink
        from pymavlink import mavutil
        print(f"   ✅ pymavlink installed")
        print(f"   ℹ️  Version: {pymavlink.__version__ if hasattr(pymavlink, '__version__') else 'unknown'}")
        return True
    except ImportError:
        print(f"   ❌ pymavlink not installed")
        print(f"   → Install with: pip3 install pymavlink")
        return False


def check_rclpy():
    """Check if rclpy is available"""
    try:
        import rclpy
        print(f"   ✅ rclpy installed")
        return True
    except ImportError:
        print(f"   ❌ rclpy not installed")
        print(f"   → Install ROS2")
        return False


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


def check_qgc_instructions():
    """Display QGroundControl setup instructions"""
    print("\n📋 QGroundControl Setup Instructions:")
    print("=" * 70)
    print("SETUP: Jetson ←WiFi→ Laptop (QGC) ←Telemetry Radio→ Pixhawk")
    print("=" * 70)
    print()
    print("1. On your laptop, ensure QGroundControl is installed")
    print("   Download from: https://qgroundcontrol.com")
    print()
    print("2. Connect Pixhawk to QGC via Telemetry Radio:")
    print("   - Plug telemetry radio into laptop USB")
    print("   - If not recognized, install drivers:")
    print("     • SiLabs CP210x: https://www.silabs.com/developers/usb-to-uart-bridge-vcp-drivers")
    print("     • FTDI: https://ftdichip.com/drivers/vcp-drivers/")
    print("   - In Device Manager (Windows), note the COM port (e.g., COM3)")
    print()
    print("3. Configure QGC Telemetry Radio Link:")
    print("   - Open QGroundControl")
    print("   - Go to: Application Settings → Comm Links")
    print("   - Should see a Serial/USB link for telemetry radio")
    print("   - Make sure it's CONNECTED (not just enabled)")
    print("   - Verify you see Pixhawk status in QGC")
    print()
    print("4. ⚠️  CRITICAL: Add UDP Link for Jetson")
    print("   - In Comm Links, click 'Add'")
    print("   - Name: 'Jetson UDP'")
    print("   - Type: UDP")
    print("   - Port: 14550")
    print("   - Check 'Automatically Connect on Start'")
    print("   - Click OK, then CONNECT the link")
    print()
    print("   → QGC will now forward MAVLink between radio and UDP!")
    print()
    print("5. Firewall configuration (Windows):")
    print("   - Allow incoming UDP port 14550")
    print("   - Allow ICMP (ping)")
    print("   - PowerShell command:")
    print('     netsh advfirewall firewall add rule name="QGC UDP" dir=in action=allow protocol=UDP localport=14550')
    print('     netsh advfirewall firewall add rule name="Allow ICMPv4 In" protocol=icmpv4:8,any dir=in action=allow')
    print()
    print("6. Verification:")
    print("   - Both Comm Links should show 'Connected' in QGC")
    print("   - Telemetry radio link: Pixhawk → QGC")
    print("   - UDP link: Jetson → QGC")
    print("   - QGC will route MAVLink between them automatically")
    print()
    print("=" * 70)
    print("ALTERNATIVE: Use MAVProxy instead of QGC")
    print("=" * 70)
    print("If QGC forwarding doesn't work, use MAVProxy on laptop:")
    print()
    print("  pip install MAVProxy")
    print("  mavproxy.py --master=COM3:57600 --out=udpout:JETSON_IP:14550")
    print()
    print("  (Replace COM3 with your telemetry radio port)")
    print("  (Replace JETSON_IP with your Jetson's IP address)")
    print("=" * 70)


def test_mavlink_connection(gcs_ip='192.168.1.100', gcs_port=14550, timeout=5):
    """Try to establish MAVLink connection and listen for heartbeat"""
    print(f"\n💓 Testing MAVLink connection to {gcs_ip}:{gcs_port}...")

    try:
        from pymavlink import mavutil

        # Create MAVLink connection
        connection_string = f'udpout:{gcs_ip}:{gcs_port}'
        print(f"   ℹ️  Connecting: {connection_string}")

        mav = mavutil.mavlink_connection(connection_string, source_system=255)

        print(f"   ℹ️  Waiting for heartbeat (timeout: {timeout}s)...")
        start_time = time.time()

        # Request heartbeat
        mav.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0
        )

        # Wait for heartbeat
        msg = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=timeout)

        if msg:
            elapsed = time.time() - start_time
            print(f"   ✅ Received heartbeat from system {msg.get_srcSystem()} in {elapsed:.2f}s")
            print(f"   ℹ️  Type: {msg.type}, Autopilot: {msg.autopilot}")
            print(f"   ℹ️  Base mode: {msg.base_mode}, System status: {msg.system_status}")
            mav.close()
            return True
        else:
            print(f"   ❌ No heartbeat received within {timeout}s")
            print(f"   → Check:")
            print(f"      1. QGroundControl is running on {gcs_ip}")
            print(f"      2. Pixhawk is connected to QGC (via USB or telemetry)")
            print(f"      3. QGC is listening on UDP port {gcs_port}")
            print(f"      4. Firewall allows UDP {gcs_port}")
            mav.close()
            return False

    except ImportError:
        print(f"   ❌ pymavlink not available")
        return False
    except Exception as e:
        print(f"   ❌ Error: {e}")
        return False


def main():
    print("\n" + "=" * 70)
    print("ARCHITECTURE B SETUP CHECKER (GCS)")
    print("Jetson → WiFi → Laptop (QGC) → Pixhawk Test")
    print("=" * 70)

    # Get GCS IP from command line or use default
    gcs_ip = '192.168.1.100'  # Default
    if len(sys.argv) > 1:
        gcs_ip = sys.argv[1]
        print(f"\nUsing GCS IP: {gcs_ip}")
    else:
        print(f"\nUsing default GCS IP: {gcs_ip}")
        print(f"(Run with: python3 {Path(__file__).name} <GCS_IP> to specify different IP)")

    checks = {
        'Jetson IP Configuration': check_local_ip(),
        'Python Dependencies (pymavlink)': check_pymavlink(),
        'Python Dependencies (rclpy)': check_rclpy(),
        'Network Connectivity (Ping)': check_network_connectivity(gcs_ip),
        'UDP Port Accessibility': check_udp_port_listening(gcs_ip, 14550),
        'Results Directory': check_results_directory(),
    }

    # Test MAVLink connection (this is the real test)
    checks['MAVLink Heartbeat'] = test_mavlink_connection(gcs_ip, 14550, timeout=5)

    print("\n" + "=" * 70)
    print("SUMMARY")
    print("=" * 70)

    all_passed = True
    for check_name, passed in checks.items():
        status = "✅ PASS" if passed else "❌ FAIL"
        print(f"{check_name:.<40} {status}")
        if not passed:
            all_passed = False

    print("=" * 70)

    # Always show QGC instructions
    check_qgc_instructions()

    if all_passed:
        print("\n✅ All checks passed! Ready to run Architecture B test.")
        print("\nRun the test with:")
        print(f"   python3 architecture_b_gcs.py --gcs-ip {gcs_ip}")
        return 0
    else:
        print("\n❌ Some checks failed. Fix the issues above before running the test.")
        print("\nMost common issues:")
        print("1. QGroundControl not running on laptop")
        print("2. Pixhawk not connected to QGroundControl")
        print("3. Windows firewall blocking UDP port 14550 or ICMP")
        print("4. Incorrect GCS IP address")
        return 1


if __name__ == "__main__":
    sys.exit(main())
