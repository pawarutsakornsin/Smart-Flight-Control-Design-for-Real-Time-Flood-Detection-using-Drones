# Diagnostic Tools

System verification and troubleshooting utilities for PX4 communication architectures.

## Overview

Pre-flight diagnostic tools that verify communication infrastructure before running experiments. These scripts check hardware connections, software dependencies, network configurations, and protocol implementations.

## Tools

### `check_mavros_setup.py`
Validates MAVROS configuration for direct Jetson-to-Pixhawk communication.

**Verifies**:
- Serial device detection (USB/ACM ports)
- MicroXRCEAgent process status
- ROS 2 topic availability (`/fmu/in/*`, `/fmu/out/*`)
- `px4_msgs` package installation
- Python dependencies (rclpy, geometry_msgs)
- Results directory permissions

**Usage**:
```bash
python3 check_mavros_setup.py
```

**Expected output**:
```
======================================================================
MAVROS SETUP CHECKER
Jetson → Pixhawk MAVROS Connection Verification
======================================================================

📡 Checking for Pixhawk serial connection...
   ✓ Found: /dev/ttyUSB0 - USB Serial Device

🔧 Checking for MicroXRCEAgent...
   ✓ MicroXRCEAgent is running (PID: 12345)

...

======================================================================
SUMMARY
======================================================================
Serial Devices.................. PASS
MicroXRCEAgent.................. PASS
ROS2 Topics..................... PASS
px4_msgs Package................ PASS
Python Dependencies............. PASS
Log Directory................... PASS
======================================================================
```

### `check_gcs_setup.py`
Validates ground control station (GCS) network connectivity for remote telemetry architectures.

**Verifies**:
- Network connectivity (ping test to GCS)
- UDP port accessibility (14550 MAVLink port)
- Jetson IP configuration
- Python dependencies (pymavlink, rclpy)
- MAVLink heartbeat reception
- Results directory setup

**Usage**:
```bash
# Default GCS IP (192.168.1.100)
python3 check_gcs_setup.py

# Custom GCS IP
python3 check_gcs_setup.py 192.168.1.50
```

**Architecture tested**:
```
Jetson ←WiFi→ Laptop (QGC) ←Telemetry Radio→ Pixhawk
```

**Includes troubleshooting guidance for**:
- QGroundControl UDP link configuration
- Windows firewall setup (UDP port 14550, ICMP)
- Telemetry radio driver installation
- MAVProxy alternative configuration

### `diagnose_mavros_connection.sh`
Shell script for rapid diagnostics of MAVROS communication issues.

**Usage**:
```bash
chmod +x diagnose_mavros_connection.sh
./diagnose_mavros_connection.sh
```

## Quick Start

### Pre-experiment Workflow

**For direct Jetson-Pixhawk testing**:
```bash
# 1. Connect Pixhawk via USB
# 2. Start MicroXRCEAgent
MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600

# 3. Verify setup
python3 check_mavros_setup.py
```

**For GCS-based testing**:
```bash
# 1. Connect Jetson and laptop to same WiFi network
# 2. Start QGroundControl on laptop
# 3. Configure QGC UDP link (port 14550)
# 4. Verify connectivity
python3 check_gcs_setup.py <LAPTOP_IP>
```

## Common Issues & Solutions

### Serial Device Not Found
**Symptoms**: No `/dev/ttyUSB*` or `/dev/ttyACM*` devices detected

**Solutions**:
```bash
# List USB devices
lsusb

# Check kernel messages
dmesg | grep tty

# Add user to dialout group
sudo usermod -a -G dialout $USER
# Log out and back in for changes to take effect
```

### ROS 2 Topics Not Visible
**Symptoms**: `ros2 topic list` shows no `/fmu/*` topics

**Solutions**:
1. Verify MicroXRCEAgent is running: `pgrep -a MicroXRCEAgent`
2. Check PX4 UXRCE client status: `listener vehicle_status`
3. Verify PX4 parameter: `param show UXRCE_DDS_CFG` (should be serial or UDP)
4. Restart agent: `pkill MicroXRCEAgent && MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600`

### Network Connectivity Issues
**Symptoms**: Cannot ping GCS, UDP packets not received

**Solutions**:
```bash
# On Windows GCS (PowerShell as Administrator):
netsh advfirewall firewall add rule name="QGC UDP" dir=in action=allow protocol=UDP localport=14550
netsh advfirewall firewall add rule name="Allow ICMPv4 In" protocol=icmpv4:8,any dir=in action=allow

# Verify Jetson IP
ip addr show

# Test UDP connectivity
nc -u <GCS_IP> 14550
```

### Python Import Errors
**Symptoms**: `ModuleNotFoundError: No module named 'pymavlink'`

**Solutions**:
```bash
# Install missing dependencies
pip3 install pymavlink rclpy geometry-msgs pyserial

# Verify installation
python3 -c "import pymavlink; print(pymavlink.__version__)"
```

## Integration with Testing Suite

These diagnostics are designed to run **before** latency testing:

```bash
# 1. Verify hardware and software setup
python3 FinalSubmission/diagnostic_tools/check_mavros_setup.py

# 2. Run latency tests (if all checks pass)
cd FinalSubmission/latency_testing/
python3 run_all_tests.py -n 100
```

The `run_all_tests.py` script includes built-in checks for MicroXRCEAgent and MAVROS processes, but these standalone diagnostics provide more detailed troubleshooting information.

## Exit Codes

All Python diagnostic scripts return standard exit codes:
- `0`: All checks passed
- `1`: One or more checks failed

Use in automation:
```bash
if python3 check_mavros_setup.py; then
    echo "Setup verified, proceeding with tests"
    python3 run_all_tests.py -n 100
else
    echo "Setup verification failed, aborting"
    exit 1
fi
```

## Requirements

### Hardware
- NVIDIA Jetson (or Ubuntu 20.04+ system)
- Pixhawk autopilot with USB connection
- (Optional) Laptop for GCS testing
- (Optional) Telemetry radios for wireless communication

### Software
- ROS 2 Humble or later
- PX4 firmware with UXRCE-DDS support
- px4_msgs ROS 2 package
- Python 3.8+
- pymavlink (for GCS testing)
- pyserial (for serial port detection)

## Additional Resources

For detailed setup instructions, refer to:
- PX4 ROS 2 User Guide: https://docs.px4.io/main/en/ros/ros2_comm.html
- Micro-XRCE-DDS-Agent: https://github.com/eProsima/Micro-XRCE-DDS-Agent
- MAVROS Documentation: https://github.com/mavlink/mavros
