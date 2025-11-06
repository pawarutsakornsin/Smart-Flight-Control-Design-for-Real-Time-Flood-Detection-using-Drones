#!/bin/bash
# Diagnostic script for MAVROS connection to Pixhawk

echo "=========================================="
echo "MAVROS Connection Diagnostic Tool"
echo "=========================================="
echo ""

echo "1. Checking serial device..."
if [ -e /dev/ttyACM0 ]; then
    echo "   ✓ /dev/ttyACM0 exists"
    ls -la /dev/ttyACM0
else
    echo "   ✗ /dev/ttyACM0 NOT found"
    echo "   Available serial devices:"
    ls -la /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "   No serial devices found"
    exit 1
fi

echo ""
echo "2. Checking user permissions..."
if groups | grep -q dialout; then
    echo "   ✓ User is in dialout group"
else
    echo "   ✗ User NOT in dialout group"
    echo "   Run: sudo usermod -a -G dialout $USER"
    echo "   Then log out and back in"
fi

echo ""
echo "3. Checking for MAVLink traffic on serial port..."
echo "   Reading /dev/ttyACM0 for 5 seconds..."
echo "   (You should see binary data if Pixhawk is transmitting)"
timeout 5s cat /dev/ttyACM0 | xxd | head -20 || echo "   No data received"

echo ""
echo "4. Checking MAVROS process..."
if pgrep -f mavros_node > /dev/null; then
    echo "   ✓ MAVROS is running"
    echo "   Process info:"
    ps aux | grep mavros_node | grep -v grep
else
    echo "   ✗ MAVROS is NOT running"
fi

echo ""
echo "5. Checking MAVROS connection status..."
echo "   /mavros/state:"
timeout 2s ros2 topic echo /mavros/state --once 2>/dev/null || echo "   Topic not available"

echo ""
echo "=========================================="
echo "Diagnostic complete"
echo "=========================================="
echo ""
echo "Common issues:"
echo "- Pixhawk not powered on or not fully booted"
echo "- Wrong baud rate (try 57600 or 921600 if 115200 fails)"
echo "- Pixhawk USB port not configured for MAVLink"
echo "- Cable issue or wrong USB port on Pixhawk"
echo ""
echo "Try these steps:"
echo "1. Unplug and replug the Pixhawk USB cable"
echo "2. Wait 10 seconds for Pixhawk to fully boot"
echo "3. Check Pixhawk has power (LEDs should be on)"
echo "4. Restart MAVROS with: pkill mavros_node && ros2 launch mavros px4.launch fcu_url:=serial:///dev/ttyACM0:115200"
