#!/bin/bash
# MAVProxy Startup Script for Control Integration
# Starts MAVProxy with appropriate forwarding for drone control testing

set -e

# Configuration
PX4_TCP_PORT="14550"           # PX4 MAVLink TCP port
MAVPROXY_UDP_OUT1="14550"     # Primary output for control script
MAVPROXY_UDP_OUT2="14551"     # Secondary output for GCS
MAVPROXY_UDP_OUT3="14552"     # Tertiary output for additional tools

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

echo -e "${GREEN}🚀 Starting MAVProxy for Control Integration${NC}"
echo "=================================================="

# Check if MAVProxy is installed
if ! command -v mavproxy.py &> /dev/null; then
    echo -e "${RED}❌ MAVProxy not found. Installing...${NC}"
    pip3 install MAVProxy
fi

# Check if PX4 is running on expected port
echo -e "${YELLOW}🔍 Checking PX4 connection on port ${PX4_TCP_PORT}...${NC}"
if ! nc -z 127.0.0.1 ${PX4_TCP_PORT} 2>/dev/null; then
    echo -e "${RED}❌ PX4 not responding on port ${PX4_TCP_PORT}${NC}"
    echo "Please start PX4 SITL first:"
    echo "  cd src/PX4-Autopilot"
    echo "  make px4_sitl gazebo-classic"
    exit 1
fi
echo -e "${GREEN}✅ PX4 connection confirmed${NC}"

# Create logs directory
mkdir -p mavproxy_logs

# Generate timestamp for log files
TIMESTAMP=$(date +"%Y%m%d_%H%M%S")

echo -e "${YELLOW}🎯 Starting MAVProxy with forwarding configuration:${NC}"
echo "  Input:  tcp:127.0.0.1:${PX4_TCP_PORT} (PX4)"
echo "  Output: udp:127.0.0.1:${MAVPROXY_UDP_OUT1} (Control Script)"
echo "  Output: udp:127.0.0.1:${MAVPROXY_UDP_OUT2} (GCS)"
echo "  Output: udp:127.0.0.1:${MAVPROXY_UDP_OUT3} (Tools)"
echo ""

# Start MAVProxy with comprehensive configuration
mavproxy.py \
    --master=tcp:127.0.0.1:${PX4_TCP_PORT} \
    --out=udp:127.0.0.1:${MAVPROXY_UDP_OUT1} \
    --out=udp:127.0.0.1:${MAVPROXY_UDP_OUT2} \
    --out=udp:127.0.0.1:${MAVPROXY_UDP_OUT3} \
    --console \
    --map \
    --aircraft=TEEP_Test \
    --logfile=mavproxy_logs/mavproxy_${TIMESTAMP}.log \
    --load-module="console,mode,param,relay,tuneopt,arm,gps,fence,rally,calibration,auxopt,signing,terrain,adsb,link" \
    --source-system=250 \
    --target-system=1 \
    --target-component=1 \
    --daemon