#!/bin/bash
# Script to check available MAVROS topics on Jetson
# Run this on the Jetson to see what topics are available

echo "=== MAVROS Command-related Topics ==="
ros2 topic list | grep -i command

echo ""
echo "=== MAVROS State-related Topics ==="
ros2 topic list | grep -i state

echo ""
echo "=== All MAVROS Topics ==="
ros2 topic list | grep mavros

echo ""
echo "=== Check for CommandAck message type ==="
ros2 interface list | grep -i commandack

echo ""
echo "=== MAVROS message types ==="
ros2 interface list | grep mavros_msgs
