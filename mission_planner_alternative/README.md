# GPS Mission Planner

Low-latency autonomous waypoint navigation system for PX4 drones using GPS coordinates and ROS 2 trajectory setpoints.

## Overview

An alternative to ground control mission planning software, designed for programmatic mission control with minimal latency. Uses PX4's offboard mode with direct trajectory setpoint injection via Micro-XRCE-DDS.

**Key Features**:
- GPS-based waypoint navigation (latitude/longitude/altitude MSL)
- Real-time waypoint injection during active missions
- Distance-based waypoint completion (2m threshold)
- Automatic conversion from GPS to local NED coordinates
- File-based and ROS 2 topic-based waypoint interfaces

## Architecture

```
Mission File (GPS coords)
       ↓
GPS Mission Planner
       ↓
[GPS → Local NED Conversion]
       ↓
TrajectorySetpoint (PX4 Offboard Mode)
       ↓
Micro-XRCE-DDS Agent
       ↓
PX4 Autopilot
```

## Components

### `gps_mission_planner.py`
Main mission planner node with full GPS navigation capabilities.

**Subscribed Topics**:
- `/fmu/out/vehicle_global_position` - GPS position feedback
- `/fmu/out/vehicle_local_position` - Local NED position
- `/mission_planner/inject_waypoint` - Dynamic waypoint injection

**Published Topics**:
- `/fmu/in/trajectory_setpoint` - Position commands (NED frame)
- `/fmu/in/offboard_control_mode` - Offboard mode configuration
- `/fmu/in/vehicle_command` - ARM/DISARM/LAND commands

### `test_waypoint_injection.py`
Testing utility and example for dynamic waypoint injection during flight.

**Features**:
- Automated test sequence (4 waypoint injections)
- Interactive manual injection mode
- Offset-based waypoints (relative to current position)
- Absolute GPS coordinate injection

### `my_mission.txt`
Example mission file format.

## Quick Start

### Prerequisites
```bash
# ROS 2 environment
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash

# Start Micro-XRCE-DDS Agent
MicroXRCEAgent udp4 --port 8888 # (for local SITL)

# Verify PX4 topics
ros2 topic list | grep fmu
```

### Running a Mission

**1. Start the mission planner**:
```bash
python3 gps_mission_planner.py
```

**2. Wait for GPS lock**:
```
Waiting for GPS lock...
🏠 Home position set: 47.6414680, -122.1401650, 150.0m
✓ Local position will be calculated from GPS
```

**3. Create or load a mission**:
```
Command: 1    # Square pattern
Command: 2    # Survey grid
Command: 3    # Circular orbit
Command: 4    # Load from file
```

**4. Start the mission**:
```
Command: 5

Preparing mission...
   GPS waypoints converted to local NED setpoints
   Trajectory setpoint control (offboard mode)
   Streaming setpoints before offboard mode...
   Entering offboard mode...
   Arming...

✓ Mission Active!
```

## Mission File Format

Plain text files with one waypoint per line:

```
# Comments start with #
# Format: latitude longitude altitude_msl

# Example mission (Zurich coordinates)
47.3977509 8.5456073 538.0
47.3986502 8.5456073 538.0
47.3986502 8.5469359 538.0
47.3977509 8.5469359 538.0
47.3977509 8.5456073 490.0
```

**Loading**:
```bash
# From planner menu
Command: 4
Enter mission file path: missions/my_mission.txt
```

**Output**:
```
Mission Loaded from missions/my_mission.txt:
   WP0: (47.3977509, 8.5456073, 538.0m MSL)
   WP1: (47.3986502, 8.5456073, 538.0m MSL)
   WP2: (47.3986502, 8.5469359, 538.0m MSL)
   WP3: (47.3977509, 8.5469359, 538.0m MSL)
   WP4: (47.3977509, 8.5456073, 490.0m MSL)
   Total waypoints: 5
```

## Dynamic Waypoint Injection

### ROS 2 Topic Interface

**Inject single waypoint**:
```bash
ros2 topic pub --once /mission_planner/inject_waypoint std_msgs/msg/String \
  '{"data": "{\"type\": \"single\", \"position\": \"next\", \"waypoint\": {\"lat\": 47.641, \"lon\": -122.140, \"alt\": 150.0}}"}'
```

**Inject at end of mission**:
```json
{
  "type": "single",
  "position": "end",
  "waypoint": {"lat": 47.641500, "lon": -122.140500, "alt": 155.0}
}
```

**Batch injection**:
```json
{
  "type": "batch",
  "position": "end",
  "waypoints": [
    {"lat": 47.641, "lon": -122.140, "alt": 150.0},
    {"lat": 47.642, "lon": -122.141, "alt": 155.0},
    {"lat": 47.643, "lon": -122.142, "alt": 160.0}
  ]
}
```

**Offset-based injection** (relative to home):
```json
{
  "type": "offset",
  "position": "next",
  "offset": {"north": 50.0, "east": 30.0, "alt_agl": 10.0}
}
```

### File-Based Injection

Write JSON to `/tmp/mission_waypoints.json` (monitored automatically):
```json
{
  "type": "single",
  "position": "next",
  "waypoint": {"lat": 47.641468, "lon": -122.140165, "alt": 150.0}
}
```

The planner detects file modifications and injects waypoints automatically.

### Testing Injection

**Automated test**:
```bash
# In separate terminal while mission is running
python3 test_waypoint_injection.py

# Select option 1 for automated sequence
```

**Interactive mode**:
```bash
python3 test_waypoint_injection.py

# Select option 2
# Follow prompts to inject custom waypoints
```

## Pre-Programmed Missions

### Square Pattern
```python
planner.create_square_mission(side_length=100, altitude_agl=50)
```
Creates a 100x100m square at 50m altitude (AGL).

### Survey Grid
```python
planner.create_survey_mission(width=200, height=150, altitude_agl=40, spacing=30)
```
Lawnmower pattern for area coverage.

### Circular Orbit
```python
planner.create_orbit_mission(radius=150, altitude_agl=60, num_points=12)
```
Circular flight path with 12 waypoints.

## Configuration

### Waypoint Completion Threshold
```python
# In gps_mission_planner.py (line 117)
self.waypoint_radius = 2.0  # meters
```
Increase for faster waypoint advancement, decrease for precision.

### Control Loop Rate
```python
# Line 120
self.control_timer = self.create_timer(0.1, self.control_loop)  # 10 Hz
```

### Status Display Interval
```python
# Line 123
self.status_timer = self.create_timer(3.0, self.show_mission_progress)  # Every 3s
```

## Mission Progress Monitoring

Real-time status updates during flight:
```
Mission Progress (T+23.5s)
   Waypoint: 2/5
   Target GPS: (47.3986502, 8.5456073, 538.0m MSL)
   Target NED: (100.2, 0.0, -48.5m)
   Current GPS: (47.3980123, 8.5456073, 510.0m MSL)
   Current NED: (70.5, 0.0, -20.0m)
   Distance: 32.1m (threshold: 2.0m)
   Control: Trajectory Setpoints (Offboard Mode)
   Status: Flying mission
```

## Safety Features

1. **Pre-flight GPS lock requirement**: Won't start without valid GPS
2. **Automatic landing**: Triggers after mission completion
3. **Manual abort**: Press `Command: 6` to land immediately
4. **Coordinate validation**: Rejects invalid latitude/longitude
5. **Thread-safe waypoint injection**: Protected with locks

## Programmatic API

### Python Interface

```python
import rclpy
from gps_mission_planner import GPSMissionPlanner

rclpy.init()
planner = GPSMissionPlanner()

# Wait for GPS
while not planner.gps_initialized:
    rclpy.spin_once(planner)

# Load mission from file
planner.load_mission_from_file('missions/flight_plan.txt')

# Or create programmatically
planner.inject_waypoint(lat=47.641, lon=-122.140, alt=150.0, position='end')

# Start mission
planner.start_mission()

# Keep node alive
rclpy.spin(planner)
```

## Coordinate System Reference

- **GPS Input**: WGS84 (latitude/longitude/altitude MSL)
- **Internal Processing**: Local NED (North-East-Down) from home position
- **PX4 Control**: Trajectory setpoints in local NED frame

**Conversion**:
```
North (m) = Δlat × Earth_radius × π/180
East (m) = Δlon × Earth_radius × cos(home_lat) × π/180
Down (m) = -(target_alt_msl - home_alt_msl)
```

## Troubleshooting

### GPS Not Initializing
- Ensure Pixhawk has GPS module connected
- Wait for sufficient satellite lock (outdoor environment)
- Check PX4 MAVLink console: `listener sensor_gps`

### Mission Not Starting
```
Cannot start mission - Local position not initialized
```
**Solution**: Ensure `/fmu/out/vehicle_local_position` topic is publishing
```bash
ros2 topic echo /fmu/out/vehicle_local_position --once
```

### Waypoint Not Advancing
- Check distance threshold (increase if needed)
- Verify trajectory setpoints are being sent (10 Hz)
- Confirm offboard mode is active in PX4

### Injection Not Working
```bash
# Verify topic is active
ros2 topic info /mission_planner/inject_waypoint

# Test with manual publish
ros2 topic pub /mission_planner/inject_waypoint std_msgs/msg/String \
  '{"data": "{\"type\": \"single\", \"position\": \"end\", \"waypoint\": {\"lat\": 47.641, \"lon\": -122.140, \"alt\": 150.0}}"}'
```

## Performance Characteristics

- **Waypoint update rate**: 10 Hz (100ms control loop)
- **GPS position update rate**: ~5 Hz (PX4 dependent)
- **Waypoint completion latency**: 100-300ms (after entering threshold)
- **Injection latency**: <50ms (ROS 2 topic)

## Dependencies

```bash
pip3 install rclpy geometry-msgs
```

**ROS 2 Packages**:
- `px4_msgs` (PX4 message definitions)
- `std_msgs` (String messages for injection interface)
