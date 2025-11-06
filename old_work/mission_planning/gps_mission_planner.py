#!/usr/bin/env python3
"""
GPS Mission Planner - GPS-based Mission Control
Low-latency ROS2 waypoint mission system for PX4 drones using GPS coordinates.
Converted from local coordinates to global GPS positioning.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
import time
import math
import signal
import sys
import threading
import json
import os
from pathlib import Path

from px4_msgs.msg import (
    VehicleCommand,
    VehicleGlobalPosition,
    OffboardControlMode
)

# Import standard ROS2 messages for service interface
from std_msgs.msg import String
from geometry_msgs.msg import Point

# Earth radius in meters
EARTH_RADIUS = 6371000.0

class GPSMissionPlanner(Node):
    def __init__(self):
        super().__init__('gps_mission_planner')

        # Use the QoS that we know works for commands
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Create callback group for concurrent callbacks
        self.callback_group = ReentrantCallbackGroup()

        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile
        )
        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile
        )

        # Subscribe to GPS position
        self.vehicle_gps_sub = self.create_subscription(
            VehicleGlobalPosition,
            '/fmu/out/vehicle_global_position',
            self.gps_callback,
            qos_profile
        )

        # External waypoint injection topic
        self.waypoint_injection_sub = self.create_subscription(
            String,
            '/mission_planner/inject_waypoint',
            self.waypoint_injection_callback,
            10,
            callback_group=self.callback_group
        )

        # Waypoint file watcher path
        self.waypoint_file_path = Path('/tmp/mission_waypoints.json')
        self.last_file_mtime = 0

        # Thread lock for waypoint list modification
        self.waypoint_lock = threading.Lock()

        self.get_logger().info("🌍 GPS Mission Planner - Global Navigation System")
        self.get_logger().info("📥 Waypoint injection interface active")

        # Current GPS position
        self.current_lat = None
        self.current_lon = None
        self.current_alt = None
        self.home_lat = None
        self.home_lon = None
        self.home_alt = None
        self.gps_initialized = False

        # Mission state
        self.mission_active = False
        self.current_waypoint = 0
        self.waypoints = []  # List of (lat, lon, alt_msl, time_seconds)
        self.mission_start_time = 0
        self.waypoint_start_time = 0

        # Distance threshold for waypoint completion (meters)
        self.waypoint_radius = 2.0

        # Control timer
        self.control_timer = self.create_timer(0.1, self.control_loop)

        # Status timer
        self.status_timer = self.create_timer(3.0, self.show_mission_progress)

        # File watcher timer for JSON waypoint injection
        self.file_watcher_timer = self.create_timer(0.5, self.check_waypoint_file)

    def gps_callback(self, msg):
        """Process GPS position updates"""
        self.current_lat = msg.lat
        self.current_lon = msg.lon
        self.current_alt = msg.alt  # MSL altitude

        # Set home position on first valid GPS lock
        if not self.gps_initialized and self.current_lat != 0.0 and self.current_lon != 0.0:
            self.home_lat = self.current_lat
            self.home_lon = self.current_lon
            self.home_alt = self.current_alt
            self.gps_initialized = True
            self.get_logger().info(f"🏠 Home position set: {self.home_lat:.7f}, {self.home_lon:.7f}, {self.home_alt:.1f}m")

    def get_px4_timestamp(self):
        return int(self.get_clock().now().nanoseconds // 1000)

    def haversine_distance(self, lat1, lon1, lat2, lon2):
        """Calculate distance between two GPS coordinates (meters)"""
        lat1_rad = math.radians(lat1)
        lat2_rad = math.radians(lat2)
        delta_lat = math.radians(lat2 - lat1)
        delta_lon = math.radians(lon2 - lon1)

        a = math.sin(delta_lat / 2) ** 2 + \
            math.cos(lat1_rad) * math.cos(lat2_rad) * math.sin(delta_lon / 2) ** 2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

        return EARTH_RADIUS * c

    def distance_to_waypoint(self, target_lat, target_lon, target_alt):
        """Calculate 3D distance to waypoint"""
        if self.current_lat is None or self.current_lon is None or self.current_alt is None:
            return float('inf')

        horizontal_dist = self.haversine_distance(
            self.current_lat, self.current_lon,
            target_lat, target_lon
        )

        vertical_dist = abs(self.current_alt - target_alt)

        return math.sqrt(horizontal_dist ** 2 + vertical_dist ** 2)

    def offset_gps_coordinate(self, lat, lon, north_m, east_m):
        """
        Offset a GPS coordinate by meters north and east.
        Returns new (lat, lon).
        """
        # Latitude offset
        lat_offset = north_m / EARTH_RADIUS
        new_lat = lat + math.degrees(lat_offset)

        # Longitude offset (accounting for latitude)
        lon_offset = east_m / (EARTH_RADIUS * math.cos(math.radians(lat)))
        new_lon = lon + math.degrees(lon_offset)

        return new_lat, new_lon

    def send_offboard_control_mode(self):
        """Send offboard control mode - for GPS waypoint navigation"""
        msg = OffboardControlMode()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = False
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)

    def send_gps_waypoint(self, lat, lon, alt_msl):
        """Send GPS waypoint using MAVLink command"""
        # MAV_CMD_DO_REPOSITION (192)
        # Param4: yaw
        # Param5: latitude
        # Param6: longitude
        # Param7: altitude (MSL)
        msg = VehicleCommand()
        msg.timestamp = self.get_px4_timestamp()
        msg.command = 192  # MAV_CMD_DO_REPOSITION
        msg.param1 = -1.0  # Ground speed (-1 = no change)
        msg.param2 = 1.0   # Bitmask (1 = position command)
        msg.param3 = 0.0   # Reserved
        msg.param4 = float('nan')  # Yaw (NaN = no change)
        msg.param5 = lat
        msg.param6 = lon
        msg.param7 = alt_msl
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def send_vehicle_command(self, command, param1=0.0, param2=0.0, param5=0.0, param6=0.0, param7=0.0):
        """Send vehicle command"""
        msg = VehicleCommand()
        msg.timestamp = self.get_px4_timestamp()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.param3 = 0.0
        msg.param4 = 0.0
        msg.param5 = param5
        msg.param6 = param6
        msg.param7 = param7
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def control_loop(self):
        """Main control loop - sends GPS waypoints and manages mission"""
        if self.mission_active and self.waypoints and self.gps_initialized:
            self.send_offboard_control_mode()

            if self.current_waypoint < len(self.waypoints):
                target_wp = self.waypoints[self.current_waypoint]
                target_lat, target_lon, target_alt, expected_time = target_wp

                # Send GPS waypoint command
                self.send_gps_waypoint(target_lat, target_lon, target_alt)

                # Check if we've reached the waypoint (distance-based)
                distance = self.distance_to_waypoint(target_lat, target_lon, target_alt)
                time_at_waypoint = time.time() - self.waypoint_start_time

                # Advance if within radius OR time expired
                if distance <= self.waypoint_radius or time_at_waypoint >= expected_time:
                    self.advance_waypoint()

    def advance_waypoint(self):
        """Move to next waypoint"""
        elapsed = time.time() - self.mission_start_time
        self.get_logger().info(f"✅ Completed waypoint {self.current_waypoint} (T+{elapsed:.1f}s)")

        self.current_waypoint += 1
        self.waypoint_start_time = time.time()

        if self.current_waypoint >= len(self.waypoints):
            total_time = time.time() - self.mission_start_time
            self.get_logger().info(f"🏁 MISSION COMPLETED! Total time: {total_time:.1f}s")
            self.mission_active = False

            # Auto-land after completion
            time.sleep(2.0)
            self.send_vehicle_command(21)  # MAV_CMD_NAV_LAND
        else:
            next_wp = self.waypoints[self.current_waypoint]
            self.get_logger().info(
                f"🎯 Moving to waypoint {self.current_waypoint}: "
                f"({next_wp[0]:.7f}, {next_wp[1]:.7f}, {next_wp[2]:.1f}m MSL)"
            )

    def show_mission_progress(self):
        """Show mission progress"""
        if self.mission_active and self.waypoints:
            elapsed = time.time() - self.mission_start_time
            wp_elapsed = time.time() - self.waypoint_start_time

            current_wp = self.waypoints[self.current_waypoint]
            target_lat, target_lon, target_alt, expected_time = current_wp

            distance = self.distance_to_waypoint(target_lat, target_lon, target_alt)
            progress_pct = min(100, (wp_elapsed / expected_time) * 100)

            print(f"\n📊 Mission Progress (T+{elapsed:.1f}s)")
            print(f"   Waypoint: {self.current_waypoint + 1}/{len(self.waypoints)}")
            print(f"   Target: ({target_lat:.7f}, {target_lon:.7f}, {target_alt:.1f}m MSL)")
            if self.current_lat is not None:
                print(f"   Current: ({self.current_lat:.7f}, {self.current_lon:.7f}, {self.current_alt:.1f}m MSL)")
                print(f"   Distance: {distance:.1f}m")
            print(f"   Progress: {progress_pct:5.1f}% ({wp_elapsed:.1f}s/{expected_time:.1f}s)")
            print(f"   Status: {'🚁 Flying mission' if self.mission_active else '🏁 Complete'}")

    # ==================== WAYPOINT INJECTION INTERFACE ====================

    def inject_waypoint(self, lat, lon, alt_msl, time_s=10.0, position='end'):
        """
        Inject a single waypoint into the mission.

        Args:
            lat: Latitude in degrees
            lon: Longitude in degrees
            alt_msl: Altitude MSL in meters
            time_s: Expected time to reach waypoint (seconds)
            position: Where to insert ('end', 'next', or integer index)

        Returns:
            bool: True if successful, False otherwise
        """
        with self.waypoint_lock:
            new_waypoint = (float(lat), float(lon), float(alt_msl), float(time_s))

            try:
                if position == 'end':
                    # Add to end of mission
                    self.waypoints.append(new_waypoint)
                    insert_idx = len(self.waypoints) - 1
                elif position == 'next':
                    # Insert after current waypoint
                    if self.mission_active:
                        insert_idx = self.current_waypoint + 1
                        self.waypoints.insert(insert_idx, new_waypoint)
                    else:
                        # If not active, add to beginning
                        self.waypoints.insert(0, new_waypoint)
                        insert_idx = 0
                elif isinstance(position, int):
                    # Insert at specific index
                    insert_idx = max(0, min(position, len(self.waypoints)))
                    self.waypoints.insert(insert_idx, new_waypoint)
                else:
                    self.get_logger().error(f"Invalid position: {position}")
                    return False

                self.get_logger().info(
                    f"📥 Waypoint injected at index {insert_idx}: "
                    f"({lat:.7f}, {lon:.7f}, {alt_msl:.1f}m MSL, {time_s:.1f}s)"
                )
                return True

            except Exception as e:
                self.get_logger().error(f"Failed to inject waypoint: {e}")
                return False

    def inject_waypoint_offset(self, north_m, east_m, alt_agl, time_s=10.0, position='end'):
        """
        Inject a waypoint using offset from home position.

        Args:
            north_m: Meters north of home
            east_m: Meters east of home
            alt_agl: Altitude above ground level (meters)
            time_s: Expected time to reach waypoint (seconds)
            position: Where to insert ('end', 'next', or integer index)

        Returns:
            bool: True if successful, False otherwise
        """
        if not self.gps_initialized:
            self.get_logger().error("❌ Cannot inject waypoint - GPS not initialized")
            return False

        # Convert offset to GPS coordinates
        lat, lon = self.offset_gps_coordinate(self.home_lat, self.home_lon, north_m, east_m)
        alt_msl = self.home_alt + alt_agl

        return self.inject_waypoint(lat, lon, alt_msl, time_s, position)

    def inject_waypoints_batch(self, waypoints_list, position='end'):
        """
        Inject multiple waypoints at once.

        Args:
            waypoints_list: List of tuples (lat, lon, alt_msl, time_s)
            position: Where to insert ('end', 'next', or integer index)

        Returns:
            int: Number of waypoints successfully injected
        """
        count = 0
        with self.waypoint_lock:
            for wp in waypoints_list:
                try:
                    lat, lon, alt_msl = wp[0], wp[1], wp[2]
                    time_s = wp[3] if len(wp) > 3 else 10.0

                    if self.inject_waypoint(lat, lon, alt_msl, time_s, position):
                        count += 1
                        # Adjust position for sequential insertion
                        if isinstance(position, int):
                            position += 1
                except Exception as e:
                    self.get_logger().error(f"Failed to inject waypoint {wp}: {e}")

        self.get_logger().info(f"📥 Batch injection complete: {count}/{len(waypoints_list)} waypoints added")
        return count

    def waypoint_injection_callback(self, msg):
        """
        ROS2 topic callback for waypoint injection.

        Expected JSON format:
        {
            "type": "single" | "batch" | "offset",
            "position": "end" | "next" | <index>,
            "waypoint": {"lat": 0.0, "lon": 0.0, "alt": 0.0, "time": 10.0},
            "waypoints": [{"lat": 0.0, "lon": 0.0, "alt": 0.0, "time": 10.0}, ...],
            "offset": {"north": 0.0, "east": 0.0, "alt_agl": 0.0, "time": 10.0}
        }
        """
        try:
            data = json.loads(msg.data)
            injection_type = data.get('type', 'single')
            position = data.get('position', 'end')

            if injection_type == 'single':
                wp = data.get('waypoint', {})
                self.inject_waypoint(
                    wp.get('lat'), wp.get('lon'), wp.get('alt'),
                    wp.get('time', 10.0), position
                )

            elif injection_type == 'batch':
                waypoints = data.get('waypoints', [])
                wp_tuples = [
                    (w['lat'], w['lon'], w['alt'], w.get('time', 10.0))
                    for w in waypoints
                ]
                self.inject_waypoints_batch(wp_tuples, position)

            elif injection_type == 'offset':
                offset = data.get('offset', {})
                self.inject_waypoint_offset(
                    offset.get('north', 0.0), offset.get('east', 0.0),
                    offset.get('alt_agl', 0.0), offset.get('time', 10.0), position
                )

            else:
                self.get_logger().error(f"Unknown injection type: {injection_type}")

        except Exception as e:
            self.get_logger().error(f"Waypoint injection callback error: {e}")

    def check_waypoint_file(self):
        """
        Monitor JSON file for waypoint injection.
        File format: same as ROS2 topic message
        """
        try:
            if not self.waypoint_file_path.exists():
                return

            current_mtime = self.waypoint_file_path.stat().st_mtime

            if current_mtime > self.last_file_mtime:
                self.last_file_mtime = current_mtime

                with open(self.waypoint_file_path, 'r') as f:
                    data = json.load(f)

                # Process the file like a topic message
                msg = String()
                msg.data = json.dumps(data)
                self.waypoint_injection_callback(msg)

                self.get_logger().info(f"📂 Processed waypoints from file: {self.waypoint_file_path}")

        except Exception as e:
            self.get_logger().error(f"File watcher error: {e}")

    def clear_waypoints(self):
        """Clear all waypoints from mission"""
        with self.waypoint_lock:
            self.waypoints.clear()
            self.get_logger().info("🗑️  All waypoints cleared")

    def remove_waypoint(self, index):
        """Remove waypoint at specific index"""
        with self.waypoint_lock:
            if 0 <= index < len(self.waypoints):
                removed = self.waypoints.pop(index)
                self.get_logger().info(f"🗑️  Removed waypoint {index}: {removed}")
                return True
            else:
                self.get_logger().error(f"Invalid waypoint index: {index}")
                return False

    def get_waypoints(self):
        """Get current waypoint list (thread-safe)"""
        with self.waypoint_lock:
            return self.waypoints.copy()

    # ==================== END WAYPOINT INJECTION INTERFACE ====================

    def create_square_mission(self, side_length=100, altitude_agl=50):
        """Create square pattern mission using GPS coordinates"""
        if not self.gps_initialized:
            self.get_logger().error("❌ GPS not initialized - cannot create mission")
            return

        # Convert AGL to MSL
        altitude_msl = self.home_alt + altitude_agl

        # Create square waypoints relative to home
        local_waypoints = [
            (0, 0, self.home_alt + 10, 8.0),              # Takeoff
            (side_length, 0, altitude_msl, 15.0),         # North
            (side_length, side_length, altitude_msl, 15.0),  # East
            (0, side_length, altitude_msl, 15.0),         # South
            (0, 0, altitude_msl, 15.0),                   # Return
            (0, 0, self.home_alt + 2, 8.0),               # Descend
        ]

        # Convert to GPS coordinates
        self.waypoints = []
        for north_m, east_m, alt_msl, time_s in local_waypoints:
            lat, lon = self.offset_gps_coordinate(self.home_lat, self.home_lon, north_m, east_m)
            self.waypoints.append((lat, lon, alt_msl, time_s))

        total_time = sum(wp[3] for wp in self.waypoints)
        total_distance = side_length * 4

        self.get_logger().info(f"🗺️  GPS Square Mission Created:")
        self.get_logger().info(f"   Pattern: {side_length}x{side_length}m square at {altitude_agl}m AGL")
        self.get_logger().info(f"   Waypoints: {len(self.waypoints)}")
        self.get_logger().info(f"   Distance: {total_distance:.1f}m")
        self.get_logger().info(f"   Estimated time: {total_time:.0f}s")
        self.get_logger().info(f"   Home: ({self.home_lat:.7f}, {self.home_lon:.7f}, {self.home_alt:.1f}m MSL)")

        print("\n📋 GPS Mission Plan:")
        for i, wp in enumerate(self.waypoints):
            print(f"   WP{i}: ({wp[0]:.7f}, {wp[1]:.7f}, {wp[2]:.1f}m MSL) - {wp[3]:.0f}s")

    def create_survey_mission(self, width=200, height=150, altitude_agl=40, spacing=30):
        """Create survey grid pattern using GPS coordinates"""
        if not self.gps_initialized:
            self.get_logger().error("❌ GPS not initialized - cannot create mission")
            return

        altitude_msl = self.home_alt + altitude_agl

        local_waypoints = [(0, 0, self.home_alt + 10, 8.0)]  # Takeoff

        # Create lawnmower pattern
        num_lines = int(height / spacing) + 1
        for i in range(num_lines):
            y_offset = i * spacing
            if i % 2 == 0:
                # Left to right
                local_waypoints.append((0, y_offset, altitude_msl, 8.0))
                local_waypoints.append((width, y_offset, altitude_msl, 20.0))
            else:
                # Right to left
                local_waypoints.append((width, y_offset, altitude_msl, 8.0))
                local_waypoints.append((0, y_offset, altitude_msl, 20.0))

        # Return home and land
        local_waypoints.append((0, 0, altitude_msl, 20.0))
        local_waypoints.append((0, 0, self.home_alt + 2, 8.0))

        # Convert to GPS
        self.waypoints = []
        for north_m, east_m, alt_msl, time_s in local_waypoints:
            lat, lon = self.offset_gps_coordinate(self.home_lat, self.home_lon, north_m, east_m)
            self.waypoints.append((lat, lon, alt_msl, time_s))

        total_time = sum(wp[3] for wp in self.waypoints)
        self.get_logger().info(f"🗺️  GPS Survey Mission: {width}x{height}m grid, {total_time:.0f}s duration")

        print("\n📋 GPS Survey Mission Plan:")
        for i, wp in enumerate(self.waypoints):
            print(f"   WP{i}: ({wp[0]:.7f}, {wp[1]:.7f}, {wp[2]:.1f}m MSL) - {wp[3]:.0f}s")

    def create_orbit_mission(self, radius=150, altitude_agl=60, num_points=12):
        """Create circular orbit mission using GPS coordinates"""
        if not self.gps_initialized:
            self.get_logger().error("❌ GPS not initialized - cannot create mission")
            return

        altitude_msl = self.home_alt + altitude_agl

        local_waypoints = [(0, 0, self.home_alt + 10, 8.0)]  # Takeoff

        # Create circle
        for i in range(num_points + 1):
            angle = (2 * math.pi * i) / num_points
            north_m = radius * math.cos(angle)
            east_m = radius * math.sin(angle)
            local_waypoints.append((north_m, east_m, altitude_msl, 10.0))

        # Return and land
        local_waypoints.append((0, 0, altitude_msl, 15.0))
        local_waypoints.append((0, 0, self.home_alt + 2, 8.0))

        # Convert to GPS
        self.waypoints = []
        for north_m, east_m, alt_msl, time_s in local_waypoints:
            lat, lon = self.offset_gps_coordinate(self.home_lat, self.home_lon, north_m, east_m)
            self.waypoints.append((lat, lon, alt_msl, time_s))

        self.get_logger().info(f"🗺️  GPS Orbit Mission: {radius}m radius, {len(self.waypoints)} points")

        print("\n📋 GPS Orbit Mission Plan:")
        for i, wp in enumerate(self.waypoints):
            print(f"   WP{i}: ({wp[0]:.7f}, {wp[1]:.7f}, {wp[2]:.1f}m MSL) - {wp[3]:.0f}s")

    def start_mission(self):
        """Start the GPS mission"""
        if not self.gps_initialized:
            self.get_logger().error("❌ Cannot start mission - GPS not initialized")
            print("⚠️  Waiting for GPS lock... Make sure vehicle has GPS signal")
            return

        if not self.waypoints:
            self.get_logger().error("❌ No waypoints loaded - create a mission first")
            return

        self.get_logger().info("🚀 Starting GPS mission...")
        self.current_waypoint = 0
        self.mission_active = True
        self.mission_start_time = time.time()
        self.waypoint_start_time = time.time()

        print("\n🌍 GPS Mission Active!")
        print("   ✅ Global navigation using GPS coordinates")
        print("   ✅ Real-time position tracking")
        print("   ✅ Autonomous waypoint navigation")
        print("   ✅ Distance-based waypoint advancement")
        print("\n   Watch for flight confirmation...")

        # Start offboard mode and arm
        time.sleep(1.0)
        self.send_vehicle_command(176, 1.0, 6.0)  # Offboard mode
        time.sleep(0.5)
        self.send_vehicle_command(400, 1.0)  # Arm

    def stop_mission(self):
        """Stop mission and land"""
        self.mission_active = False
        self.send_vehicle_command(21)  # MAV_CMD_NAV_LAND
        self.get_logger().info("🛑 Mission stopped - landing")

def signal_handler(sig, frame):
    print('\n🌍 GPS Mission Planner shutting down...')
    rclpy.shutdown()
    sys.exit(0)

def main():
    signal.signal(signal.SIGINT, signal_handler)
    rclpy.init()

    try:
        planner = GPSMissionPlanner()

        # Start ROS2
        ros_thread = threading.Thread(target=rclpy.spin, args=(planner,))
        ros_thread.daemon = True
        ros_thread.start()

        print("🌍 GPS Mission Planner - Global Navigation System")
        print("=" * 60)
        print("✅ GPS-based waypoint navigation")
        print("✅ Global coordinate system (latitude/longitude)")
        print("✅ Distance-based waypoint completion")
        print("✅ MSL altitude control")
        print("=" * 60)

        # Wait for GPS initialization
        print("\n⏳ Waiting for GPS lock...")
        while not planner.gps_initialized:
            time.sleep(1)

        print(f"✅ GPS initialized! Home: ({planner.home_lat:.7f}, {planner.home_lon:.7f}, {planner.home_alt:.1f}m)")

        print("\nMission Types:")
        print("  1 - Square pattern (100x100m at 50m altitude)")
        print("  2 - Survey grid (200x150m at 40m altitude)")
        print("  3 - Circular orbit (150m radius at 60m altitude)")
        print("  4 - Start mission")
        print("  5 - Stop mission")
        print("  q - Quit")

        while True:
            try:
                cmd = input("\nCommand: ").strip()

                if cmd == '1':
                    planner.create_square_mission(100, 50)
                    print("✅ GPS square pattern ready")
                elif cmd == '2':
                    planner.create_survey_mission(200, 150, 40, 30)
                    print("✅ GPS survey grid ready")
                elif cmd == '3':
                    planner.create_orbit_mission(150, 60, 12)
                    print("✅ GPS circular orbit ready")
                elif cmd == '4':
                    planner.start_mission()
                elif cmd == '5':
                    planner.stop_mission()
                elif cmd == 'q':
                    break
                else:
                    print("❓ Unknown command")

            except KeyboardInterrupt:
                break

    except Exception as e:
        print(f"❌ Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()
