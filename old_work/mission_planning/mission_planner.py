#!/usr/bin/env python3
"""
Complete Mission Planner for PX4
Built on proven ROS2 trajectory interface. Provides full Mission Planner replacement functionality.

Features:
- GPS waypoint planning
- Multiple mission types (survey, corridor, custom)
- Real-time mission execution
- Mission file management
- Live telemetry monitoring
- Safety features and abort handling
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import time
import math
import json
import signal
import sys
from dataclasses import dataclass, asdict
from typing import List, Optional, Tuple
from enum import Enum
import threading

from px4_msgs.msg import (
    VehicleCommand,
    TrajectorySetpoint,
    OffboardControlMode,
    VehicleStatus,
    VehicleLocalPosition,
    VehicleGlobalPosition
)

class MissionType(Enum):
    CUSTOM = "custom"
    TAKEOFF_LAND = "takeoff_land"
    SURVEY_GRID = "survey_grid"
    CORRIDOR = "corridor"
    ORBIT = "orbit"

class WaypointType(Enum):
    TAKEOFF = "takeoff"
    WAYPOINT = "waypoint"
    LOITER = "loiter"
    LAND = "land"
    RTL = "rtl"

@dataclass
class GPSWaypoint:
    """GPS-based waypoint with mission parameters"""
    latitude: float
    longitude: float
    altitude: float  # meters above home
    wp_type: WaypointType = WaypointType.WAYPOINT
    acceptance_radius: float = 2.0
    loiter_time: float = 0.0  # seconds
    heading: float = 0.0  # degrees
    climb_rate: float = 1.0  # m/s
    speed: float = 5.0  # m/s
    
    def to_local(self, home_lat: float, home_lon: float, home_alt: float) -> Tuple[float, float, float]:
        """Convert GPS to local NED coordinates"""
        # Simple conversion (good for small distances < 10km)
        lat_diff = math.radians(self.latitude - home_lat)
        lon_diff = math.radians(self.longitude - home_lon)
        
        # Convert to meters
        x = lat_diff * 6371000  # North
        y = lon_diff * 6371000 * math.cos(math.radians(home_lat))  # East  
        z = -(self.altitude - home_alt)  # Up (NED negative Z)
        
        return x, y, z

@dataclass 
class Mission:
    """Complete mission definition"""
    name: str
    mission_type: MissionType
    waypoints: List[GPSWaypoint]
    home_position: Optional[GPSWaypoint] = None
    max_speed: float = 10.0
    return_to_launch: bool = True
    created_time: float = 0.0
    
    def __post_init__(self):
        if self.created_time == 0.0:
            self.created_time = time.time()
    
    def get_total_distance(self) -> float:
        """Calculate rough mission distance"""
        if len(self.waypoints) < 2:
            return 0.0
        
        total = 0.0
        for i in range(1, len(self.waypoints)):
            wp1, wp2 = self.waypoints[i-1], self.waypoints[i]
            lat_diff = math.radians(wp2.latitude - wp1.latitude)
            lon_diff = math.radians(wp2.longitude - wp1.longitude)
            dist = math.sqrt(lat_diff**2 + lon_diff**2) * 6371000
            total += dist
        
        return total
    
    def to_json(self) -> str:
        """Export to JSON"""
        return json.dumps(asdict(self), indent=2, default=str)
    
    @classmethod
    def from_json(cls, json_str: str) -> 'Mission':
        """Load from JSON"""
        data = json.loads(json_str)
        
        # Convert waypoints
        waypoints = []
        for wp_data in data.get('waypoints', []):
            wp_data['wp_type'] = WaypointType(wp_data['wp_type'])
            waypoints.append(GPSWaypoint(**wp_data))
        
        # Convert home position
        home = None
        if data.get('home_position'):
            home_data = data['home_position']
            home_data['wp_type'] = WaypointType(home_data['wp_type'])
            home = GPSWaypoint(**home_data)
        
        mission = cls(
            name=data['name'],
            mission_type=MissionType(data['mission_type']),
            waypoints=waypoints,
            home_position=home,
            max_speed=data.get('max_speed', 10.0),
            return_to_launch=data.get('return_to_launch', True),
            created_time=data.get('created_time', time.time())
        )
        
        return mission

class MissionPlanner(Node):
    """Complete Mission Planning System"""
    
    def __init__(self):
        super().__init__('mission_planner')
        
        # QoS profiles
        self.cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Publishers
        self.vehicle_command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', self.cmd_qos)
        self.trajectory_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', self.cmd_qos)
        self.offboard_control_mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', self.cmd_qos)
        
        # Subscribers
        self.vehicle_status_sub = self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.status_callback, self.cmd_qos)
        self.local_position_sub = self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.position_callback, self.cmd_qos)
        self.global_position_sub = self.create_subscription(VehicleGlobalPosition, '/fmu/out/vehicle_global_position', self.global_position_callback, self.cmd_qos)
        
        # State
        self.current_mission: Optional[Mission] = None
        self.mission_active = False
        self.current_waypoint_index = 0
        self.vehicle_armed = False
        self.vehicle_position = None
        self.vehicle_global_pos = None
        self.home_position = None
        self.offboard_enabled = False
        
        # Control timer
        self.control_timer = self.create_timer(0.1, self.mission_control_loop)  # 10Hz
        self.status_timer = self.create_timer(1.0, self.status_update)  # 1Hz
        
        self.get_logger().info("🗺️  Mission Planner initialized")
        self.get_logger().info("   Ready for GPS waypoint missions")
        
    def get_px4_timestamp(self) -> int:
        return int(self.get_clock().now().nanoseconds // 1000)
    
    # === Core Communication Methods ===
    def send_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0, param3: float = 0.0):
        """Send vehicle command"""
        msg = VehicleCommand()
        msg.timestamp = self.get_px4_timestamp()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.param3 = param3
        msg.param4 = 0.0
        msg.param5 = 0.0
        msg.param6 = 0.0
        msg.param7 = 0.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)
    
    def send_offboard_control_mode(self):
        """Send offboard control mode"""
        msg = OffboardControlMode()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)
    
    def send_trajectory_setpoint(self, x: float, y: float, z: float, yaw: float = 0.0):
        """Send trajectory setpoint in NED frame"""
        msg = TrajectorySetpoint()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = float(yaw)
        msg.yawspeed = float('nan')
        self.trajectory_setpoint_pub.publish(msg)
    
    # === Callback Methods ===
    def status_callback(self, msg: VehicleStatus):
        """Handle vehicle status updates"""
        armed = (msg.arming_state == 2)
        if armed != self.vehicle_armed:
            self.vehicle_armed = armed
            status = "ARMED" if armed else "DISARMED"
            self.get_logger().info(f"🔄 Vehicle {status}")
        
        offboard = (msg.nav_state == 14)
        if offboard != self.offboard_enabled:
            self.offboard_enabled = offboard
            mode = "OFFBOARD" if offboard else f"MODE_{msg.nav_state}"
            self.get_logger().info(f"🎮 Flight mode: {mode}")
    
    def position_callback(self, msg: VehicleLocalPosition):
        """Handle local position updates"""
        self.vehicle_position = msg
    
    def global_position_callback(self, msg: VehicleGlobalPosition):
        """Handle global position updates"""
        self.vehicle_global_pos = msg
        
        # Set home position on first valid GPS fix
        if self.home_position is None and msg.lat != 0 and msg.lon != 0:
            self.home_position = (msg.lat, msg.lon, msg.alt)
            self.get_logger().info(f"🏠 Home position set: ({msg.lat:.6f}, {msg.lon:.6f}, {msg.alt:.1f})")
    
    # === Mission Control ===
    def mission_control_loop(self):
        """Main mission control loop - 10Hz"""
        if not self.mission_active or not self.current_mission:
            return
        
        # Always send offboard control mode
        self.send_offboard_control_mode()
        
        # Get current waypoint
        if self.current_waypoint_index >= len(self.current_mission.waypoints):
            self.complete_mission()
            return
        
        current_wp = self.current_mission.waypoints[self.current_waypoint_index]
        
        # Convert GPS waypoint to local coordinates
        if self.home_position:
            home_lat, home_lon, home_alt = self.home_position
            x, y, z = current_wp.to_local(home_lat, home_lon, home_alt)
            
            # Send trajectory setpoint
            yaw_rad = math.radians(current_wp.heading)
            self.send_trajectory_setpoint(x, y, z, yaw_rad)
            
            # Check if we've reached this waypoint
            if self.vehicle_position:
                dx = self.vehicle_position.x - x
                dy = self.vehicle_position.y - y
                dz = self.vehicle_position.z - z
                distance = math.sqrt(dx*dx + dy*dy + dz*dz)
                
                if distance < current_wp.acceptance_radius:
                    self.get_logger().info(f"✅ Reached waypoint {self.current_waypoint_index}: {current_wp.wp_type.value}")
                    
                    # Handle loiter time
                    if current_wp.loiter_time > 0:
                        self.get_logger().info(f"⏱️  Loitering for {current_wp.loiter_time}s")
                        time.sleep(current_wp.loiter_time)
                    
                    self.advance_waypoint()
    
    def advance_waypoint(self):
        """Move to next waypoint"""
        self.current_waypoint_index += 1
        
        if self.current_waypoint_index < len(self.current_mission.waypoints):
            next_wp = self.current_mission.waypoints[self.current_waypoint_index]
            self.get_logger().info(f"🎯 Next waypoint: {next_wp.wp_type.value} ({next_wp.latitude:.6f}, {next_wp.longitude:.6f})")
        else:
            self.complete_mission()
    
    def complete_mission(self):
        """Complete the current mission"""
        self.get_logger().info("🏁 Mission completed!")
        self.mission_active = False
        
        if self.current_mission and self.current_mission.return_to_launch:
            self.return_to_launch()
    
    def return_to_launch(self):
        """Return to launch position"""
        self.get_logger().info("🏠 Returning to launch...")
        self.send_vehicle_command(20)  # MAV_CMD_NAV_RETURN_TO_LAUNCH
    
    def status_update(self):
        """Periodic status update"""
        if self.mission_active and self.current_mission:
            progress = f"{self.current_waypoint_index + 1}/{len(self.current_mission.waypoints)}"
            
            altitude = 0.0
            if self.vehicle_position:
                altitude = -self.vehicle_position.z
            
            self.get_logger().info(f"📊 Mission: {self.current_mission.name} | Progress: {progress} | Alt: {altitude:.1f}m")
    
    # === Mission Creation Methods ===
    def create_takeoff_land_mission(self, takeoff_alt: float = 10.0) -> Mission:
        """Create simple takeoff and land mission"""
        if not self.home_position:
            raise ValueError("Home position not set - need GPS fix")
        
        home_lat, home_lon, home_alt = self.home_position
        
        waypoints = [
            GPSWaypoint(home_lat, home_lon, takeoff_alt, WaypointType.TAKEOFF),
            GPSWaypoint(home_lat, home_lon, 0, WaypointType.LAND)
        ]
        
        return Mission(
            name="Takeoff and Land",
            mission_type=MissionType.TAKEOFF_LAND,
            waypoints=waypoints,
            home_position=GPSWaypoint(home_lat, home_lon, home_alt)
        )
    
    def create_survey_grid_mission(self, north_dist: float, east_dist: float, altitude: float, spacing: float = 20.0) -> Mission:
        """Create lawn-mower survey pattern"""
        if not self.home_position:
            raise ValueError("Home position not set - need GPS fix")
        
        home_lat, home_lon, home_alt = self.home_position
        
        # Convert distances to GPS coordinates (approximate)
        lat_per_meter = 1.0 / 111320
        lon_per_meter = 1.0 / (111320 * math.cos(math.radians(home_lat)))
        
        waypoints = [
            GPSWaypoint(home_lat, home_lon, altitude, WaypointType.TAKEOFF)
        ]
        
        # Create grid pattern
        num_lines = int(east_dist / spacing) + 1
        for i in range(num_lines):
            east_offset = i * spacing
            
            if i % 2 == 0:  # Even lines: south to north
                start_lat = home_lat - (north_dist * lat_per_meter / 2)
                end_lat = home_lat + (north_dist * lat_per_meter / 2)
            else:  # Odd lines: north to south
                start_lat = home_lat + (north_dist * lat_per_meter / 2)  
                end_lat = home_lat - (north_dist * lat_per_meter / 2)
            
            lon = home_lon + (east_offset * lon_per_meter)
            
            waypoints.extend([
                GPSWaypoint(start_lat, lon, altitude),
                GPSWaypoint(end_lat, lon, altitude)
            ])
        
        # Return home and land
        waypoints.extend([
            GPSWaypoint(home_lat, home_lon, altitude),
            GPSWaypoint(home_lat, home_lon, 0, WaypointType.LAND)
        ])
        
        return Mission(
            name=f"Survey Grid {north_dist}x{east_dist}m",
            mission_type=MissionType.SURVEY_GRID,
            waypoints=waypoints,
            home_position=GPSWaypoint(home_lat, home_lon, home_alt)
        )
    
    def create_orbit_mission(self, radius: float, altitude: float, num_orbits: int = 2) -> Mission:
        """Create circular orbit mission"""
        if not self.home_position:
            raise ValueError("Home position not set - need GPS fix")
        
        home_lat, home_lon, home_alt = self.home_position
        
        # Convert radius to GPS coordinates
        lat_per_meter = 1.0 / 111320
        lon_per_meter = 1.0 / (111320 * math.cos(math.radians(home_lat)))
        
        waypoints = [
            GPSWaypoint(home_lat, home_lon, altitude, WaypointType.TAKEOFF)
        ]
        
        # Create circular waypoints
        points_per_orbit = 8
        total_points = points_per_orbit * num_orbits
        
        for i in range(total_points):
            angle = (2 * math.pi * i) / points_per_orbit
            
            lat_offset = radius * math.cos(angle) * lat_per_meter
            lon_offset = radius * math.sin(angle) * lon_per_meter
            
            waypoints.append(GPSWaypoint(
                home_lat + lat_offset,
                home_lon + lon_offset,
                altitude,
                heading=math.degrees(angle + math.pi/2)  # Tangent to circle
            ))
        
        # Return home and land
        waypoints.extend([
            GPSWaypoint(home_lat, home_lon, altitude),
            GPSWaypoint(home_lat, home_lon, 0, WaypointType.LAND)
        ])
        
        return Mission(
            name=f"Orbit {radius}m radius x{num_orbits}",
            mission_type=MissionType.ORBIT,
            waypoints=waypoints,
            home_position=GPSWaypoint(home_lat, home_lon, home_alt)
        )
    
    # === Mission Execution ===
    def execute_mission(self, mission: Mission) -> bool:
        """Execute a mission"""
        if not self.home_position:
            self.get_logger().error("❌ No home position - need GPS fix")
            return False
        
        self.current_mission = mission
        self.current_waypoint_index = 0
        
        self.get_logger().info(f"🚀 Starting mission: {mission.name}")
        self.get_logger().info(f"   Type: {mission.mission_type.value}")
        self.get_logger().info(f"   Waypoints: {len(mission.waypoints)}")
        self.get_logger().info(f"   Distance: {mission.get_total_distance():.1f}m")
        
        # Start publishing setpoints
        self.mission_active = True
        
        # Switch to offboard and arm
        time.sleep(1.0)  # Let setpoints start publishing
        self.send_vehicle_command(176, 1.0, 6.0)  # Offboard mode
        time.sleep(0.5)
        self.send_vehicle_command(400, 1.0)  # Arm
        
        return True
    
    def abort_mission(self):
        """Abort current mission"""
        if self.mission_active:
            self.get_logger().info("🛑 Mission aborted - RTL")
            self.mission_active = False
            self.return_to_launch()
    
    def pause_mission(self):
        """Pause mission execution"""
        if self.mission_active:
            self.mission_active = False
            self.get_logger().info("⏸️  Mission paused")
    
    def resume_mission(self):
        """Resume paused mission"""
        if not self.mission_active and self.current_mission:
            self.mission_active = True
            self.get_logger().info("▶️  Mission resumed")
    
    # === File Management ===
    def save_mission(self, mission: Mission, filename: str):
        """Save mission to file"""
        try:
            with open(filename, 'w') as f:
                f.write(mission.to_json())
            self.get_logger().info(f"💾 Mission saved: {filename}")
        except Exception as e:
            self.get_logger().error(f"❌ Save failed: {e}")
    
    def load_mission(self, filename: str) -> Optional[Mission]:
        """Load mission from file"""
        try:
            with open(filename, 'r') as f:
                mission = Mission.from_json(f.read())
            self.get_logger().info(f"📂 Mission loaded: {mission.name}")
            return mission
        except Exception as e:
            self.get_logger().error(f"❌ Load failed: {e}")
            return None
    
    # === Interactive Interface ===
    def interactive_mode(self):
        """Interactive mission planning interface"""
        print("\n🗺️  Mission Planner")
        print("Mission Creation:")
        print("  1 - Takeoff and Land")
        print("  2 - Survey Grid Pattern") 
        print("  3 - Circular Orbit")
        print("  4 - Load mission from file")
        print("\nMission Control:")
        print("  5 - Execute current mission")
        print("  6 - Pause mission")
        print("  7 - Resume mission") 
        print("  8 - Abort mission")
        print("\nUtilities:")
        print("  9 - Save current mission")
        print(" 10 - Show status")
        print("  q - Quit")
        
        while True:
            try:
                cmd = input("\nEnter command: ").strip()
                
                if cmd == '1':
                    alt = float(input("Takeoff altitude (m): ") or "10")
                    self.current_mission = self.create_takeoff_land_mission(alt)
                    print(f"✅ Created takeoff/land mission at {alt}m")
                
                elif cmd == '2':
                    north = float(input("North distance (m): ") or "50")
                    east = float(input("East distance (m): ") or "50") 
                    alt = float(input("Survey altitude (m): ") or "20")
                    spacing = float(input("Line spacing (m): ") or "10")
                    self.current_mission = self.create_survey_grid_mission(north, east, alt, spacing)
                    print(f"✅ Created {north}x{east}m survey at {alt}m altitude")
                
                elif cmd == '3':
                    radius = float(input("Orbit radius (m): ") or "30")
                    alt = float(input("Orbit altitude (m): ") or "15") 
                    orbits = int(input("Number of orbits: ") or "2")
                    self.current_mission = self.create_orbit_mission(radius, alt, orbits)
                    print(f"✅ Created {orbits}-orbit mission, {radius}m radius at {alt}m")
                
                elif cmd == '4':
                    filename = input("Mission filename: ")
                    self.current_mission = self.load_mission(filename)
                
                elif cmd == '5':
                    if self.current_mission:
                        self.execute_mission(self.current_mission)
                    else:
                        print("❌ No mission loaded")
                
                elif cmd == '6':
                    self.pause_mission()
                
                elif cmd == '7':
                    self.resume_mission()
                
                elif cmd == '8':
                    self.abort_mission()
                
                elif cmd == '9':
                    if self.current_mission:
                        filename = input("Save as filename: ") or f"mission_{int(time.time())}.json"
                        self.save_mission(self.current_mission, filename)
                    else:
                        print("❌ No mission to save")
                
                elif cmd == '10':
                    self.print_status()
                
                elif cmd == 'q':
                    break
                
                else:
                    print("❓ Unknown command")
            
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"❌ Error: {e}")
    
    def print_status(self):
        """Print current status"""
        print(f"\n📊 Mission Planner Status:")
        print(f"   Armed: {self.vehicle_armed}")
        print(f"   Offboard: {self.offboard_enabled}")
        print(f"   Home GPS: {'Set' if self.home_position else 'Waiting...'}")
        
        if self.vehicle_global_pos:
            print(f"   Current GPS: ({self.vehicle_global_pos.lat:.6f}, {self.vehicle_global_pos.lon:.6f})")
        
        if self.vehicle_position:
            alt = -self.vehicle_position.z
            print(f"   Altitude: {alt:.1f}m")
        
        if self.current_mission:
            print(f"   Mission: {self.current_mission.name}")
            print(f"   Type: {self.current_mission.mission_type.value}")
            print(f"   Waypoints: {len(self.current_mission.waypoints)}")
            print(f"   Active: {self.mission_active}")
            if self.mission_active:
                progress = f"{self.current_waypoint_index + 1}/{len(self.current_mission.waypoints)}"
                print(f"   Progress: {progress}")

def signal_handler(sig, frame):
    print('\nMission Planner shutting down...')
    rclpy.shutdown()
    sys.exit(0)

def main():
    signal.signal(signal.SIGINT, signal_handler)
    rclpy.init()
    
    try:
        planner = MissionPlanner()
        
        # Start ROS2 spinning in background
        ros_thread = threading.Thread(target=rclpy.spin, args=(planner,))
        ros_thread.daemon = True
        ros_thread.start()
        
        # Wait for GPS home position
        print("📡 Waiting for GPS home position...")
        while planner.home_position is None:
            time.sleep(1)
        
        print(f"✅ GPS ready: {planner.home_position}")
        
        # Run interactive interface
        planner.interactive_mode()
        
    except Exception as e:
        print(f"❌ Error: {e}")
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()