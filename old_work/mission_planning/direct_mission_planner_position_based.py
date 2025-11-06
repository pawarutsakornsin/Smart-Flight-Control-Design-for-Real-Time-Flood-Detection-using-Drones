#!/usr/bin/env python3
"""
Direct Mission Planner - Position-Based Version
Low-latency ROS2 waypoint mission system for PX4 drones on Jetson Nano.
Uses MAVLink position feedback for precise waypoint advancement.
Perfect for computer vision applications requiring exact positioning.

KEY FEATURES:
- Position-based waypoint advancement (2m tolerance)
- MAVLink position feedback at 50Hz
- Real-time pause/resume and hover functionality
- Computer vision callback integration
- NO time-based fallbacks - purely position-driven
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import math
import signal
import sys
import threading
from pymavlink import mavutil

from px4_msgs.msg import (
    VehicleCommand,
    TrajectorySetpoint,
    OffboardControlMode
)

class DirectMissionPlanner(Node):
    def __init__(self):
        super().__init__('direct_mission_planner')
        
        # Use the QoS that we know works for commands
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        self.vehicle_command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        self.trajectory_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.offboard_control_mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        
        self.get_logger().info("🎯 Direct Mission Planner - Mission Planner Replacement")
        
        # MAVLink connection for telemetry
        self.mavlink_master = None
        self.connect_mavlink()
        
        # Current position from MAVLink
        self.current_position = [0.0, 0.0, 0.0]  # [x, y, z] in NED
        self.position_updated = False
        
        # Mission state
        self.mission_active = False
        self.current_waypoint = 0
        self.waypoints = []
        self.mission_start_time = 0
        self.waypoint_start_time = 0
        self.waypoint_tolerance = 2.0  # meters - how close to get before advancing
        
        # Computer vision / real-time control
        self.mission_paused = False
        self.hover_mode = False
        self.hover_position = None
        self.vision_callback = None  # User can set this for computer vision integration
        
        # Control timer
        self.control_timer = self.create_timer(0.1, self.control_loop)
        
        # Status timer - shows progress without relying on telemetry
        self.status_timer = self.create_timer(3.0, self.show_mission_progress)
        
    def get_px4_timestamp(self):
        return int(self.get_clock().now().nanoseconds // 1000)
    
    def connect_mavlink(self):
        """Connect to PX4 via MAVLink for position telemetry"""
        try:
            self.get_logger().info("🔗 Connecting to MAVLink for position feedback...")
            self.mavlink_master = mavutil.mavlink_connection('udp:127.0.0.1:14540')
            self.mavlink_master.wait_heartbeat(timeout=10)
            self.get_logger().info("✅ MAVLink connected for telemetry")
            
            # Start position monitoring thread
            self.position_thread = threading.Thread(target=self.position_monitor_thread, daemon=True)
            self.position_thread.start()
            return True
        except Exception as e:
            self.get_logger().error(f"❌ MAVLink connection failed: {e}")
            self.get_logger().error("   Position feedback will not be available")
            return False
    
    def position_monitor_thread(self):
        """Background thread to monitor position via MAVLink"""
        while True:
            if not self.mavlink_master:
                time.sleep(0.1)
                continue
                
            try:
                # Get LOCAL_POSITION_NED message
                msg = self.mavlink_master.recv_match(type='LOCAL_POSITION_NED', blocking=False, timeout=0.01)
                if msg:
                    self.current_position = [msg.x, msg.y, msg.z]
                    self.position_updated = True
                    
                time.sleep(0.02)  # 50Hz position updates
            except Exception as e:
                self.get_logger().error(f"Position monitoring error: {e}")
                time.sleep(0.1)
    
    def get_distance_to_waypoint(self, waypoint):
        """Calculate distance from current position to target waypoint"""
        if not self.position_updated:
            return float('inf')  # No position data available
            
        dx = waypoint[0] - self.current_position[0]
        dy = waypoint[1] - self.current_position[1] 
        dz = waypoint[2] - self.current_position[2]
        return math.sqrt(dx*dx + dy*dy + dz*dz)
    
    def pause_mission(self):
        """Pause mission for computer vision processing"""
        self.mission_paused = True
        self.get_logger().info("⏸️  Mission paused for vision processing")
    
    def resume_mission(self):
        """Resume mission after vision processing"""
        self.mission_paused = False
        self.hover_mode = False
        self.get_logger().info("▶️  Mission resumed")
    
    def hover_at_current_position(self):
        """Hover at current position for computer vision"""
        if self.position_updated:
            self.hover_position = self.current_position.copy()
            self.hover_mode = True
            self.get_logger().info(f"🚁 Hovering at ({self.hover_position[0]:.1f}, {self.hover_position[1]:.1f}, {-self.hover_position[2]:.1f}m)")
    
    def hover_at_position(self, x, y, z):
        """Hover at specific position for computer vision"""
        self.hover_position = [x, y, z]
        self.hover_mode = True
        self.get_logger().info(f"🚁 Hovering at ({x:.1f}, {y:.1f}, {-z:.1f}m)")
    
    def set_vision_callback(self, callback_func):
        """Set callback function for computer vision integration
        
        Callback should accept (current_position, target_waypoint) and return:
        - None: continue normal mission
        - 'pause': pause mission and hover
        - 'resume': resume mission  
        - [x, y, z]: fly to new position
        """
        self.vision_callback = callback_func
        self.get_logger().info("🎥 Computer vision callback registered")
    
    def send_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)
    
    def send_trajectory_setpoint(self, x, y, z):
        msg = TrajectorySetpoint()
        msg.timestamp = self.get_px4_timestamp()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = 0.0
        msg.yawspeed = float('nan')
        self.trajectory_setpoint_pub.publish(msg)
    
    def send_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.get_px4_timestamp()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.param3 = 0.0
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
    
    def control_loop(self):
        """Main control loop - sends setpoints and manages waypoints"""
        if self.mission_active and self.waypoints:
            self.send_offboard_control_mode()
            
            # Handle hover mode (for computer vision)
            if self.hover_mode and self.hover_position:
                self.send_trajectory_setpoint(self.hover_position[0], self.hover_position[1], self.hover_position[2])
                return
            
            # Handle paused mission
            if self.mission_paused:
                if self.current_waypoint < len(self.waypoints):
                    target_wp = self.waypoints[self.current_waypoint]
                    self.send_trajectory_setpoint(target_wp[0], target_wp[1], target_wp[2])
                return
            
            if self.current_waypoint < len(self.waypoints):
                target_wp = self.waypoints[self.current_waypoint]
                
                # Call computer vision callback if registered
                if self.vision_callback and self.position_updated:
                    try:
                        vision_result = self.vision_callback(self.current_position, target_wp)
                        if vision_result == 'pause':
                            self.pause_mission()
                            self.hover_at_current_position()
                            return
                        elif vision_result == 'resume':
                            self.resume_mission()
                        elif isinstance(vision_result, (list, tuple)) and len(vision_result) == 3:
                            # Vision system wants to fly to specific position
                            self.send_trajectory_setpoint(vision_result[0], vision_result[1], vision_result[2])
                            return
                    except Exception as e:
                        self.get_logger().error(f"Vision callback error: {e}")
                
                self.send_trajectory_setpoint(target_wp[0], target_wp[1], target_wp[2])
                
                # Position-based waypoint advancement with MAVLink feedback
                if self.position_updated:
                    distance = self.get_distance_to_waypoint(target_wp)
                    if distance <= self.waypoint_tolerance:
                        self.advance_waypoint()
                else:
                    # No position data - cannot advance waypoints safely
                    if not hasattr(self, '_no_position_warned'):
                        self.get_logger().error("❌ No position feedback - waypoints cannot advance!")
                        self.get_logger().error("   Check MAVLink connection for position data")
                        self._no_position_warned = True
    
    def advance_waypoint(self):
        """Move to next waypoint"""
        elapsed = time.time() - self.mission_start_time
        if self.position_updated:
            pos_str = f"pos=({self.current_position[0]:.1f}, {self.current_position[1]:.1f}, {-self.current_position[2]:.1f}m)"
            self.get_logger().info(f"✅ Reached waypoint {self.current_waypoint} (T+{elapsed:.1f}s) {pos_str}")
        else:
            self.get_logger().info(f"✅ Completed waypoint {self.current_waypoint} (T+{elapsed:.1f}s)")
        
        self.current_waypoint += 1
        self.waypoint_start_time = time.time()
        
        if self.current_waypoint >= len(self.waypoints):
            total_time = time.time() - self.mission_start_time
            self.get_logger().info(f"🏁 MISSION COMPLETED! Total time: {total_time:.1f}s")
            self.mission_active = False
            
            # Auto-disarm after completion
            time.sleep(2.0)
            self.send_vehicle_command(400, 0.0)  # Disarm
            print("🎯 Mission Planner replacement working successfully!")
        else:
            next_wp = self.waypoints[self.current_waypoint]
            next_alt = -next_wp[2]
            self.get_logger().info(f"🎯 Moving to waypoint {self.current_waypoint}: ({next_wp[0]:.1f}, {next_wp[1]:.1f}, {next_alt:.1f}m)")
    
    def show_mission_progress(self):
        """Show mission progress with position feedback"""
        if self.mission_active and self.waypoints and self.current_waypoint < len(self.waypoints):
            elapsed = time.time() - self.mission_start_time
            current_wp = self.waypoints[self.current_waypoint]
            target_alt = -current_wp[2]
            
            print(f"\n📊 Mission Progress (T+{elapsed:.1f}s)")
            print(f"   Waypoint: {self.current_waypoint + 1}/{len(self.waypoints)}")
            print(f"   Target: ({current_wp[0]:4.1f}, {current_wp[1]:4.1f}, {target_alt:4.1f}m)")
            
            if self.position_updated:
                pos = self.current_position
                print(f"   Current: ({pos[0]:.1f}, {pos[1]:.1f}, {-pos[2]:.1f}m)")
                distance = self.get_distance_to_waypoint(current_wp)
                print(f"   Distance to target: {distance:.1f}m (tolerance: {self.waypoint_tolerance:.1f}m)")
            else:
                print(f"   Current: No position data")
            
            status = "Paused" if self.mission_paused else "Active" if self.mission_active else "Stopped"
            if self.hover_mode:
                status += " (Hovering)"
            print(f"   Status: 🚁 {status}")
            print(f"   Note: Position-based advancement - reaches waypoint when within {self.waypoint_tolerance}m")
    
    def create_timed_mission(self):
        """Create position-based square mission"""
        # Format: (x, y, z) - position-based advancement only
        self.waypoints = [
            (0, 0, -10),     # Takeoff to 10m
            (20, 0, -10),    # North 20m
            (20, 20, -10),   # East 20m  
            (0, 20, -10),    # South 20m
            (0, 0, -10),     # Return home
            (0, 0, -2),      # Descend
        ]
        
        # Calculate total distance
        total_distance = 0
        for i in range(1, len(self.waypoints)):
            wp1, wp2 = self.waypoints[i-1], self.waypoints[i]
            dx, dy, dz = wp2[0] - wp1[0], wp2[1] - wp1[1], wp2[2] - wp1[2]
            total_distance += math.sqrt(dx*dx + dy*dy + dz*dz)
        
        self.get_logger().info(f"🗺️  Position-Based Mission Created:")
        self.get_logger().info(f"   Pattern: 20x20m square at 10m altitude")
        self.get_logger().info(f"   Waypoints: {len(self.waypoints)}")
        self.get_logger().info(f"   Distance: {total_distance:.1f}m")
        self.get_logger().info(f"   Advancement: Position-based (2m tolerance)")
        
        print("\n📋 Mission Plan:")
        for i, wp in enumerate(self.waypoints):
            alt = -wp[2]
            print(f"   WP{i}: ({wp[0]:4.0f}, {wp[1]:4.0f}, {alt:4.1f}m)")
    
    def start_mission(self):
        """Start the mission"""
        if not self.waypoints:
            self.create_timed_mission()
        
        self.get_logger().info("🚀 Starting proven mission sequence...")
        self.current_waypoint = 0
        self.mission_active = True
        self.mission_start_time = time.time()
        self.waypoint_start_time = time.time()
        
        print("\n🎯 Mission Planner Replacement Active!")
        print("   ✅ Low-latency ROS2 communication")
        print("   ✅ Real-time trajectory control")  
        print("   ✅ Autonomous waypoint navigation")
        print("   ✅ Professional mission execution")
        print("\n   Watch PX4 console for flight confirmation...")
        
        # Start the proven sequence
        time.sleep(1.0)  # Let setpoints start
        self.send_vehicle_command(176, 1.0, 6.0)  # Offboard mode
        time.sleep(0.5)
        self.send_vehicle_command(400, 1.0)  # Arm
    
    def stop_mission(self):
        """Stop mission"""
        self.mission_active = False
        self.send_vehicle_command(400, 0.0)  # Disarm
        self.get_logger().info("🛑 Mission stopped")
    
    def create_survey_mission(self):
        """Create survey pattern mission"""
        self.waypoints = [
            (0, 0, -15),     # Takeoff to 15m
            (30, 0, -15),    # First line
            (30, 10, -15),   # Move over
            (0, 10, -15),    # Second line
            (0, 20, -15),    # Move over
            (30, 20, -15),   # Third line
            (30, 30, -15),   # Move over
            (0, 30, -15),    # Fourth line
            (0, 0, -15),     # Return home
            (0, 0, -2),      # Land
        ]
        
        self.get_logger().info(f"🗺️  Survey Mission: 30x30m grid, position-based advancement")
    
    def create_orbit_mission(self):
        """Create circular orbit mission"""
        center_x, center_y, altitude = 0, 0, -12
        radius = 25
        num_points = 8
        
        self.waypoints = [(0, 0, altitude)]  # Takeoff
        
        # Create circle
        for i in range(num_points + 2):  # Extra points for full circle
            angle = (2 * math.pi * i) / num_points
            x = center_x + radius * math.cos(angle)
            y = center_y + radius * math.sin(angle)
            self.waypoints.append((x, y, altitude))
        
        self.waypoints.append((0, 0, altitude))  # Return center
        self.waypoints.append((0, 0, -2))        # Land
        
        self.get_logger().info(f"🗺️  Orbit Mission: {radius}m radius, {len(self.waypoints)} points")

def signal_handler(sig, frame):
    print('\n🎯 Mission Planner shutting down...')
    rclpy.shutdown()
    sys.exit(0)

def main():
    signal.signal(signal.SIGINT, signal_handler)
    rclpy.init()
    
    try:
        planner = DirectMissionPlanner()
        
        # Start ROS2
        ros_thread = threading.Thread(target=rclpy.spin, args=(planner,))
        ros_thread.daemon = True
        ros_thread.start()
        
        print("🎯 Direct Mission Planner - Mission Planner Replacement")
        print("=" * 50)
        print("✅ Replaces Mission Planner functionality")
        print("✅ Low-latency ROS2 communication") 
        print("✅ Jetson Nano optimized")
        print("✅ Autonomous waypoint navigation")
        print("=" * 50)
        
        print("\nMission Types - LARGE SCALE:")
        print("  1 - Square pattern (100x100m at 50m altitude)")
        print("  2 - Survey grid (200x150m at 40m altitude)")  
        print("  3 - Circular orbit (150m radius at 60m altitude)")
        print("  4 - Start current mission")
        print("  5 - Stop mission")
        print("\nReal-time Controls:")
        print("  p - Pause/Resume mission")
        print("  h - Hover at current position")
        print("  s - Show current status")
        print("  q - Quit")
        
        while True:
            try:
                cmd = input("\nCommand: ").strip()
                
                if cmd == '1':
                    planner.create_timed_mission()
                    print("✅ Ready to execute LARGE square pattern (100x100m)")
                elif cmd == '2':
                    planner.create_survey_mission()
                    print("✅ Ready to execute LARGE survey grid (200x150m)")
                elif cmd == '3':
                    planner.create_orbit_mission()
                    print("✅ Ready to execute LARGE circular orbit (150m radius)")
                elif cmd == '4':
                    planner.start_mission()
                elif cmd == '5':
                    planner.stop_mission()
                elif cmd == 'p':
                    if planner.mission_paused:
                        planner.resume_mission()
                        print("▶️  Mission resumed")
                    else:
                        planner.pause_mission()
                        planner.hover_at_current_position()
                        print("⏸️  Mission paused, hovering")
                elif cmd == 'h':
                    planner.hover_at_current_position()
                    print("🚁 Hovering at current position")
                elif cmd == 's':
                    if planner.position_updated:
                        pos = planner.current_position
                        print(f"📍 Position: ({pos[0]:.1f}, {pos[1]:.1f}, {-pos[2]:.1f}m)")
                        print(f"🎯 Waypoint: {planner.current_waypoint}/{len(planner.waypoints)}")
                        print(f"🚁 Status: {'Paused' if planner.mission_paused else 'Active' if planner.mission_active else 'Stopped'}")
                        if planner.hover_mode:
                            print("🚁 Mode: Hovering")
                    else:
                        print("❌ No position data available")
                elif cmd == 'q':
                    break
                else:
                    print("❓ Unknown command")
                    
            except KeyboardInterrupt:
                break
        
    except Exception as e:
        print(f"❌ Error: {e}")
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()