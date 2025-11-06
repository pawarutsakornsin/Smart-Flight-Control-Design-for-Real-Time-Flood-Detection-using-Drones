#!/usr/bin/env python3
"""
Setpoint Receipt Latency Test - Measures trajectory setpoint receipt confirmation via VehicleLocalPositionSetpoint
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import math
import signal
import sys
import threading
import json
from pymavlink import mavutil

from px4_msgs.msg import (
    VehicleCommand,
    VehicleCommandAck,
    TrajectorySetpoint,
    OffboardControlMode,
    VehicleStatus,
    VehicleLocalPosition,
    VehicleLocalPositionSetpoint  # Added for setpoint receipt confirmation
)

class SetpointReceiptLatencyLogger:
    """Measures latency from sending trajectory setpoint to PX4 confirming receipt via VehicleLocalPositionSetpoint"""
    
    def __init__(self):
        self.measurements = {
            'vehicle_command_latencies': [],
            'trajectory_response_times': [],
            'setpoint_receipt_latencies': [],  # New: Direct setpoint receipt confirmation
            'setpoint_frequencies': [],
            'waypoint_latencies': [],
            'position_update_times': [],
            'total_mission_time': 0.0,
            'mission_start_time': 0.0,
            'mission_end_time': 0.0
        }
        self.last_position_time = 0.0
        self.last_setpoint_time = 0.0
        self.last_setpoint_sent_time = 0.0  # Track when we sent the setpoint
        self.last_setpoint_timestamp = 0  # Track last received setpoint timestamp
        self.setpoint_count = 0
        
    def log_vehicle_command_latency(self, command_id: int, sent_time: float, result: int):
        """Log vehicle command latency from ROS2 ACK"""
        latency = time.time() - sent_time
        self.measurements['vehicle_command_latencies'].append({
            'command_id': command_id,
            'latency_ms': latency * 1000,
            'result': result,
            'timestamp': time.time()
        })
        print(f"✅ Command {command_id} ACK: {latency*1000:.2f}ms (result: {result})")
        
    def log_setpoint_receipt_latency(self, setpoint_timestamp: int):
        """Log setpoint receipt confirmation latency"""
        if self.last_setpoint_sent_time > 0 and setpoint_timestamp != self.last_setpoint_timestamp:
            receipt_time = time.time()
            latency = receipt_time - self.last_setpoint_sent_time
            
            self.measurements['setpoint_receipt_latencies'].append({
                'latency_ms': latency * 1000,
                'setpoint_timestamp': setpoint_timestamp,
                'sent_time': self.last_setpoint_sent_time,
                'receipt_time': receipt_time
            })
            
            print(f"📍 Setpoint receipt confirmed: {latency*1000:.2f}ms")
            
            # Update tracking variables
            self.last_setpoint_timestamp = setpoint_timestamp
            self.last_setpoint_sent_time = 0  # Reset to avoid duplicate measurements
    
    def log_trajectory_response_time(self, target_pos, actual_pos, response_time):
        """Log trajectory response times"""
        self.measurements['trajectory_response_times'].append({
            'target_position': target_pos,
            'actual_position': actual_pos,
            'response_time_ms': response_time * 1000,
            'timestamp': time.time()
        })
        
    def log_setpoint_frequency(self):
        """Log setpoint sending frequency"""
        current_time = time.time()
        if self.last_setpoint_time > 0:
            frequency = 1.0 / (current_time - self.last_setpoint_time)
            self.measurements['setpoint_frequencies'].append({
                'frequency_hz': frequency,
                'timestamp': current_time
            })
        self.last_setpoint_time = current_time
        
    def log_position_update(self, position, update_time):
        """Log position update times"""
        if self.last_position_time > 0:
            update_interval = update_time - self.last_position_time
            self.measurements['position_update_times'].append({
                'position': position,
                'update_interval_ms': update_interval * 1000,
                'timestamp': update_time
            })
        self.last_position_time = update_time
        
    def record_setpoint_sent(self):
        """Record when a setpoint was sent"""
        self.last_setpoint_sent_time = time.time()
        
    def save_measurements(self, filename):
        """Save all measurements to JSON file"""
        # Calculate summary statistics
        summary = self.calculate_summary_stats()
        
        output_data = {
            **self.measurements,
            'summary_statistics': summary,
            'test_metadata': {
                'total_duration_s': self.measurements['mission_end_time'] - self.measurements['mission_start_time'],
                'total_setpoints_sent': self.setpoint_count,
                'total_setpoint_receipts': len(self.measurements['setpoint_receipt_latencies']),
                'total_trajectory_responses': len(self.measurements['trajectory_response_times']),
                'test_completed_at': time.time()
            }
        }
        
        with open(filename, 'w') as f:
            json.dump(output_data, f, indent=2)
        print(f"💾 Measurements saved to {filename}")
        
    def calculate_summary_stats(self):
        """Calculate summary statistics"""
        summary = {}
        
        # Command latencies
        if self.measurements['vehicle_command_latencies']:
            cmd_latencies = [m['latency_ms'] for m in self.measurements['vehicle_command_latencies']]
            summary['command_latency'] = {
                'avg_ms': sum(cmd_latencies) / len(cmd_latencies),
                'min_ms': min(cmd_latencies),
                'max_ms': max(cmd_latencies),
                'count': len(cmd_latencies)
            }
            
        # Setpoint receipt latencies (NEW)
        if self.measurements['setpoint_receipt_latencies']:
            receipt_latencies = [m['latency_ms'] for m in self.measurements['setpoint_receipt_latencies']]
            summary['setpoint_receipt_latency'] = {
                'avg_ms': sum(receipt_latencies) / len(receipt_latencies),
                'min_ms': min(receipt_latencies),
                'max_ms': max(receipt_latencies),
                'count': len(receipt_latencies)
            }
            
        # Trajectory response times
        if self.measurements['trajectory_response_times']:
            traj_times = [m['response_time_ms'] for m in self.measurements['trajectory_response_times']]
            summary['trajectory_response_time_ms'] = sum(traj_times) / len(traj_times)
            
        # Setpoint frequencies
        if self.measurements['setpoint_frequencies']:
            frequencies = [m['frequency_hz'] for m in self.measurements['setpoint_frequencies']]
            summary['setpoint_frequency_hz'] = sum(frequencies) / len(frequencies)
            
        return summary


class SetpointReceiptTestNode(Node):
    """ROS2 Node for testing setpoint receipt latency"""
    
    def __init__(self):
        super().__init__('setpoint_receipt_test_node')
        
        # QoS profile for reliable communication
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Initialize logger
        self.logger = SetpointReceiptLatencyLogger()
        
        # Publishers
        self.trajectory_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.offboard_control_mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.vehicle_command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        
        # Subscribers
        self.vehicle_status_sub = self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.vehicle_status_callback, qos_profile)
        self.vehicle_local_position_sub = self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.vehicle_local_position_callback, qos_profile)
        self.vehicle_command_ack_sub = self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.command_ack_callback, qos_profile)
        
        # NEW: Subscribe to setpoint confirmations
        self.vehicle_local_position_setpoint_sub = self.create_subscription(
            VehicleLocalPositionSetpoint, 
            '/fmu/out/vehicle_local_position_setpoint', 
            self.setpoint_confirmation_callback, 
            qos_profile
        )
        
        # State variables
        self.vehicle_status = VehicleStatus()
        self.vehicle_local_position = VehicleLocalPosition()
        self.command_history = {}
        self.offboard_setpoint_counter = 0
        self.takeoff_height = -5.0
        
        # Test configuration
        self.test_waypoints = [
            [0.0, 0.0, -5.0],   # Hover point
            [5.0, 0.0, -5.0],   # Move east
            [5.0, 5.0, -5.0],   # Move north
            [0.0, 5.0, -5.0],   # Move west
            [0.0, 0.0, -5.0],   # Return home
        ]
        self.current_waypoint_index = 0
        self.waypoint_reached_threshold = 1.0  # meters
        
        # Start main timer
        self.main_timer = self.create_timer(0.1, self.main_control_loop)
        
        print("🚁 Setpoint Receipt Latency Test Node initialized")
        print("📍 Testing trajectory setpoint receipt confirmation via VehicleLocalPositionSetpoint")
        
    def setpoint_confirmation_callback(self, msg: VehicleLocalPositionSetpoint):
        """NEW: Handle setpoint receipt confirmations from PX4"""
        self.logger.log_setpoint_receipt_latency(msg.timestamp)
        
    def vehicle_status_callback(self, msg: VehicleStatus):
        """Handle vehicle status updates"""
        self.vehicle_status = msg
        
    def vehicle_local_position_callback(self, msg: VehicleLocalPosition):
        """Handle vehicle position updates"""
        self.vehicle_local_position = msg
        current_time = time.time()
        
        # Log position update timing
        position = [msg.x, msg.y, msg.z]
        self.logger.log_position_update(position, current_time)
        
    def command_ack_callback(self, msg: VehicleCommandAck):
        """Handle vehicle command acknowledgments"""
        command_id = msg.command
        result = msg.result
        
        if command_id in self.command_history:
            sent_time = self.command_history[command_id]
            self.logger.log_vehicle_command_latency(command_id, sent_time, result)
            del self.command_history[command_id]
            
    def publish_offboard_control_mode(self):
        """Publish offboard control mode for trajectory control"""
        msg = OffboardControlMode()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_pub.publish(msg)
        
    def publish_trajectory_setpoint(self, x: float, y: float, z: float):
        """Publish trajectory setpoint with receipt timing"""
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = [x, y, z]
        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = float('nan')
        msg.yawspeed = float('nan')
        
        # Record when we're sending the setpoint for latency measurement
        self.logger.record_setpoint_sent()
        self.logger.log_setpoint_frequency()
        self.logger.setpoint_count += 1
        
        self.trajectory_setpoint_pub.publish(msg)
        print(f"📍 Sent setpoint: ({x:.1f}, {y:.1f}, {z:.1f})")
        
    def publish_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0):
        """Publish vehicle command with latency tracking"""
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1 = param1
        msg.param2 = param2
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        
        # Track command for ACK latency measurement
        self.command_history[command] = time.time()
        
        self.vehicle_command_pub.publish(msg)
        print(f"📡 Sent command: {command}")
        
    def arm(self):
        """Arm the vehicle"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        
    def disarm(self):
        """Disarm the vehicle"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
        
    def engage_offboard_mode(self):
        """Switch to offboard mode"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        
    def takeoff(self):
        """Takeoff command"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF, param1=-1.0)
        
    def land(self):
        """Land command"""
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        
    def distance_to_target(self, target):
        """Calculate distance to target waypoint"""
        return math.sqrt(
            (self.vehicle_local_position.x - target[0])**2 +
            (self.vehicle_local_position.y - target[1])**2 +
            (self.vehicle_local_position.z - target[2])**2
        )
        
    def main_control_loop(self):
        """Main control loop - sends setpoints and manages waypoints"""
        self.publish_offboard_control_mode()
        
        if self.offboard_setpoint_counter == 10:
            self.engage_offboard_mode()
            self.arm()
            self.logger.measurements['mission_start_time'] = time.time()
            print("🚁 Starting setpoint receipt latency test mission")
            
        if self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            if self.current_waypoint_index < len(self.test_waypoints):
                target_wp = self.test_waypoints[self.current_waypoint_index]
                self.publish_trajectory_setpoint(target_wp[0], target_wp[1], target_wp[2])
                
                # Check if waypoint reached
                distance = self.distance_to_target(target_wp)
                if distance < self.waypoint_reached_threshold:
                    print(f"✅ Reached waypoint {self.current_waypoint_index + 1}: {target_wp}")
                    self.current_waypoint_index += 1
                    
                    # Log waypoint latency if available
                    if hasattr(self, 'waypoint_start_time'):
                        waypoint_time = time.time() - self.waypoint_start_time
                        self.logger.measurements['waypoint_latencies'].append({
                            'waypoint_index': self.current_waypoint_index - 1,
                            'target_position': target_wp,
                            'time_to_reach_s': waypoint_time,
                            'timestamp': time.time()
                        })
                    self.waypoint_start_time = time.time()
            else:
                # Mission complete
                print("🎯 All waypoints reached! Landing...")
                self.land()
                self.logger.measurements['mission_end_time'] = time.time()
                
                # Save results
                timestamp = int(time.time())
                filename = f"setpoint_receipt_latency_log_{timestamp}.json"
                self.logger.save_measurements(filename)
                
                print("📊 Setpoint receipt latency test completed!")
                self.print_summary()
                
                # Shutdown
                self.destroy_node()
                rclpy.shutdown()
                
        self.offboard_setpoint_counter += 1
        
    def print_summary(self):
        """Print test summary"""
        summary = self.logger.calculate_summary_stats()
        
        print("\n" + "="*50)
        print("📊 SETPOINT RECEIPT LATENCY TEST SUMMARY")
        print("="*50)
        
        if 'setpoint_receipt_latency' in summary:
            receipt_stats = summary['setpoint_receipt_latency']
            print(f"📍 Setpoint Receipt Latency:")
            print(f"   Average: {receipt_stats['avg_ms']:.2f} ms")
            print(f"   Min:     {receipt_stats['min_ms']:.2f} ms")
            print(f"   Max:     {receipt_stats['max_ms']:.2f} ms")
            print(f"   Count:   {receipt_stats['count']}")
            
        if 'command_latency' in summary:
            cmd_stats = summary['command_latency']
            print(f"📡 Command ACK Latency:")
            print(f"   Average: {cmd_stats['avg_ms']:.2f} ms")
            print(f"   Min:     {cmd_stats['min_ms']:.2f} ms")
            print(f"   Max:     {cmd_stats['max_ms']:.2f} ms")
            print(f"   Count:   {cmd_stats['count']}")
            
        print(f"📈 Total setpoints sent: {self.logger.setpoint_count}")
        print(f"📥 Total receipt confirmations: {len(self.logger.measurements['setpoint_receipt_latencies'])}")
        
        if 'setpoint_frequency_hz' in summary:
            print(f"🔄 Average setpoint frequency: {summary['setpoint_frequency_hz']:.1f} Hz")
            
        print("="*50)


def main(args=None):
    print("🚁 Starting Setpoint Receipt Latency Test")
    
    rclpy.init(args=args)
    
    test_node = SetpointReceiptTestNode()
    
    def signal_handler(sig, frame):
        print("\n🛑 Test interrupted by user")
        test_node.logger.measurements['mission_end_time'] = time.time()
        
        # Save partial results
        timestamp = int(time.time())
        filename = f"setpoint_receipt_latency_partial_{timestamp}.json"
        test_node.logger.save_measurements(filename)
        
        test_node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)
    
    signal.signal(signal.SIGINT, signal_handler)
    
    try:
        rclpy.spin(test_node)
    except KeyboardInterrupt:
        pass
    finally:
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()