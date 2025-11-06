#!/usr/bin/env python3
"""
Hybrid ROS2 Latency Test
- Uses ROS2 to send ARM/DISARM commands
- Uses MAVLink to monitor state changes (since ROS2 subscription has issues)
- Measures latency between ROS2 command and MAVLink state change
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import statistics
import threading
from pymavlink import mavutil

from px4_msgs.msg import VehicleCommand

class HybridROS2LatencyTest(Node):
    def __init__(self):
        super().__init__('hybrid_ros2_latency_test')
        
        # ROS2 QoS for command publishing
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # ROS2 publisher for vehicle commands
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        
        # MAVLink connection for monitoring
        self.mavlink_master = None
        self.connect_mavlink()
        
        # Latency tracking
        self.latency_measurements = []
        self.waiting_for_state = None
        self.command_sent_time = None
        
        self.get_logger().info("🚀 Hybrid ROS2 Latency Test initialized")
        self.get_logger().info("   Commands: ROS2 (/fmu/in/vehicle_command)")
        self.get_logger().info("   Monitoring: MAVLink (UDP:14540)")
        
    def connect_mavlink(self):
        """Connect to PX4 via MAVLink for monitoring"""
        try:
            self.get_logger().info("🔗 Connecting to MAVLink...")
            self.mavlink_master = mavutil.mavlink_connection('udp:127.0.0.1:14540')
            self.mavlink_master.wait_heartbeat(timeout=10)
            self.get_logger().info("✅ MAVLink connected")
            return True
        except Exception as e:
            self.get_logger().error(f"❌ MAVLink connection failed: {e}")
            return False
    
    def get_current_armed_state_mavlink(self):
        """Get current ARM state from MAVLink heartbeat"""
        start_time = time.time()
        while time.time() - start_time < 3.0:
            msg = self.mavlink_master.recv_match(type='HEARTBEAT', blocking=False, timeout=0.1)
            if msg and msg.type == mavutil.mavlink.MAV_TYPE_QUADROTOR:
                return msg.system_status == mavutil.mavlink.MAV_STATE_ACTIVE
            time.sleep(0.01)
        return None
    
    def get_px4_timestamp(self):
        """Get current PX4 timestamp in microseconds"""
        ros_time = self.get_clock().now().nanoseconds
        return ros_time // 1000  # Convert to microseconds
    
    def send_ros2_arm_command(self):
        """Send ARM command via ROS2"""
        msg = VehicleCommand()
        msg.timestamp = self.get_px4_timestamp()
        msg.command = 400  # VEHICLE_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 1.0   # ARM
        msg.param2 = 0.0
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
        
        self.get_logger().info("   📤 Sending ROS2 ARM command...")
        self.vehicle_command_pub.publish(msg)
        self.command_sent_time = time.time()
        self.waiting_for_state = True
    
    def send_ros2_disarm_command(self):
        """Send DISARM command via ROS2"""
        msg = VehicleCommand()
        msg.timestamp = self.get_px4_timestamp()
        msg.command = 400  # VEHICLE_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 0.0   # DISARM
        msg.param2 = 0.0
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
        
        self.get_logger().info("   📤 Sending ROS2 DISARM command...")
        self.vehicle_command_pub.publish(msg)
        self.command_sent_time = time.time()
        self.waiting_for_state = False
    
    def wait_for_state_change_mavlink(self, expected_state, timeout=5.0):
        """Wait for ARM state change using MAVLink monitoring"""
        start_time = time.time()
        while time.time() - start_time < timeout:
            msg = self.mavlink_master.recv_match(type='HEARTBEAT', blocking=False, timeout=0.1)
            if msg and msg.type == mavutil.mavlink.MAV_TYPE_QUADROTOR:
                is_armed = msg.system_status == mavutil.mavlink.MAV_STATE_ACTIVE
                if is_armed == expected_state:
                    # Calculate latency
                    state_change_time = time.time()
                    latency = (state_change_time - self.command_sent_time) * 1000
                    
                    command_type = "ARM" if is_armed else "DISARM"
                    self.get_logger().info(f"   ✅ {command_type} latency: {latency:.1f}ms (ROS2→MAVLink)")
                    
                    # Record measurement
                    self.latency_measurements.append({
                        'command': command_type.lower(),
                        'latency': latency,
                        'timestamp': state_change_time,
                        'method': 'ROS2_to_MAVLink'
                    })
                    
                    return True
            time.sleep(0.01)
        
        self.get_logger().warn("   ❌ State change timeout")
        return False
    
    def run_test_cycle(self, cycle_num):
        """Run one ARM/DISARM cycle using hybrid approach"""
        self.get_logger().info(f"🔄 Hybrid Cycle {cycle_num}:")
        
        # Get initial state
        initial_state = self.get_current_armed_state_mavlink()
        if initial_state is None:
            self.get_logger().error("   ❌ Cannot determine current state")
            return False
        
        # Ensure we start disarmed
        if initial_state:
            self.get_logger().info("   Already armed, disarming first...")
            self.send_ros2_disarm_command()
            if not self.wait_for_state_change_mavlink(False):
                return False
            time.sleep(1.0)
        
        # ARM test (ROS2 command → MAVLink monitoring)
        self.send_ros2_arm_command()
        if not self.wait_for_state_change_mavlink(True):
            return False
        
        time.sleep(0.5)
        
        # DISARM test (ROS2 command → MAVLink monitoring)  
        self.send_ros2_disarm_command()
        if not self.wait_for_state_change_mavlink(False):
            return False
        
        return True
    
    def run_automated_test(self, num_cycles=10, delay_between_cycles=2.0):
        """Run automated hybrid latency testing"""
        if not self.mavlink_master:
            self.get_logger().error("❌ No MAVLink connection")
            return
        
        self.get_logger().info(f"🎯 Starting hybrid test: {num_cycles} cycles")
        
        successful_cycles = 0
        
        try:
            for i in range(1, num_cycles + 1):
                if self.run_test_cycle(i):
                    successful_cycles += 1
                else:
                    self.get_logger().error(f"   ❌ Cycle {i} failed")
                
                if i < num_cycles:
                    self.get_logger().info(f"   ⏳ Waiting {delay_between_cycles}s...")
                    time.sleep(delay_between_cycles)
            
            self.generate_report(successful_cycles, num_cycles)
            
        except KeyboardInterrupt:
            self.get_logger().info("🛑 Test interrupted")
            if self.latency_measurements:
                self.generate_report(len(self.latency_measurements) // 2, num_cycles)
    
    def generate_report(self, successful_cycles, total_cycles):
        """Generate detailed latency analysis report"""
        self.get_logger().info(f"📊 Hybrid ROS2→MAVLink Latency Results:")
        self.get_logger().info(f"   Successful cycles: {successful_cycles}/{total_cycles}")
        
        if not self.latency_measurements:
            self.get_logger().error("   ❌ No measurements collected")
            return
        
        # Extract latencies
        arm_latencies = [m['latency'] for m in self.latency_measurements if m['command'] == 'arm']
        disarm_latencies = [m['latency'] for m in self.latency_measurements if m['command'] == 'disarm']
        all_latencies = [m['latency'] for m in self.latency_measurements]
        
        # Overall statistics
        self.get_logger().info(f"   📈 Overall Statistics ({len(all_latencies)} measurements):")
        self.get_logger().info(f"      Mean: {statistics.mean(all_latencies):.1f}ms")
        self.get_logger().info(f"      Median: {statistics.median(all_latencies):.1f}ms") 
        self.get_logger().info(f"      Min: {min(all_latencies):.1f}ms")
        self.get_logger().info(f"      Max: {max(all_latencies):.1f}ms")
        if len(all_latencies) > 1:
            self.get_logger().info(f"      Std Dev: {statistics.stdev(all_latencies):.1f}ms")
        
        # ARM vs DISARM comparison
        if arm_latencies:
            self.get_logger().info(f"   🔗 ARM Commands ({len(arm_latencies)} measurements):")
            self.get_logger().info(f"      Mean: {statistics.mean(arm_latencies):.1f}ms")
        
        if disarm_latencies:
            self.get_logger().info(f"   🔓 DISARM Commands ({len(disarm_latencies)} measurements):")
            self.get_logger().info(f"      Mean: {statistics.mean(disarm_latencies):.1f}ms")
        
        # Performance summary
        avg_overall = statistics.mean(all_latencies)
        self.get_logger().info(f"   📊 Hybrid ROS2→MAVLink Performance:")
        self.get_logger().info(f"      Average latency: {avg_overall:.1f}ms")
        self.get_logger().info(f"      Standard deviation: {statistics.stdev(all_latencies):.1f}ms")

def main():
    import sys
    
    # Parse arguments
    num_cycles = 10
    delay = 2.0
    
    if len(sys.argv) > 1:
        num_cycles = int(sys.argv[1])
    if len(sys.argv) > 2:
        delay = float(sys.argv[2])
    
    # Initialize ROS2
    rclpy.init()
    
    try:
        # Create and run test
        tester = HybridROS2LatencyTest()
        
        # Run test in separate thread
        test_thread = threading.Thread(
            target=tester.run_automated_test,
            args=(num_cycles, delay)
        )
        test_thread.start()
        
        # Keep ROS2 spinning
        try:
            rclpy.spin(tester)
        except KeyboardInterrupt:
            pass
        
        test_thread.join(timeout=1.0)
        
    finally:
        rclpy.shutdown()

if __name__ == "__main__":
    main()