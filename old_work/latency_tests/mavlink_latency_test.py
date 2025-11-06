#!/usr/bin/env python3

import time
import statistics
from pymavlink import mavutil

class AutomatedLatencyTest:
    def __init__(self, connection_string='udp:127.0.0.1:14540'):
        self.connection_string = connection_string
        self.master = None
        self.latency_measurements = []
        
    def connect(self):
        """Connect to PX4"""
        print(f"🔗 Connecting to PX4 at {self.connection_string}...")
        try:
            self.master = mavutil.mavlink_connection(self.connection_string)
            self.master.wait_heartbeat(timeout=10)
            print(f"✅ Connected to system {self.master.target_system}")
            return True
        except Exception as e:
            print(f"❌ Connection failed: {e}")
            return False
    
    def get_current_armed_state(self):
        """Get current ARM state from heartbeat"""
        start_time = time.time()
        while time.time() - start_time < 2.0:  # 2 second timeout
            msg = self.master.recv_match(type='HEARTBEAT', blocking=False, timeout=0.1)
            if msg and msg.type == mavutil.mavlink.MAV_TYPE_QUADROTOR:
                return msg.system_status == mavutil.mavlink.MAV_STATE_ACTIVE
            time.sleep(0.05)
        return None
    
    def wait_for_state_change(self, expected_state, timeout=5.0):
        """Wait for ARM state to change to expected state"""
        start_time = time.time()
        while time.time() - start_time < timeout:
            msg = self.master.recv_match(type='HEARTBEAT', blocking=False, timeout=0.1)
            if msg and msg.type == mavutil.mavlink.MAV_TYPE_QUADROTOR:
                is_armed = msg.system_status == mavutil.mavlink.MAV_STATE_ACTIVE
                if is_armed == expected_state:
                    return time.time()
            time.sleep(0.01)  # High frequency polling for precision
        return None
    
    def arm_drone(self):
        """Send ARM command and measure latency"""
        print("   Sending ARM command...")
        command_time = time.time()
        
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,  # confirmation
            1,  # arm
            0, 0, 0, 0, 0, 0
        )
        
        # Wait for ARM state
        state_change_time = self.wait_for_state_change(True, timeout=3.0)
        
        if state_change_time:
            latency = (state_change_time - command_time) * 1000  # Convert to ms
            print(f"   ✅ ARM latency: {latency:.1f}ms")
            return latency
        else:
            print("   ❌ ARM command timeout")
            return None
    
    def disarm_drone(self):
        """Send DISARM command and measure latency"""
        print("   Sending DISARM command...")
        command_time = time.time()
        
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,  # confirmation
            0,  # disarm
            0, 0, 0, 0, 0, 0
        )
        
        # Wait for DISARM state
        state_change_time = self.wait_for_state_change(False, timeout=3.0)
        
        if state_change_time:
            latency = (state_change_time - command_time) * 1000  # Convert to ms
            print(f"   ✅ DISARM latency: {latency:.1f}ms")
            return latency
        else:
            print("   ❌ DISARM command timeout")
            return None
    
    def run_test_cycle(self, cycle_num):
        """Run one ARM/DISARM cycle"""
        print(f"\n🔄 Cycle {cycle_num}:")
        
        # Ensure we start disarmed
        current_state = self.get_current_armed_state()
        if current_state is None:
            print("   ❌ Cannot determine current state")
            return False
        
        if current_state:
            print("   Already armed, disarming first...")
            self.disarm_drone()
            time.sleep(1.0)  # Wait for state to settle
        
        # ARM test
        arm_latency = self.arm_drone()
        if arm_latency is None:
            return False
        
        time.sleep(0.5)  # Brief pause between commands
        
        # DISARM test
        disarm_latency = self.disarm_drone()
        if disarm_latency is None:
            return False
        
        # Record measurements
        self.latency_measurements.append({
            'cycle': cycle_num,
            'arm_latency': arm_latency,
            'disarm_latency': disarm_latency
        })
        
        return True
    
    def run_automated_test(self, num_cycles=10, delay_between_cycles=2.0):
        """Run automated latency testing"""
        print(f"🎯 Starting Automated ARM/DISARM Latency Test")
        print(f"   Cycles: {num_cycles}")
        print(f"   Delay between cycles: {delay_between_cycles}s")
        
        if not self.connect():
            return
        
        successful_cycles = 0
        
        try:
            for i in range(1, num_cycles + 1):
                if self.run_test_cycle(i):
                    successful_cycles += 1
                else:
                    print(f"   ❌ Cycle {i} failed")
                
                # Wait between cycles
                if i < num_cycles:
                    print(f"   ⏳ Waiting {delay_between_cycles}s...")
                    time.sleep(delay_between_cycles)
            
            # Generate report
            self.generate_report(successful_cycles, num_cycles)
            
        except KeyboardInterrupt:
            print(f"\n🛑 Test interrupted by user")
            if self.latency_measurements:
                self.generate_report(len(self.latency_measurements), num_cycles)
    
    def generate_report(self, successful_cycles, total_cycles):
        """Generate detailed latency analysis report"""
        print(f"\n📊 Automated Latency Test Results:")
        print(f"   Successful cycles: {successful_cycles}/{total_cycles}")
        
        if not self.latency_measurements:
            print("   ❌ No measurements collected")
            print("uwu")
            return
        
        # Extract latencies
        arm_latencies = [m['arm_latency'] for m in self.latency_measurements]
        disarm_latencies = [m['disarm_latency'] for m in self.latency_measurements]
        all_latencies = arm_latencies + disarm_latencies
        
        # Overall statistics
        print(f"\n   📈 Overall Statistics ({len(all_latencies)} measurements):")
        print(f"      Mean: {statistics.mean(all_latencies):.1f}ms")
        print(f"      Median: {statistics.median(all_latencies):.1f}ms")
        print(f"      Min: {min(all_latencies):.1f}ms")
        print(f"      Max: {max(all_latencies):.1f}ms")
        print(f"      Std Dev: {statistics.stdev(all_latencies):.1f}ms")
        
        # ARM vs DISARM comparison
        print(f"\n   🔗 ARM Commands ({len(arm_latencies)} measurements):")
        print(f"      Mean: {statistics.mean(arm_latencies):.1f}ms")
        print(f"      Min: {min(arm_latencies):.1f}ms")
        print(f"      Max: {max(arm_latencies):.1f}ms")
        print(f"      Std Dev: {statistics.stdev(arm_latencies):.1f}ms")
        
        print(f"\n   🔓 DISARM Commands ({len(disarm_latencies)} measurements):")
        print(f"      Mean: {statistics.mean(disarm_latencies):.1f}ms")
        print(f"      Min: {min(disarm_latencies):.1f}ms")
        print(f"      Max: {max(disarm_latencies):.1f}ms")
        print(f"      Std Dev: {statistics.stdev(disarm_latencies):.1f}ms")
        
        # Detailed measurements
        print(f"\n   📋 Individual Measurements:")
        for m in self.latency_measurements:
            print(f"      Cycle {m['cycle']:2d}: ARM {m['arm_latency']:6.1f}ms | DISARM {m['disarm_latency']:6.1f}ms")
        
        # Performance analysis
        consistent_threshold = 50  # ms
        arm_consistent = max(arm_latencies) - min(arm_latencies) < consistent_threshold
        disarm_consistent = max(disarm_latencies) - min(disarm_latencies) < consistent_threshold
        
        print(f"\n   🎯 Performance Analysis:")
        print(f"      ARM consistency: {'✅ Good' if arm_consistent else '⚠️ Variable'} (range: {max(arm_latencies) - min(arm_latencies):.1f}ms)")
        print(f"      DISARM consistency: {'✅ Good' if disarm_consistent else '⚠️ Variable'} (range: {max(disarm_latencies) - min(disarm_latencies):.1f}ms)")
        
        avg_overall = statistics.mean(all_latencies)
        if avg_overall < 50:
            performance = "🟢 Excellent"
        elif avg_overall < 100:
            performance = "🟡 Good"
        elif avg_overall < 200:
            performance = "🟠 Fair"
        else:
            performance = "🔴 Poor"
        
        print(f"      Overall performance: {performance} ({avg_overall:.1f}ms average)")

def main():
    import sys
    
    # Parse command line arguments
    num_cycles = 10
    delay = 2.0
    
    if len(sys.argv) > 1:
        num_cycles = int(sys.argv[1])
    if len(sys.argv) > 2:
        delay = float(sys.argv[2])
    
    # Run test
    tester = AutomatedLatencyTest()
    tester.run_automated_test(num_cycles, delay)

if __name__ == "__main__":
    main()