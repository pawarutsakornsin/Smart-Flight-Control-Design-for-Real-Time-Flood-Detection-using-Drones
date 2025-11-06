#!/usr/bin/env python3
"""
Analyze PX4 controller publishing frequency to understand potential artifacts
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import time
import json
from collections import deque

from px4_msgs.msg import VehicleLocalPositionSetpoint

class ControllerFrequencyAnalysis(Node):
    def __init__(self):
        super().__init__('controller_frequency_analysis')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=50
        )

        self.position_setpoint_sub = self.create_subscription(
            VehicleLocalPositionSetpoint,
            '/fmu/out/vehicle_local_position_setpoint',
            self.setpoint_callback,
            qos_profile
        )

        self.timestamps = deque(maxlen=1000)
        self.intervals = deque(maxlen=999)
        self.last_timestamp = None
        self.last_ros_time = None
        
        print("🔍 Analyzing VehicleLocalPositionSetpoint publishing frequency...")
        print("This will help identify if controller cycles affect latency measurements.\n")

    def setpoint_callback(self, msg):
        current_ros_time = time.time()
        current_px4_timestamp = msg.timestamp
        
        self.timestamps.append((current_ros_time, current_px4_timestamp))
        
        if self.last_ros_time is not None:
            ros_interval = (current_ros_time - self.last_ros_time) * 1000  # ms
            self.intervals.append(ros_interval)
            
            if len(self.intervals) % 50 == 0:  # Print every 50 messages
                recent_intervals = list(self.intervals)[-50:]
                avg_interval = sum(recent_intervals) / len(recent_intervals)
                min_interval = min(recent_intervals)
                max_interval = max(recent_intervals)
                
                print(f"📊 Last 50 intervals: Avg={avg_interval:.2f}ms, "
                      f"Min={min_interval:.2f}ms, Max={max_interval:.2f}ms, "
                      f"Freq={1000/avg_interval:.1f}Hz")
        
        self.last_ros_time = current_ros_time
        self.last_timestamp = current_px4_timestamp

    def analyze_frequency(self):
        if len(self.intervals) < 10:
            print("❌ Not enough data for analysis")
            return None
            
        intervals = list(self.intervals)
        
        stats = {
            'count': len(intervals),
            'average_interval_ms': sum(intervals) / len(intervals),
            'min_interval_ms': min(intervals),
            'max_interval_ms': max(intervals),
            'std_dev': self._calculate_std_dev(intervals),
            'frequency_hz': 1000 / (sum(intervals) / len(intervals))
        }
        
        return stats

    def _calculate_std_dev(self, values):
        mean = sum(values) / len(values)
        variance = sum((x - mean) ** 2 for x in values) / len(values)
        return variance ** 0.5

    def print_analysis(self):
        stats = self.analyze_frequency()
        if not stats:
            return
            
        print("\n" + "="*60)
        print("📈 CONTROLLER FREQUENCY ANALYSIS")
        print("="*60)
        print(f"Sample count:              {stats['count']}")
        print(f"Average interval:          {stats['average_interval_ms']:.3f} ms")
        print(f"Publishing frequency:      {stats['frequency_hz']:.1f} Hz")
        print(f"Min interval:              {stats['min_interval_ms']:.3f} ms")
        print(f"Max interval:              {stats['max_interval_ms']:.3f} ms")
        print(f"Standard deviation:        {stats['std_dev']:.3f} ms")
        print("-"*60)
        
        # Analysis insights
        if stats['frequency_hz'] > 100:
            print("✅ High frequency publishing (>100Hz) - good for latency measurement")
        elif stats['frequency_hz'] > 50:
            print("⚠️  Medium frequency publishing (50-100Hz) - may affect measurement")
        else:
            print("❌ Low frequency publishing (<50Hz) - likely affects latency measurement")
            
        if stats['std_dev'] < 2.0:
            print("✅ Consistent publishing intervals - regular controller cycle")
        else:
            print("⚠️  Variable publishing intervals - irregular controller behavior")
            
        print("="*60 + "\n")

def main():
    rclpy.init()
    node = ControllerFrequencyAnalysis()

    print("Press Ctrl+C to stop analysis and see results...\n")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_analysis()
        rclpy.shutdown()

if __name__ == '__main__':
    main()