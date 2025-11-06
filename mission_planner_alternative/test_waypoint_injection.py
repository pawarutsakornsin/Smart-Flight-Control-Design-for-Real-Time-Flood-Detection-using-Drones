#!/usr/bin/env python3
"""
Simple test script for waypoint injection during active mission.
Run this WHILE the GPS mission planner is executing a mission.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from px4_msgs.msg import VehicleGlobalPosition
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import json
import time
import math

EARTH_RADIUS = 6371000.0

class WaypointInjectionTester(Node):
    def __init__(self):
        super().__init__('waypoint_injection_tester')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publisher for waypoint injection
        self.waypoint_pub = self.create_publisher(
            String,
            '/mission_planner/inject_waypoint',
            10
        )

        # Subscribe to GPS to get current position
        self.gps_sub = self.create_subscription(
            VehicleGlobalPosition,
            '/fmu/out/vehicle_global_position',
            self.gps_callback,
            qos_profile
        )

        self.current_lat = None
        self.current_lon = None
        self.current_alt = None

        print("\n" + "="*60)
        print("Waypoint Injection Test Script")
        print("="*60)
        print("Waiting for GPS position...")

    def gps_callback(self, msg):
        self.current_lat = msg.lat
        self.current_lon = msg.lon
        self.current_alt = msg.alt

    def offset_gps(self, lat, lon, north_m, east_m):
        """Calculate GPS coordinate offset by meters"""
        lat_offset = north_m / EARTH_RADIUS
        new_lat = lat + math.degrees(lat_offset)

        lon_offset = east_m / (EARTH_RADIUS * math.cos(math.radians(lat)))
        new_lon = lon + math.degrees(lon_offset)

        return new_lat, new_lon

    def inject_offset_waypoint(self, north_m, east_m, alt_agl, position='next'):
        """Inject a waypoint using offset from current position"""
        if self.current_lat is None:
            print("❌ No GPS position available yet")
            return False

        # Calculate target GPS coordinates
        target_lat, target_lon = self.offset_gps(self.current_lat, self.current_lon, north_m, east_m)
        target_alt = self.current_alt + alt_agl

        # Create injection message
        data = {
            "type": "single",
            "position": position,
            "waypoint": {
                "lat": target_lat,
                "lon": target_lon,
                "alt": target_alt
            }
        }

        # Publish
        msg = String()
        msg.data = json.dumps(data)
        self.waypoint_pub.publish(msg)

        print(f"✓ Injected waypoint:")
        print(f"    Offset: {north_m:+.1f}m N, {east_m:+.1f}m E, {alt_agl:+.1f}m AGL")
        print(f"    GPS: ({target_lat:.7f}, {target_lon:.7f}, {target_alt:.1f}m MSL)")
        print(f"    Position: '{position}'")

        return True

    def inject_gps_waypoint(self, lat, lon, alt_msl, position='next'):
        """Inject a waypoint using absolute GPS coordinates"""
        data = {
            "type": "single",
            "position": position,
            "waypoint": {
                "lat": lat,
                "lon": lon,
                "alt": alt_msl
            }
        }

        msg = String()
        msg.data = json.dumps(data)
        self.waypoint_pub.publish(msg)

        print(f"✓ Injected GPS waypoint:")
        print(f"    GPS: ({lat:.7f}, {lon:.7f}, {alt_msl:.1f}m MSL)")
        print(f"    Position: '{position}'")

        return True

    def run_test_sequence(self):
        """Run automated test sequence"""
        print("\n" + "="*60)
        print("Starting automated test sequence...")
        print("="*60)

        # Wait for GPS
        print("\n[1/5] Waiting for GPS lock...")
        while self.current_lat is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(0.1)

        print(f"✓ GPS locked: ({self.current_lat:.7f}, {self.current_lon:.7f}, {self.current_alt:.1f}m MSL)")

        # Test 1: Inject waypoint to the north
        print("\n[2/5] Test 1: Inject waypoint 20m NORTH at +5m altitude...")
        time.sleep(2)
        self.inject_offset_waypoint(north_m=20, east_m=0, alt_agl=5, position='next')

        # Test 2: Inject waypoint to the east
        print("\n[3/5] Test 2: Inject waypoint 20m EAST at current altitude...")
        time.sleep(3)
        self.inject_offset_waypoint(north_m=0, east_m=20, alt_agl=0, position='next')

        # Test 3: Inject waypoint at end
        print("\n[4/5] Test 3: Inject waypoint at END of mission (10m up)...")
        time.sleep(3)
        self.inject_offset_waypoint(north_m=0, east_m=0, alt_agl=10, position='end')

        # Test 4: Inject waypoint back to current position
        print("\n[5/5] Test 4: Inject return waypoint to current position...")
        time.sleep(3)
        self.inject_offset_waypoint(north_m=0, east_m=0, alt_agl=0, position='end')

        print("\n" + "="*60)
        print("✓ Test sequence complete!")
        print("="*60)
        print("\nInjected waypoints should now be added to the mission.")
        print("Watch the GPS mission planner output for confirmation.")


def main():
    rclpy.init()
    node = WaypointInjectionTester()

    print("\nOptions:")
    print("  1 - Run automated test sequence")
    print("  2 - Interactive mode (inject custom waypoints)")
    print()

    choice = input("Select option [1]: ").strip() or "1"

    if choice == "1":
        # Automated test
        node.run_test_sequence()
        time.sleep(1)

    elif choice == "2":
        # Interactive mode
        print("\n" + "="*60)
        print("Interactive Waypoint Injection")
        print("="*60)

        # Wait for GPS
        print("\nWaiting for GPS lock...")
        while node.current_lat is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.1)

        print(f"✓ Current GPS: ({node.current_lat:.7f}, {node.current_lon:.7f}, {node.current_alt:.1f}m MSL)\n")

        while True:
            print("\nInject waypoint:")
            print("  [O]ffset from current position")
            print("  [G]PS absolute coordinates")
            print("  [Q]uit")

            cmd = input("\nCommand: ").strip().lower()

            if cmd == 'o':
                try:
                    north = float(input("  North offset (m): "))
                    east = float(input("  East offset (m): "))
                    alt = float(input("  Altitude offset AGL (m): "))
                    position = input("  Position (next/end) [next]: ").strip() or "next"

                    node.inject_offset_waypoint(north, east, alt, position)
                except ValueError:
                    print("❌ Invalid input")

            elif cmd == 'g':
                try:
                    lat = float(input("  Latitude: "))
                    lon = float(input("  Longitude: "))
                    alt = float(input("  Altitude MSL (m): "))
                    position = input("  Position (next/end) [next]: ").strip() or "next"

                    node.inject_gps_waypoint(lat, lon, alt, position)
                except ValueError:
                    print("❌ Invalid input")

            elif cmd == 'q':
                break

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
