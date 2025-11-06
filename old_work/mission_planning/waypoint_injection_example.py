#!/usr/bin/env python3
"""
Waypoint Injection Example Script
Demonstrates how to inject waypoints into the GPS Mission Planner from external scripts.
This can be used from inference scripts, object detection systems, or any other external source.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
import time
import argparse


class WaypointInjector:
    """Simple class for injecting waypoints via ROS2 or JSON file"""

    def __init__(self, use_ros=True):
        self.use_ros = use_ros
        self.node = None
        self.publisher = None

        if use_ros:
            rclpy.init()
            self.node = Node('waypoint_injector')
            self.publisher = self.node.create_publisher(
                String,
                '/mission_planner/inject_waypoint',
                10
            )
            time.sleep(0.5)  # Let publisher initialize

    def inject_single_waypoint(self, lat, lon, alt, time_s=10.0, position='end'):
        """
        Inject a single GPS waypoint.

        Args:
            lat: Latitude in degrees
            lon: Longitude in degrees
            alt: Altitude MSL in meters
            time_s: Expected time to reach waypoint
            position: 'end', 'next', or integer index
        """
        data = {
            "type": "single",
            "position": position,
            "waypoint": {
                "lat": lat,
                "lon": lon,
                "alt": alt,
                "time": time_s
            }
        }

        if self.use_ros:
            self._publish_ros(data)
        else:
            self._write_json_file(data)

        print(f"✅ Injected waypoint: ({lat:.7f}, {lon:.7f}, {alt:.1f}m) at position '{position}'")

    def inject_waypoint_offset(self, north_m, east_m, alt_agl, time_s=10.0, position='end'):
        """
        Inject a waypoint using offset from home position.

        Args:
            north_m: Meters north of home
            east_m: Meters east of home
            alt_agl: Altitude above ground level (meters)
            time_s: Expected time to reach waypoint
            position: 'end', 'next', or integer index
        """
        data = {
            "type": "offset",
            "position": position,
            "offset": {
                "north": north_m,
                "east": east_m,
                "alt_agl": alt_agl,
                "time": time_s
            }
        }

        if self.use_ros:
            self._publish_ros(data)
        else:
            self._write_json_file(data)

        print(f"✅ Injected offset waypoint: ({north_m:.1f}m N, {east_m:.1f}m E, {alt_agl:.1f}m AGL)")

    def inject_batch_waypoints(self, waypoints, position='end'):
        """
        Inject multiple waypoints at once.

        Args:
            waypoints: List of dicts with keys 'lat', 'lon', 'alt', 'time'
            position: 'end', 'next', or integer index
        """
        data = {
            "type": "batch",
            "position": position,
            "waypoints": waypoints
        }

        if self.use_ros:
            self._publish_ros(data)
        else:
            self._write_json_file(data)

        print(f"✅ Injected batch of {len(waypoints)} waypoints at position '{position}'")

    def _publish_ros(self, data):
        """Publish waypoint data via ROS2 topic"""
        msg = String()
        msg.data = json.dumps(data)
        self.publisher.publish(msg)
        time.sleep(0.1)  # Let message send

    def _write_json_file(self, data):
        """Write waypoint data to JSON file for file watcher"""
        filepath = '/tmp/mission_waypoints.json'
        with open(filepath, 'w') as f:
            json.dump(data, f, indent=2)
        print(f"📂 Written to {filepath}")

    def cleanup(self):
        """Clean up ROS2 resources"""
        if self.node:
            self.node.destroy_node()
            rclpy.shutdown()


def example_single_waypoint():
    """Example: Inject a single waypoint"""
    print("\n=== Example: Single Waypoint Injection ===")

    injector = WaypointInjector(use_ros=True)

    # Inject a waypoint at specific GPS coordinates
    injector.inject_single_waypoint(
        lat=37.7749,  # Example: San Francisco
        lon=-122.4194,
        alt=100.0,
        time_s=15.0,
        position='end'
    )

    injector.cleanup()


def example_offset_waypoint():
    """Example: Inject waypoint using offset from home"""
    print("\n=== Example: Offset Waypoint Injection ===")

    injector = WaypointInjector(use_ros=True)

    # Inject waypoint 50m north, 30m east at 20m altitude
    injector.inject_waypoint_offset(
        north_m=50.0,
        east_m=30.0,
        alt_agl=20.0,
        time_s=12.0,
        position='next'  # Insert after current waypoint
    )

    injector.cleanup()


def example_batch_injection():
    """Example: Inject multiple waypoints for object detection response"""
    print("\n=== Example: Batch Waypoint Injection ===")

    injector = WaypointInjector(use_ros=True)

    # Simulated object detection results
    # Drone detects objects and wants to investigate them
    detected_objects = [
        {"lat": 37.7750, "lon": -122.4195, "alt": 50.0, "time": 10.0},
        {"lat": 37.7751, "lon": -122.4196, "alt": 50.0, "time": 10.0},
        {"lat": 37.7752, "lon": -122.4197, "alt": 50.0, "time": 10.0},
    ]

    injector.inject_batch_waypoints(detected_objects, position='next')

    injector.cleanup()


def example_inference_integration():
    """
    Example: How an inference script would inject waypoints during mission.
    This simulates a real-time object detection system adding waypoints.
    """
    print("\n=== Example: Inference Script Integration ===")

    injector = WaypointInjector(use_ros=True)

    print("🔍 Simulating inference pipeline...")

    # Simulate inference loop
    for i in range(3):
        print(f"\n[Frame {i+1}] Running inference...")
        time.sleep(1)

        # Simulate detection: target found at offset location
        if i == 1:  # "Detect" something on second frame
            print("🎯 TARGET DETECTED! Injecting investigation waypoint...")

            # Add waypoint to investigate the detected object
            injector.inject_waypoint_offset(
                north_m=100.0,
                east_m=50.0,
                alt_agl=30.0,
                time_s=15.0,
                position='next'  # Go there after current waypoint
            )

    print("\n✅ Inference pipeline complete")
    injector.cleanup()


def example_json_file_method():
    """Example: Using JSON file instead of ROS2 (useful for non-ROS scripts)"""
    print("\n=== Example: JSON File Method ===")

    injector = WaypointInjector(use_ros=False)

    # Any script can write to the JSON file
    injector.inject_single_waypoint(
        lat=37.7753,
        lon=-122.4198,
        alt=75.0,
        time_s=12.0,
        position='end'
    )

    print("\n💡 The mission planner will automatically detect and load this waypoint!")


def interactive_injection():
    """Interactive mode for testing waypoint injection"""
    print("\n=== Interactive Waypoint Injection ===")

    injector = WaypointInjector(use_ros=True)

    print("\nCommands:")
    print("  1 - Inject single waypoint (GPS)")
    print("  2 - Inject offset waypoint")
    print("  3 - Inject batch waypoints")
    print("  q - Quit")

    try:
        while True:
            cmd = input("\nCommand: ").strip()

            if cmd == '1':
                lat = float(input("  Latitude: "))
                lon = float(input("  Longitude: "))
                alt = float(input("  Altitude MSL (m): "))
                time_s = float(input("  Time (s) [default 10]: ") or "10")
                position = input("  Position (end/next) [default end]: ") or "end"

                injector.inject_single_waypoint(lat, lon, alt, time_s, position)

            elif cmd == '2':
                north = float(input("  North offset (m): "))
                east = float(input("  East offset (m): "))
                alt = float(input("  Altitude AGL (m): "))
                time_s = float(input("  Time (s) [default 10]: ") or "10")
                position = input("  Position (end/next) [default end]: ") or "end"

                injector.inject_waypoint_offset(north, east, alt, time_s, position)

            elif cmd == '3':
                num = int(input("  Number of waypoints: "))
                waypoints = []
                for i in range(num):
                    print(f"\n  Waypoint {i+1}:")
                    lat = float(input("    Latitude: "))
                    lon = float(input("    Longitude: "))
                    alt = float(input("    Altitude MSL (m): "))
                    time_s = float(input("    Time (s) [default 10]: ") or "10")
                    waypoints.append({"lat": lat, "lon": lon, "alt": alt, "time": time_s})

                position = input("  Position (end/next) [default end]: ") or "end"
                injector.inject_batch_waypoints(waypoints, position)

            elif cmd == 'q':
                break

            else:
                print("❓ Unknown command")

    except KeyboardInterrupt:
        print("\n")
    finally:
        injector.cleanup()


def main():
    parser = argparse.ArgumentParser(description='Waypoint Injection Examples')
    parser.add_argument('--mode', type=str, default='menu',
                        choices=['menu', 'single', 'offset', 'batch', 'inference', 'json', 'interactive'],
                        help='Example mode to run')
    args = parser.parse_args()

    if args.mode == 'menu':
        print("\n🎯 Waypoint Injection Examples")
        print("=" * 50)
        print("1 - Single waypoint injection")
        print("2 - Offset waypoint injection")
        print("3 - Batch waypoint injection")
        print("4 - Inference integration example")
        print("5 - JSON file method")
        print("6 - Interactive mode")
        print("q - Quit")

        choice = input("\nSelect example: ").strip()

        if choice == '1':
            example_single_waypoint()
        elif choice == '2':
            example_offset_waypoint()
        elif choice == '3':
            example_batch_injection()
        elif choice == '4':
            example_inference_integration()
        elif choice == '5':
            example_json_file_method()
        elif choice == '6':
            interactive_injection()
        else:
            print("Invalid choice")

    elif args.mode == 'single':
        example_single_waypoint()
    elif args.mode == 'offset':
        example_offset_waypoint()
    elif args.mode == 'batch':
        example_batch_injection()
    elif args.mode == 'inference':
        example_inference_integration()
    elif args.mode == 'json':
        example_json_file_method()
    elif args.mode == 'interactive':
        interactive_injection()


if __name__ == "__main__":
    main()
