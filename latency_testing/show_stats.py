#!/usr/bin/env python3
"""
Quick statistics viewer for ARM latency measurements.
Displays key metrics in terminal for quick reference.
"""

import json
import statistics
from pathlib import Path
import sys


def load_json_files(directory):
    """Load all JSON files from directory"""
    results = {}

    json_files = list(Path(directory).glob("*.json"))

    for json_file in json_files:
        with open(json_file, 'r') as f:
            data = json.load(f)

        if 'dds' in json_file.name.lower():
            protocol = 'DDS'
        elif 'mavproxy' in json_file.name.lower() or 'mavlink' in json_file.name.lower():
            protocol = 'MAVLink'
        elif 'hybrid' in json_file.name.lower():
            protocol = 'Hybrid'
        else:
            protocol = json_file.stem

        results[protocol] = data

    return results


def print_statistics(results):
    """Print formatted statistics"""

    print("\n" + "="*80)
    print("ARM COMMAND LATENCY ANALYSIS - PHYSICAL HARDWARE")
    print("="*80)

    for protocol in ['DDS', 'MAVLink', 'Hybrid']:
        if protocol not in results:
            continue

        data = results[protocol]
        latencies = [m['latency_ms'] for m in data['measurements']]

        print(f"\n{protocol} PROTOCOL:")
        print("-" * 40)
        print(f"  Samples:         {len(latencies)}")
        print(f"  Mean:            {statistics.mean(latencies):7.3f} ms")
        print(f"  Median:          {statistics.median(latencies):7.3f} ms")
        print(f"  Std Dev:         {statistics.stdev(latencies):7.3f} ms")
        print(f"  Min:             {min(latencies):7.3f} ms")
        print(f"  Max:             {max(latencies):7.3f} ms")
        print(f"  Range:           {max(latencies) - min(latencies):7.3f} ms")
        print(f"  95th percentile: {sorted(latencies)[int(len(latencies)*0.95)]:7.3f} ms")
        print(f"  99th percentile: {sorted(latencies)[int(len(latencies)*0.99)]:7.3f} ms")

    print("\n" + "="*80)
    print("COMPARISON SUMMARY")
    print("="*80)

    # Find fastest
    fastest = None
    fastest_mean = float('inf')

    for protocol in ['DDS', 'MAVLink', 'Hybrid']:
        if protocol in results:
            latencies = [m['latency_ms'] for m in results[protocol]['measurements']]
            mean = statistics.mean(latencies)
            if mean < fastest_mean:
                fastest_mean = mean
                fastest = protocol

    print(f"\nFastest Protocol:    {fastest} ({fastest_mean:.3f} ms mean)")

    # Compare to others
    if fastest and len(results) > 1:
        print("\nImprovement vs others:")
        for protocol in ['DDS', 'MAVLink', 'Hybrid']:
            if protocol in results and protocol != fastest:
                latencies = [m['latency_ms'] for m in results[protocol]['measurements']]
                mean = statistics.mean(latencies)
                improvement = ((mean - fastest_mean) / fastest_mean) * 100
                speedup = mean / fastest_mean
                print(f"  vs {protocol:10} {speedup:.2f}x faster ({improvement:+.1f}%)")

    print("\n" + "="*80 + "\n")


def main():
    directory = sys.argv[1] if len(sys.argv) > 1 else '.'

    results = load_json_files(directory)

    if not results:
        print("Error: No JSON files found!")
        sys.exit(1)

    print_statistics(results)


if __name__ == '__main__':
    main()
