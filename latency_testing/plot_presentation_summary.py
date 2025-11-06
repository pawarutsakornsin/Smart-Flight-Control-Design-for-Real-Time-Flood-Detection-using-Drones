#!/usr/bin/env python3
"""
Generate a single comprehensive summary plot for presentations.
Creates a 2x2 grid with the most important comparisons.
"""

import json
import argparse
import statistics
from pathlib import Path
import sys

try:
    import matplotlib.pyplot as plt
    import matplotlib.patches as mpatches
    import numpy as np
except ImportError:
    print("Error: matplotlib and numpy are required. Install them with:")
    print("  pip install matplotlib numpy")
    sys.exit(1)


def load_json_files(directory):
    """Load all JSON files from directory"""
    results = {}

    json_files = list(Path(directory).glob("*.json"))

    for json_file in json_files:
        with open(json_file, 'r') as f:
            data = json.load(f)

        # Determine protocol name from filename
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


def create_summary_plot(results, output_file='presentation_summary.png'):
    """Create comprehensive 2x2 summary plot"""

    fig = plt.figure(figsize=(16, 10))
    gs = fig.add_gridspec(2, 2, hspace=0.3, wspace=0.25)

    protocols_order = ['DDS', 'MAVLink', 'Hybrid']
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }

    # Prepare data
    protocols = []
    means = []
    stdevs = []
    latencies_list = []
    colors = []

    for protocol in protocols_order:
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            protocols.append(protocol)
            means.append(statistics.mean(latencies))
            stdevs.append(statistics.stdev(latencies))
            latencies_list.append(latencies)
            colors.append(colors_map[protocol])

    # === PLOT 1: Bar Chart with Error Bars ===
    ax1 = fig.add_subplot(gs[0, 0])
    x_pos = np.arange(len(protocols))
    bars = ax1.bar(x_pos, means, yerr=stdevs, capsize=8,
                   color=colors, alpha=0.8, edgecolor='black', linewidth=1.5)

    for i, (bar, mean, stdev) in enumerate(zip(bars, means, stdevs)):
        height = bar.get_height() + stdev
        ax1.text(bar.get_x() + bar.get_width()/2., height + max(means) * 0.02,
                f'{mean:.2f}',
                ha='center', va='bottom', fontweight='bold', fontsize=10)

    ax1.set_ylabel('Latency (ms)', fontsize=12, fontweight='bold')
    ax1.set_title('Mean Latency Comparison', fontsize=13, fontweight='bold')
    ax1.set_xticks(x_pos)
    ax1.set_xticklabels(protocols, fontsize=11)
    ax1.grid(axis='y', alpha=0.3, linestyle='--')
    ax1.set_axisbelow(True)

    # === PLOT 2: Box Plot ===
    ax2 = fig.add_subplot(gs[0, 1])
    bp = ax2.boxplot(latencies_list, labels=protocols, patch_artist=True,
                     notch=True, showmeans=True,
                     meanprops=dict(marker='D', markerfacecolor='red',
                                   markeredgecolor='red', markersize=6),
                     medianprops=dict(color='black', linewidth=2),
                     boxprops=dict(linewidth=1.5))

    for patch, color in zip(bp['boxes'], colors):
        patch.set_facecolor(color)
        patch.set_alpha(0.7)

    ax2.set_ylabel('Latency (ms)', fontsize=12, fontweight='bold')
    ax2.set_title('Distribution Comparison', fontsize=13, fontweight='bold')
    ax2.grid(axis='y', alpha=0.3, linestyle='--')
    ax2.set_axisbelow(True)

    # === PLOT 3: CDF ===
    ax3 = fig.add_subplot(gs[1, 0])
    line_styles = {
        'DDS': '-',
        'MAVLink': '--',
        'Hybrid': '-.'
    }

    for protocol in protocols_order:
        if protocol in results:
            data = results[protocol]
            latencies = sorted([m['latency_ms'] for m in data['measurements']])
            y = np.arange(1, len(latencies) + 1) / len(latencies) * 100

            ax3.plot(latencies, y, label=protocol,
                    color=colors_map[protocol],
                    linestyle=line_styles[protocol],
                    linewidth=2.5, alpha=0.8)

    ax3.axhline(y=50, color='gray', linestyle=':', linewidth=1, alpha=0.5)
    ax3.axhline(y=95, color='gray', linestyle=':', linewidth=1, alpha=0.5)
    ax3.set_xlabel('Latency (ms)', fontsize=12, fontweight='bold')
    ax3.set_ylabel('Cumulative Probability (%)', fontsize=12, fontweight='bold')
    ax3.set_title('Cumulative Distribution (CDF)', fontsize=13, fontweight='bold')
    ax3.grid(True, alpha=0.3, linestyle='--')
    ax3.legend(fontsize=10, loc='lower right')
    ax3.set_axisbelow(True)

    # === PLOT 4: Statistics Table ===
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.axis('tight')
    ax4.axis('off')

    table_data = []
    for protocol in protocols_order:
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            table_data.append([
                protocol,
                f"{statistics.mean(latencies):.2f}",
                f"{statistics.median(latencies):.2f}",
                f"{min(latencies):.2f}",
                f"{max(latencies):.2f}",
                f"{statistics.stdev(latencies):.2f}"
            ])

    headers = ['Protocol', 'Mean', 'Median', 'Min', 'Max', 'StdDev']

    table = ax4.table(cellText=table_data, colLabels=headers,
                     cellLoc='center', loc='center',
                     colColours=['#4472C4'] * len(headers))

    table.auto_set_font_size(False)
    table.set_fontsize(10)
    table.scale(1, 2.2)

    # Style header
    for i in range(len(headers)):
        cell = table[(0, i)]
        cell.set_text_props(weight='bold', color='white')
        cell.set_facecolor('#4472C4')

    # Color rows
    row_colors = ['#E8F4F8', '#FFFFFF', '#F0F0F0']
    for i, row in enumerate(table_data, 1):
        for j in range(len(headers)):
            cell = table[(i, j)]
            cell.set_facecolor(row_colors[i-1])
            if j == 0:
                cell.set_text_props(weight='bold')

    ax4.set_title('Statistical Summary (ms)', fontsize=13, fontweight='bold', pad=10)

    # Overall title
    fig.suptitle('ARM Command Latency Analysis - Physical Hardware Test',
                 fontsize=18, fontweight='bold', y=0.98)

    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def create_simple_comparison(results, output_file='simple_comparison.png'):
    """Create simple side-by-side comparison for presentations"""

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))

    protocols_order = ['DDS', 'MAVLink', 'Hybrid']
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }

    protocols = []
    means = []
    stdevs = []
    latencies_list = []
    colors = []

    for protocol in protocols_order:
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            protocols.append(protocol)
            means.append(statistics.mean(latencies))
            stdevs.append(statistics.stdev(latencies))
            latencies_list.append(latencies)
            colors.append(colors_map[protocol])

    # Bar chart
    x_pos = np.arange(len(protocols))
    bars = ax1.bar(x_pos, means, yerr=stdevs, capsize=10,
                   color=colors, alpha=0.8, edgecolor='black', linewidth=2)

    for bar, mean in zip(bars, means):
        height = bar.get_height()
        ax1.text(bar.get_x() + bar.get_width()/2., height + max(means) * 0.05,
                f'{mean:.2f} ms',
                ha='center', va='bottom', fontweight='bold', fontsize=13)

    ax1.set_ylabel('Latency (ms)', fontsize=14, fontweight='bold')
    ax1.set_title('Mean Latency (± Std Dev)', fontsize=15, fontweight='bold')
    ax1.set_xticks(x_pos)
    ax1.set_xticklabels(protocols, fontsize=13)
    ax1.grid(axis='y', alpha=0.3, linestyle='--')
    ax1.set_axisbelow(True)

    # Box plot
    bp = ax2.boxplot(latencies_list, labels=protocols, patch_artist=True,
                     notch=True, showmeans=True,
                     meanprops=dict(marker='D', markerfacecolor='red',
                                   markeredgecolor='red', markersize=8),
                     medianprops=dict(color='black', linewidth=2.5),
                     boxprops=dict(linewidth=2))

    for patch, color in zip(bp['boxes'], colors):
        patch.set_facecolor(color)
        patch.set_alpha(0.7)

    ax2.set_ylabel('Latency (ms)', fontsize=14, fontweight='bold')
    ax2.set_title('Distribution', fontsize=15, fontweight='bold')
    ax2.set_xticklabels(protocols, fontsize=13)
    ax2.grid(axis='y', alpha=0.3, linestyle='--')
    ax2.set_axisbelow(True)

    fig.suptitle('ARM Command Latency Comparison',
                 fontsize=17, fontweight='bold')

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def main():
    parser = argparse.ArgumentParser(
        description='Generate presentation-ready summary plots'
    )
    parser.add_argument(
        '-d', '--directory',
        type=str,
        default='.',
        help='Directory containing JSON files (default: current directory)'
    )
    parser.add_argument(
        '-o', '--output-dir',
        type=str,
        default='plots',
        help='Output directory for plots (default: plots/)'
    )

    args = parser.parse_args()

    # Load JSON files
    print(f"Loading JSON files from: {args.directory}")
    results = load_json_files(args.directory)

    if not results:
        print("Error: No JSON files found!")
        sys.exit(1)

    print(f"Found {len(results)} protocol(s)")

    # Create output directory
    output_dir = Path(args.output_dir)
    output_dir.mkdir(exist_ok=True)

    print("\nGenerating presentation plots...")

    create_summary_plot(results, output_dir / 'presentation_summary.png')
    create_simple_comparison(results, output_dir / 'simple_comparison.png')

    print(f"\n✓ Presentation plots generated in: {output_dir}/")
    print("\nGenerated plots:")
    print("  • presentation_summary.png - Comprehensive 2x2 summary (recommended)")
    print("  • simple_comparison.png    - Simple side-by-side comparison")


if __name__ == '__main__':
    main()
