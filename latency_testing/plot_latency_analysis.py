#!/usr/bin/env python3
"""
Generate comprehensive latency analysis plots for ARM command measurements.
Creates multiple publication-quality graphs suitable for presentations.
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

        # Determine protocol name from filename or data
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


def plot_comparison_bar_chart(results, output_file='comparison_bar.png'):
    """Create bar chart comparing mean latencies with error bars"""
    protocols = []
    means = []
    stdevs = []
    colors_map = {
        'DDS': '#2E7D32',  # Green
        'MAVLink': '#1976D2',  # Blue
        'Hybrid': '#F57C00'  # Orange
    }
    colors = []

    for protocol in ['DDS', 'MAVLink', 'Hybrid']:
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            protocols.append(protocol)
            means.append(statistics.mean(latencies))
            stdevs.append(statistics.stdev(latencies))
            colors.append(colors_map.get(protocol, '#666666'))

    fig, ax = plt.subplots(figsize=(10, 6))

    x_pos = np.arange(len(protocols))
    bars = ax.bar(x_pos, means, yerr=stdevs, capsize=10,
                   color=colors, alpha=0.8, edgecolor='black', linewidth=1.5)

    # Add value labels on top of bars
    for i, (bar, mean, stdev) in enumerate(zip(bars, means, stdevs)):
        height = bar.get_height() + stdev
        ax.text(bar.get_x() + bar.get_width()/2., height + max(means) * 0.02,
                f'{mean:.2f} ms',
                ha='center', va='bottom', fontweight='bold', fontsize=11)

    ax.set_xlabel('Protocol', fontsize=14, fontweight='bold')
    ax.set_ylabel('Latency (ms)', fontsize=14, fontweight='bold')
    ax.set_title('ARM Command Latency Comparison\n(Mean ± Std Dev)',
                 fontsize=16, fontweight='bold', pad=20)
    ax.set_xticks(x_pos)
    ax.set_xticklabels(protocols, fontsize=12)
    ax.grid(axis='y', alpha=0.3, linestyle='--')
    ax.set_axisbelow(True)

    # Add sample size annotation
    for i, protocol in enumerate(protocols):
        n = len(results[protocol]['measurements'])
        ax.text(i, -max(means) * 0.08, f'n={n}',
                ha='center', fontsize=10, style='italic')

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def plot_box_plot(results, output_file='comparison_boxplot.png'):
    """Create box plot comparing latency distributions"""
    protocols = []
    latencies_list = []
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }
    colors = []

    for protocol in ['DDS', 'MAVLink', 'Hybrid']:
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            protocols.append(protocol)
            latencies_list.append(latencies)
            colors.append(colors_map.get(protocol, '#666666'))

    fig, ax = plt.subplots(figsize=(10, 6))

    bp = ax.boxplot(latencies_list, labels=protocols, patch_artist=True,
                     notch=True, showmeans=True,
                     meanprops=dict(marker='D', markerfacecolor='red',
                                   markeredgecolor='red', markersize=8),
                     medianprops=dict(color='black', linewidth=2),
                     boxprops=dict(linewidth=1.5),
                     whiskerprops=dict(linewidth=1.5),
                     capprops=dict(linewidth=1.5))

    # Color the boxes
    for patch, color in zip(bp['boxes'], colors):
        patch.set_facecolor(color)
        patch.set_alpha(0.7)

    ax.set_xlabel('Protocol', fontsize=14, fontweight='bold')
    ax.set_ylabel('Latency (ms)', fontsize=14, fontweight='bold')
    ax.set_title('ARM Command Latency Distribution\n(Box Plot with Mean and Median)',
                 fontsize=16, fontweight='bold', pad=20)
    ax.grid(axis='y', alpha=0.3, linestyle='--')
    ax.set_axisbelow(True)

    # Add legend for mean and median
    mean_patch = mpatches.Patch(color='red', label='Mean (◆)')
    median_patch = mpatches.Patch(color='black', label='Median (—)')
    ax.legend(handles=[mean_patch, median_patch], loc='upper right', fontsize=10)

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def plot_time_series(results, output_file='time_series.png'):
    """Plot latency over time for each protocol"""
    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True)

    protocols_order = ['DDS', 'MAVLink', 'Hybrid']
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }

    for idx, protocol in enumerate(protocols_order):
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]
            test_numbers = list(range(1, len(latencies) + 1))

            ax = axes[idx]
            ax.plot(test_numbers, latencies, marker='o', markersize=4,
                   color=colors_map[protocol], linewidth=1.5, alpha=0.7)

            # Add mean line
            mean_val = statistics.mean(latencies)
            ax.axhline(y=mean_val, color='red', linestyle='--',
                      linewidth=2, alpha=0.8, label=f'Mean: {mean_val:.2f} ms')

            ax.set_ylabel('Latency (ms)', fontsize=12, fontweight='bold')
            ax.set_title(f'{protocol} Protocol', fontsize=13, fontweight='bold')
            ax.grid(True, alpha=0.3, linestyle='--')
            ax.legend(loc='upper right', fontsize=10)
            ax.set_axisbelow(True)

    axes[-1].set_xlabel('Test Number', fontsize=12, fontweight='bold')
    fig.suptitle('ARM Command Latency Over Time',
                 fontsize=16, fontweight='bold', y=0.995)

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def plot_histogram(results, output_file='histogram.png'):
    """Create histogram comparing latency distributions"""
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), sharey=True)

    protocols_order = ['DDS', 'MAVLink', 'Hybrid']
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }

    for idx, protocol in enumerate(protocols_order):
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            ax = axes[idx]
            n, bins, patches = ax.hist(latencies, bins=20,
                                       color=colors_map[protocol],
                                       alpha=0.7, edgecolor='black', linewidth=1.2)

            # Add statistics text
            mean_val = statistics.mean(latencies)
            median_val = statistics.median(latencies)

            textstr = f'Mean: {mean_val:.2f} ms\nMedian: {median_val:.2f} ms'
            ax.text(0.98, 0.97, textstr, transform=ax.transAxes,
                   verticalalignment='top', horizontalalignment='right',
                   bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8),
                   fontsize=10, fontweight='bold')

            ax.set_xlabel('Latency (ms)', fontsize=12, fontweight='bold')
            if idx == 0:
                ax.set_ylabel('Frequency', fontsize=12, fontweight='bold')
            ax.set_title(f'{protocol}', fontsize=13, fontweight='bold')
            ax.grid(axis='y', alpha=0.3, linestyle='--')
            ax.set_axisbelow(True)

    fig.suptitle('Latency Distribution Histograms',
                 fontsize=16, fontweight='bold', y=1.02)

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def plot_cdf(results, output_file='cdf.png'):
    """Plot cumulative distribution function for all protocols"""
    fig, ax = plt.subplots(figsize=(10, 6))

    protocols_order = ['DDS', 'MAVLink', 'Hybrid']
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }
    line_styles = {
        'DDS': '-',
        'MAVLink': '--',
        'Hybrid': '-.'
    }

    for protocol in protocols_order:
        if protocol in results:
            data = results[protocol]
            latencies = sorted([m['latency_ms'] for m in data['measurements']])

            # Calculate CDF
            y = np.arange(1, len(latencies) + 1) / len(latencies) * 100

            ax.plot(latencies, y, label=protocol,
                   color=colors_map[protocol],
                   linestyle=line_styles[protocol],
                   linewidth=2.5, alpha=0.8)

    ax.set_xlabel('Latency (ms)', fontsize=14, fontweight='bold')
    ax.set_ylabel('Cumulative Probability (%)', fontsize=14, fontweight='bold')
    ax.set_title('Cumulative Distribution Function (CDF)\nARM Command Latency',
                 fontsize=16, fontweight='bold', pad=20)
    ax.grid(True, alpha=0.3, linestyle='--')
    ax.legend(fontsize=12, loc='lower right')
    ax.set_axisbelow(True)

    # Add reference lines for 50th and 95th percentile
    ax.axhline(y=50, color='gray', linestyle=':', linewidth=1, alpha=0.5)
    ax.axhline(y=95, color='gray', linestyle=':', linewidth=1, alpha=0.5)
    ax.text(ax.get_xlim()[1] * 0.02, 52, '50th percentile',
            fontsize=9, style='italic', color='gray')
    ax.text(ax.get_xlim()[1] * 0.02, 97, '95th percentile',
            fontsize=9, style='italic', color='gray')

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def plot_statistics_table(results, output_file='statistics_table.png'):
    """Create a visual statistics table"""
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.axis('tight')
    ax.axis('off')

    # Prepare data
    protocols = []
    table_data = []

    for protocol in ['DDS', 'MAVLink', 'Hybrid']:
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            protocols.append(protocol)
            table_data.append([
                protocol,
                len(latencies),
                f"{statistics.mean(latencies):.3f}",
                f"{statistics.median(latencies):.3f}",
                f"{min(latencies):.3f}",
                f"{max(latencies):.3f}",
                f"{statistics.stdev(latencies):.3f}"
            ])

    # Create table
    headers = ['Protocol', 'Samples', 'Mean (ms)', 'Median (ms)',
               'Min (ms)', 'Max (ms)', 'Std Dev (ms)']

    table = ax.table(cellText=table_data, colLabels=headers,
                    cellLoc='center', loc='center',
                    colColours=['#4472C4'] * len(headers))

    table.auto_set_font_size(False)
    table.set_fontsize(11)
    table.scale(1, 2.5)

    # Style header
    for i in range(len(headers)):
        cell = table[(0, i)]
        cell.set_text_props(weight='bold', color='white')
        cell.set_facecolor('#4472C4')

    # Color rows
    colors = ['#E8F4F8', '#FFFFFF']
    for i, row in enumerate(table_data, 1):
        for j in range(len(headers)):
            cell = table[(i, j)]
            cell.set_facecolor(colors[i % 2])
            if j == 0:  # Protocol name
                cell.set_text_props(weight='bold')

    plt.title('ARM Command Latency - Statistical Summary',
              fontsize=16, fontweight='bold', pad=20)

    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def plot_violin_plot(results, output_file='violin_plot.png'):
    """Create violin plot showing distribution shape"""
    protocols = []
    latencies_list = []
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }
    colors = []

    for protocol in ['DDS', 'MAVLink', 'Hybrid']:
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            protocols.append(protocol)
            latencies_list.append(latencies)
            colors.append(colors_map.get(protocol, '#666666'))

    fig, ax = plt.subplots(figsize=(10, 6))

    parts = ax.violinplot(latencies_list, positions=range(len(protocols)),
                          showmeans=True, showmedians=True, showextrema=True)

    # Color the violins
    for i, pc in enumerate(parts['bodies']):
        pc.set_facecolor(colors[i])
        pc.set_alpha(0.7)
        pc.set_edgecolor('black')
        pc.set_linewidth(1.5)

    # Style the other parts
    for partname in ('cbars', 'cmins', 'cmaxes', 'cmedians', 'cmeans'):
        if partname in parts:
            vp = parts[partname]
            vp.set_edgecolor('black')
            vp.set_linewidth(1.5)

    ax.set_xticks(range(len(protocols)))
    ax.set_xticklabels(protocols, fontsize=12)
    ax.set_xlabel('Protocol', fontsize=14, fontweight='bold')
    ax.set_ylabel('Latency (ms)', fontsize=14, fontweight='bold')
    ax.set_title('ARM Command Latency Distribution\n(Violin Plot)',
                 fontsize=16, fontweight='bold', pad=20)
    ax.grid(axis='y', alpha=0.3, linestyle='--')
    ax.set_axisbelow(True)

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def plot_percentile_comparison(results, output_file='percentile_comparison.png'):
    """Plot percentile comparison across protocols"""
    fig, ax = plt.subplots(figsize=(10, 6))

    protocols_order = ['DDS', 'MAVLink', 'Hybrid']
    colors_map = {
        'DDS': '#2E7D32',
        'MAVLink': '#1976D2',
        'Hybrid': '#F57C00'
    }

    percentiles = [50, 75, 90, 95, 99]
    x = np.arange(len(percentiles))
    width = 0.25

    for idx, protocol in enumerate(protocols_order):
        if protocol in results:
            data = results[protocol]
            latencies = [m['latency_ms'] for m in data['measurements']]

            percentile_values = [np.percentile(latencies, p) for p in percentiles]

            offset = (idx - 1) * width
            bars = ax.bar(x + offset, percentile_values, width,
                         label=protocol, color=colors_map[protocol],
                         alpha=0.8, edgecolor='black', linewidth=1.2)

            # Add value labels
            for bar, val in zip(bars, percentile_values):
                height = bar.get_height()
                ax.text(bar.get_x() + bar.get_width()/2., height,
                       f'{val:.1f}',
                       ha='center', va='bottom', fontsize=8, rotation=0)

    ax.set_xlabel('Percentile', fontsize=14, fontweight='bold')
    ax.set_ylabel('Latency (ms)', fontsize=14, fontweight='bold')
    ax.set_title('Latency Percentile Comparison',
                 fontsize=16, fontweight='bold', pad=20)
    ax.set_xticks(x)
    ax.set_xticklabels([f'{p}th' for p in percentiles])
    ax.legend(fontsize=11, loc='upper left')
    ax.grid(axis='y', alpha=0.3, linestyle='--')
    ax.set_axisbelow(True)

    plt.tight_layout()
    plt.savefig(output_file, dpi=300, bbox_inches='tight')
    print(f"✓ Saved: {output_file}")
    plt.close()


def main():
    parser = argparse.ArgumentParser(
        description='Generate comprehensive latency analysis plots'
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
    parser.add_argument(
        '--plots',
        type=str,
        nargs='+',
        choices=['all', 'bar', 'box', 'time', 'hist', 'cdf', 'table', 'violin', 'percentile'],
        default=['all'],
        help='Which plots to generate (default: all)'
    )

    args = parser.parse_args()

    # Load JSON files
    print(f"Loading JSON files from: {args.directory}")
    results = load_json_files(args.directory)

    if not results:
        print("Error: No JSON files found!")
        sys.exit(1)

    print(f"Found {len(results)} protocol(s):")
    for protocol, data in results.items():
        print(f"  - {protocol}: {len(data['measurements'])} measurements")

    # Create output directory
    output_dir = Path(args.output_dir)
    output_dir.mkdir(exist_ok=True)
    print(f"\nCreating plots in: {output_dir}/")

    # Determine which plots to generate
    plot_all = 'all' in args.plots

    # Generate plots
    print("\nGenerating plots...")

    if plot_all or 'bar' in args.plots:
        plot_comparison_bar_chart(results, output_dir / 'comparison_bar.png')

    if plot_all or 'box' in args.plots:
        plot_box_plot(results, output_dir / 'comparison_boxplot.png')

    if plot_all or 'time' in args.plots:
        plot_time_series(results, output_dir / 'time_series.png')

    if plot_all or 'hist' in args.plots:
        plot_histogram(results, output_dir / 'histogram.png')

    if plot_all or 'cdf' in args.plots:
        plot_cdf(results, output_dir / 'cdf.png')

    if plot_all or 'table' in args.plots:
        plot_statistics_table(results, output_dir / 'statistics_table.png')

    if plot_all or 'violin' in args.plots:
        plot_violin_plot(results, output_dir / 'violin_plot.png')

    if plot_all or 'percentile' in args.plots:
        plot_percentile_comparison(results, output_dir / 'percentile_comparison.png')

    print(f"\n✓ All plots generated successfully in: {output_dir}/")
    print("\nGenerated plots:")
    print("  1. comparison_bar.png        - Bar chart with error bars")
    print("  2. comparison_boxplot.png    - Box plot showing distributions")
    print("  3. time_series.png           - Latency over time for each protocol")
    print("  4. histogram.png             - Distribution histograms")
    print("  5. cdf.png                   - Cumulative distribution functions")
    print("  6. statistics_table.png      - Visual statistics table")
    print("  7. violin_plot.png           - Violin plot showing distribution shape")
    print("  8. percentile_comparison.png - Percentile comparison across protocols")


if __name__ == '__main__':
    main()
