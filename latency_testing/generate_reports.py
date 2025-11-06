#!/usr/bin/env python3
"""
Generate all analysis reports (Excel + Plots) from existing JSON files.
Use this script to regenerate reports without re-running the tests.
"""

import subprocess
import sys
from datetime import datetime
from pathlib import Path
import argparse


class Colors:
    """Terminal colors for output"""
    RED = '\033[0;31m'
    GREEN = '\033[0;32m'
    YELLOW = '\033[1;33m'
    BLUE = '\033[0;34m'
    BOLD = '\033[1m'
    NC = '\033[0m'  # No Color


def log(msg, color=Colors.GREEN):
    """Print log message with timestamp"""
    timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    print(f"{color}[{timestamp}]{Colors.NC} {msg}")


def log_error(msg):
    """Print error message"""
    log(f"ERROR: {msg}", Colors.RED)


def log_info(msg):
    """Print info message"""
    log(f"INFO: {msg}", Colors.BLUE)


def check_json_files(directory):
    """Check if JSON files exist in directory"""
    json_files = list(Path(directory).glob("*.json"))
    return len(json_files) > 0, json_files


def run_command(cmd, description):
    """Run a command and display output"""
    log_info(description)
    try:
        result = subprocess.run(
            cmd,
            capture_output=True,
            text=True
        )

        # Print output
        if result.stdout:
            print(result.stdout)

        if result.returncode != 0:
            log_error(f"Command failed with exit code {result.returncode}")
            if result.stderr:
                print(result.stderr)
            return False

        return True

    except Exception as e:
        log_error(f"Command failed: {e}")
        return False


def generate_reports(data_dir, output_dir=None, generate_all=True,
                    generate_excel=False, generate_plots=False,
                    generate_presentation=False, generate_stats=False):
    """Generate all reports from JSON files"""

    data_dir = Path(data_dir)

    # Check if directory exists
    if not data_dir.exists():
        log_error(f"Directory not found: {data_dir}")
        return False

    # Check for JSON files
    has_json, json_files = check_json_files(data_dir)
    if not has_json:
        log_error(f"No JSON files found in {data_dir}")
        return False

    log(f"Found {len(json_files)} JSON file(s):")
    for jf in json_files:
        print(f"  • {jf.name}")

    # Set output directory
    if output_dir:
        output_dir = Path(output_dir)
    else:
        output_dir = data_dir

    output_dir.mkdir(exist_ok=True)

    print()
    print("=" * 80)
    print("           GENERATING ANALYSIS REPORTS")
    print("=" * 80)
    print()
    print(f"Data directory:   {data_dir}")
    print(f"Output directory: {output_dir}")
    print()
    print("=" * 80)
    print()

    success = True

    # Determine what to generate
    if generate_all:
        do_excel = True
        do_plots = True
        do_presentation = True
        do_stats = True
    else:
        do_excel = generate_excel
        do_plots = generate_plots
        do_presentation = generate_presentation
        do_stats = generate_stats

    # Generate Excel spreadsheet
    if do_excel:
        print()
        log("========== Generating Excel Spreadsheet ==========")
        print()

        excel_file = output_dir / 'latency_results.xlsx'
        cmd = [
            'python3', 'json_to_excel.py',
            '-d', str(data_dir),
            '-o', str(excel_file)
        ]

        if not run_command(cmd, "Creating Excel file..."):
            log_error("Failed to generate Excel file")
            success = False
        else:
            log(f"✓ Excel file saved: {excel_file}")

    # Generate all analysis plots
    if do_plots:
        print()
        log("========== Generating Analysis Plots ==========")
        print()

        plots_dir = output_dir / 'plots'
        plots_dir.mkdir(exist_ok=True)

        cmd = [
            'python3', 'plot_latency_analysis.py',
            '-d', str(data_dir),
            '-o', str(plots_dir)
        ]

        if not run_command(cmd, "Generating comprehensive plots..."):
            log_error("Failed to generate plots")
            success = False
        else:
            log(f"✓ Plots saved to: {plots_dir}")

    # Generate presentation plots
    if do_presentation:
        print()
        log("========== Generating Presentation Plots ==========")
        print()

        plots_dir = output_dir / 'plots'
        plots_dir.mkdir(exist_ok=True)

        cmd = [
            'python3', 'plot_presentation_summary.py',
            '-d', str(data_dir),
            '-o', str(plots_dir)
        ]

        if not run_command(cmd, "Generating presentation plots..."):
            log_error("Failed to generate presentation plots")
            success = False
        else:
            log(f"✓ Presentation plots saved to: {plots_dir}")

    # Generate statistics summary
    if do_stats:
        print()
        log("========== Generating Statistics Summary ==========")
        print()

        stats_file = output_dir / 'statistics_summary.txt'
        cmd = ['python3', 'show_stats.py', str(data_dir)]

        try:
            result = subprocess.run(cmd, capture_output=True, text=True)

            # Display stats in terminal
            print(result.stdout)

            # Save to file
            with open(stats_file, 'w') as f:
                f.write(result.stdout)

            log(f"✓ Statistics saved to: {stats_file}")

        except Exception as e:
            log_error(f"Failed to generate statistics: {e}")
            success = False

    # Summary
    print()
    print("=" * 80)
    if success:
        log("✓✓✓ ALL REPORTS GENERATED SUCCESSFULLY ✓✓✓")
    else:
        log_error("Some reports failed to generate")
    print("=" * 80)
    print()

    if success:
        print("Generated files:")
        if do_excel:
            print(f"  • {output_dir}/latency_results.xlsx")
        if do_plots or do_presentation:
            print(f"  • {output_dir}/plots/")
            if do_plots:
                print("      - comparison_bar.png")
                print("      - comparison_boxplot.png")
                print("      - time_series.png")
                print("      - histogram.png")
                print("      - cdf.png")
                print("      - statistics_table.png")
                print("      - violin_plot.png")
                print("      - percentile_comparison.png")
            if do_presentation:
                print("      - presentation_summary.png")
                print("      - simple_comparison.png")
        if do_stats:
            print(f"  • {output_dir}/statistics_summary.txt")
        print()

    return success


def main():
    parser = argparse.ArgumentParser(
        description='Generate analysis reports from JSON measurement files',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Generate all reports (default)
  python3 generate_reports.py results_20251103_164643/

  # Generate only Excel file
  python3 generate_reports.py results_20251103_164643/ --excel-only

  # Generate only plots
  python3 generate_reports.py results_20251103_164643/ --plots-only

  # Generate specific combination
  python3 generate_reports.py results_20251103_164643/ --excel --presentation

  # Specify output directory
  python3 generate_reports.py results_20251103_164643/ -o my_output/

  # Use current directory
  python3 generate_reports.py .
        """
    )

    parser.add_argument(
        'data_dir',
        type=str,
        help='Directory containing JSON measurement files'
    )

    parser.add_argument(
        '-o', '--output-dir',
        type=str,
        help='Output directory (default: same as data_dir)'
    )

    # Options for selective generation
    parser.add_argument(
        '--excel-only',
        action='store_true',
        help='Generate only Excel spreadsheet'
    )

    parser.add_argument(
        '--plots-only',
        action='store_true',
        help='Generate only analysis plots'
    )

    parser.add_argument(
        '--presentation-only',
        action='store_true',
        help='Generate only presentation plots'
    )

    parser.add_argument(
        '--stats-only',
        action='store_true',
        help='Generate only statistics summary'
    )

    # Fine-grained control
    parser.add_argument(
        '--excel',
        action='store_true',
        help='Generate Excel spreadsheet'
    )

    parser.add_argument(
        '--plots',
        action='store_true',
        help='Generate analysis plots'
    )

    parser.add_argument(
        '--presentation',
        action='store_true',
        help='Generate presentation plots'
    )

    parser.add_argument(
        '--stats',
        action='store_true',
        help='Generate statistics summary'
    )

    parser.add_argument(
        '--list',
        action='store_true',
        help='List JSON files in directory and exit'
    )

    args = parser.parse_args()

    # Handle --list option
    if args.list:
        data_dir = Path(args.data_dir)
        if not data_dir.exists():
            print(f"Error: Directory not found: {data_dir}")
            sys.exit(1)

        has_json, json_files = check_json_files(data_dir)
        if not has_json:
            print(f"No JSON files found in {data_dir}")
            sys.exit(1)

        print(f"\nJSON files in {data_dir}:")
        for jf in json_files:
            size = jf.stat().st_size
            print(f"  • {jf.name} ({size:,} bytes)")
        print()
        sys.exit(0)

    # Determine what to generate
    generate_all = True

    if args.excel_only:
        generate_all = False
        args.excel = True
    elif args.plots_only:
        generate_all = False
        args.plots = True
    elif args.presentation_only:
        generate_all = False
        args.presentation = True
    elif args.stats_only:
        generate_all = False
        args.stats = True
    elif args.excel or args.plots or args.presentation or args.stats:
        generate_all = False

    # Generate reports
    success = generate_reports(
        data_dir=args.data_dir,
        output_dir=args.output_dir,
        generate_all=generate_all,
        generate_excel=args.excel,
        generate_plots=args.plots,
        generate_presentation=args.presentation,
        generate_stats=args.stats
    )

    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()
