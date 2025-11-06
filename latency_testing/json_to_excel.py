#!/usr/bin/env python3
"""
Convert ARM latency measurement JSON files to Excel spreadsheet.
Creates a well-organized spreadsheet with:
1. Summary statistics for each protocol
2. Individual measurements for each protocol
3. Visual formatting for easy interpretation
"""

import json
import argparse
import statistics
from pathlib import Path
import sys

try:
    import openpyxl
    from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
    from openpyxl.utils import get_column_letter
except ImportError:
    print("Error: openpyxl is required. Install it with:")
    print("  pip install openpyxl")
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
            protocol = 'DDS (Micro-XRCE-DDS)'
        elif 'mavproxy' in json_file.name.lower() or 'mavlink' in json_file.name.lower():
            protocol = 'MAVLink (MAVROS)'
        elif 'hybrid' in json_file.name.lower():
            protocol = 'Hybrid (MAVLink)'
        else:
            protocol = json_file.stem

        # Override with protocol from JSON if available
        if 'protocol' in data:
            protocol = data['protocol']

        results[protocol] = data

    return results


def calculate_statistics(measurements):
    """Calculate statistics from measurements"""
    latencies = [m['latency_ms'] for m in measurements]

    stats = {
        'count': len(latencies),
        'mean': statistics.mean(latencies),
        'median': statistics.median(latencies),
        'min': min(latencies),
        'max': max(latencies),
        'stdev': statistics.stdev(latencies) if len(latencies) > 1 else 0
    }

    return stats


def create_summary_sheet(wb, results):
    """Create summary statistics sheet"""
    ws = wb.create_sheet("Summary Statistics", 0)

    # Title
    ws['A1'] = "ARM Command Latency - Summary Statistics"
    ws['A1'].font = Font(bold=True, size=14)
    ws.merge_cells('A1:G1')

    # Headers
    headers = ['Protocol', 'Samples', 'Mean (ms)', 'Median (ms)', 'Min (ms)', 'Max (ms)', 'StdDev (ms)']
    header_fill = PatternFill(start_color="4472C4", end_color="4472C4", fill_type="solid")
    header_font = Font(color="FFFFFF", bold=True)

    for col, header in enumerate(headers, 1):
        cell = ws.cell(row=3, column=col, value=header)
        cell.fill = header_fill
        cell.font = header_font
        cell.alignment = Alignment(horizontal='center', vertical='center')

    # Data rows
    row = 4
    for protocol, data in sorted(results.items()):
        stats = calculate_statistics(data['measurements'])

        ws.cell(row=row, column=1, value=protocol)
        ws.cell(row=row, column=2, value=stats['count'])
        ws.cell(row=row, column=3, value=f"{stats['mean']:.3f}")
        ws.cell(row=row, column=4, value=f"{stats['median']:.3f}")
        ws.cell(row=row, column=5, value=f"{stats['min']:.3f}")
        ws.cell(row=row, column=6, value=f"{stats['max']:.3f}")
        ws.cell(row=row, column=7, value=f"{stats['stdev']:.3f}")

        # Format cells
        for col in range(1, 8):
            cell = ws.cell(row=row, column=col)
            cell.alignment = Alignment(horizontal='center', vertical='center')
            if col > 1:
                cell.alignment = Alignment(horizontal='right', vertical='center')

        row += 1

    # Column widths
    ws.column_dimensions['A'].width = 35
    for col in range(2, 8):
        ws.column_dimensions[get_column_letter(col)].width = 14

    # Add borders
    thin_border = Border(
        left=Side(style='thin'),
        right=Side(style='thin'),
        top=Side(style='thin'),
        bottom=Side(style='thin')
    )

    for row_idx in range(3, row):
        for col_idx in range(1, 8):
            ws.cell(row=row_idx, column=col_idx).border = thin_border

    # Add notes
    notes_row = row + 2
    ws[f'A{notes_row}'] = "Notes:"
    ws[f'A{notes_row}'].font = Font(bold=True)
    ws[f'A{notes_row + 1}'] = "• All measurements are Round-Trip Time (RTT) for command acknowledgment"
    ws[f'A{notes_row + 2}'] = "• Lower latency indicates faster command response"
    ws[f'A{notes_row + 3}'] = "• StdDev indicates consistency (lower = more consistent)"


def create_detailed_sheet(wb, protocol, data):
    """Create detailed measurements sheet for a protocol"""
    # Clean protocol name for sheet name (max 31 chars, no special chars)
    sheet_name = protocol.replace('(', '').replace(')', '').replace('/', '-')[:31]
    ws = wb.create_sheet(sheet_name)

    # Title
    ws['A1'] = f"{protocol} - Detailed Measurements"
    ws['A1'].font = Font(bold=True, size=12)
    ws.merge_cells('A1:B1')

    # Metadata
    if 'timestamp' in data:
        ws['A2'] = f"Timestamp: {data['timestamp']}"
    ws['A3'] = f"Total Tests: {data['num_tests']}"

    # Headers
    ws['A5'] = "Test #"
    ws['B5'] = "Latency (ms)"

    header_fill = PatternFill(start_color="70AD47", end_color="70AD47", fill_type="solid")
    header_font = Font(color="FFFFFF", bold=True)

    for col in ['A5', 'B5']:
        ws[col].fill = header_fill
        ws[col].font = header_font
        ws[col].alignment = Alignment(horizontal='center', vertical='center')

    # Data rows
    for idx, measurement in enumerate(data['measurements'], 1):
        row = idx + 5
        ws.cell(row=row, column=1, value=idx)
        ws.cell(row=row, column=2, value=f"{measurement['latency_ms']:.3f}")

        # Center align test number
        ws.cell(row=row, column=1).alignment = Alignment(horizontal='center')
        # Right align latency value
        ws.cell(row=row, column=2).alignment = Alignment(horizontal='right')

    # Column widths
    ws.column_dimensions['A'].width = 12
    ws.column_dimensions['B'].width = 16

    # Add borders
    thin_border = Border(
        left=Side(style='thin'),
        right=Side(style='thin'),
        top=Side(style='thin'),
        bottom=Side(style='thin')
    )

    for row_idx in range(5, len(data['measurements']) + 6):
        for col_idx in range(1, 3):
            ws.cell(row=row_idx, column=col_idx).border = thin_border

    # Add statistics at bottom
    stats = calculate_statistics(data['measurements'])
    stats_row = len(data['measurements']) + 7

    ws[f'A{stats_row}'] = "Statistics:"
    ws[f'A{stats_row}'].font = Font(bold=True)

    stats_labels = [
        ('Mean:', stats['mean']),
        ('Median:', stats['median']),
        ('Min:', stats['min']),
        ('Max:', stats['max']),
        ('StdDev:', stats['stdev'])
    ]

    for i, (label, value) in enumerate(stats_labels):
        ws[f'A{stats_row + i + 1}'] = label
        ws[f'B{stats_row + i + 1}'] = f"{value:.3f}"
        ws[f'A{stats_row + i + 1}'].font = Font(bold=True)


def create_comparison_sheet(wb, results):
    """Create a comparison sheet with all protocols side by side"""
    ws = wb.create_sheet("Comparison", 1)

    # Title
    ws['A1'] = "Latency Comparison - All Protocols"
    ws['A1'].font = Font(bold=True, size=14)

    # Get protocols
    protocols = sorted(results.keys())

    # Headers
    ws['A3'] = "Test #"
    ws['A3'].fill = PatternFill(start_color="4472C4", end_color="4472C4", fill_type="solid")
    ws['A3'].font = Font(color="FFFFFF", bold=True)
    ws['A3'].alignment = Alignment(horizontal='center', vertical='center')

    colors = ["70AD47", "FFC000", "ED7D31"]  # Green, Orange, Red

    for col_idx, protocol in enumerate(protocols, 2):
        cell = ws.cell(row=3, column=col_idx, value=f"{protocol} (ms)")
        cell.fill = PatternFill(start_color=colors[col_idx % len(colors)],
                                end_color=colors[col_idx % len(colors)],
                                fill_type="solid")
        cell.font = Font(color="FFFFFF", bold=True)
        cell.alignment = Alignment(horizontal='center', vertical='center')

    # Find max number of measurements
    max_measurements = max(len(data['measurements']) for data in results.values())

    # Data rows
    for test_num in range(1, max_measurements + 1):
        row = test_num + 3
        ws.cell(row=row, column=1, value=test_num)
        ws.cell(row=row, column=1).alignment = Alignment(horizontal='center')

        for col_idx, protocol in enumerate(protocols, 2):
            measurements = results[protocol]['measurements']
            if test_num <= len(measurements):
                value = measurements[test_num - 1]['latency_ms']
                ws.cell(row=row, column=col_idx, value=f"{value:.3f}")
                ws.cell(row=row, column=col_idx).alignment = Alignment(horizontal='right')

    # Column widths
    ws.column_dimensions['A'].width = 10
    for col_idx in range(2, len(protocols) + 2):
        ws.column_dimensions[get_column_letter(col_idx)].width = 20

    # Add borders
    thin_border = Border(
        left=Side(style='thin'),
        right=Side(style='thin'),
        top=Side(style='thin'),
        bottom=Side(style='thin')
    )

    for row_idx in range(3, max_measurements + 4):
        for col_idx in range(1, len(protocols) + 2):
            ws.cell(row=row_idx, column=col_idx).border = thin_border


def main():
    parser = argparse.ArgumentParser(
        description='Convert ARM latency JSON files to Excel spreadsheet'
    )
    parser.add_argument(
        '-d', '--directory',
        type=str,
        default='.',
        help='Directory containing JSON files (default: current directory)'
    )
    parser.add_argument(
        '-o', '--output',
        type=str,
        default='arm_latency_results.xlsx',
        help='Output Excel file (default: arm_latency_results.xlsx)'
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

    # Create workbook
    print(f"\nCreating Excel spreadsheet: {args.output}")
    wb = openpyxl.Workbook()

    # Remove default sheet
    if 'Sheet' in wb.sheetnames:
        wb.remove(wb['Sheet'])

    # Create sheets
    create_summary_sheet(wb, results)
    create_comparison_sheet(wb, results)

    for protocol, data in sorted(results.items()):
        create_detailed_sheet(wb, protocol, data)

    # Save workbook
    wb.save(args.output)

    print(f"\n✓ Excel file created successfully!")
    print(f"\nSheets created:")
    print(f"  1. Summary Statistics - Overall comparison")
    print(f"  2. Comparison - Side-by-side measurements")
    for i, protocol in enumerate(sorted(results.keys()), 3):
        print(f"  {i}. {protocol} - Detailed measurements")

    print(f"\nYou can open the file with:")
    print(f"  libreoffice {args.output}")
    print(f"  or")
    print(f"  excel {args.output}")


if __name__ == '__main__':
    main()
