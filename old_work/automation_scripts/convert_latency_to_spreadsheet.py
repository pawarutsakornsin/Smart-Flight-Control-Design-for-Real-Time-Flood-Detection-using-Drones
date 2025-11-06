#!/usr/bin/env python3
"""
Convert ARM latency measurement JSON results to spreadsheet format.

Supports output to:
- CSV (comma-separated values)
- Excel (.xlsx)

Usage:
    python3 convert_latency_to_spreadsheet.py input.json -o output.csv
    python3 convert_latency_to_spreadsheet.py input.json -o output.xlsx
    python3 convert_latency_to_spreadsheet.py input.json  # Auto-detects from input filename
"""

import json
import argparse
import sys
from pathlib import Path


def load_json_data(json_file):
    """Load latency data from JSON file"""
    try:
        with open(json_file, 'r') as f:
            data = json.load(f)
        return data
    except FileNotFoundError:
        print(f"Error: File '{json_file}' not found")
        sys.exit(1)
    except json.JSONDecodeError as e:
        print(f"Error: Invalid JSON in '{json_file}': {e}")
        sys.exit(1)


def convert_to_csv(data, output_file):
    """Convert JSON data to CSV format"""
    import csv

    # Determine if data is list of measurements or single measurement
    measurements = data if isinstance(data, list) else [data]

    # Extract all possible fields
    fieldnames = set()
    for measurement in measurements:
        fieldnames.update(measurement.keys())

    # Sort fieldnames for consistent ordering
    fieldnames = sorted(fieldnames)

    # Write CSV
    with open(output_file, 'w', newline='') as csvfile:
        writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(measurements)

    print(f"✓ CSV file created: {output_file}")
    print(f"  Rows: {len(measurements)}")
    print(f"  Columns: {', '.join(fieldnames)}")


def convert_to_excel(data, output_file):
    """Convert JSON data to Excel format with statistics"""
    try:
        import pandas as pd
        from openpyxl import load_workbook
        from openpyxl.styles import Font, PatternFill, Alignment
        from openpyxl.utils import get_column_letter
    except ImportError:
        print("Error: pandas and openpyxl are required for Excel output")
        print("Install with: pip install pandas openpyxl")
        sys.exit(1)

    # Determine if data is list of measurements or single measurement
    measurements = data if isinstance(data, list) else [data]

    # Create DataFrame
    df = pd.DataFrame(measurements)

    # Create Excel writer
    with pd.ExcelWriter(output_file, engine='openpyxl') as writer:
        # Write data to 'Measurements' sheet
        df.to_excel(writer, sheet_name='Measurements', index=False)

        # If multiple measurements, add statistics sheet
        if len(measurements) > 1:
            stats_data = []

            # Calculate statistics for numeric columns
            for column in df.columns:
                if pd.api.types.is_numeric_dtype(df[column]):
                    stats_data.append({
                        'Metric': column,
                        'Mean': df[column].mean(),
                        'Median': df[column].median(),
                        'Min': df[column].min(),
                        'Max': df[column].max(),
                        'Std Dev': df[column].std(),
                        'Count': df[column].count()
                    })

            if stats_data:
                stats_df = pd.DataFrame(stats_data)
                stats_df.to_excel(writer, sheet_name='Statistics', index=False)

        # Get the workbook to apply formatting
        workbook = writer.book

        # Format Measurements sheet
        worksheet = workbook['Measurements']

        # Header formatting
        header_fill = PatternFill(start_color='366092', end_color='366092', fill_type='solid')
        header_font = Font(bold=True, color='FFFFFF')

        for cell in worksheet[1]:
            cell.fill = header_fill
            cell.font = header_font
            cell.alignment = Alignment(horizontal='center', vertical='center')

        # Auto-adjust column widths
        for column in worksheet.columns:
            max_length = 0
            column_letter = get_column_letter(column[0].column)

            for cell in column:
                try:
                    if len(str(cell.value)) > max_length:
                        max_length = len(str(cell.value))
                except:
                    pass

            adjusted_width = min(max_length + 2, 50)
            worksheet.column_dimensions[column_letter].width = adjusted_width

        # Format Statistics sheet if it exists
        if 'Statistics' in workbook.sheetnames:
            stats_sheet = workbook['Statistics']

            for cell in stats_sheet[1]:
                cell.fill = header_fill
                cell.font = header_font
                cell.alignment = Alignment(horizontal='center', vertical='center')

            # Auto-adjust column widths
            for column in stats_sheet.columns:
                max_length = 0
                column_letter = get_column_letter(column[0].column)

                for cell in column:
                    try:
                        if len(str(cell.value)) > max_length:
                            max_length = len(str(cell.value))
                    except:
                        pass

                adjusted_width = min(max_length + 2, 50)
                stats_sheet.column_dimensions[column_letter].width = adjusted_width

    print(f"✓ Excel file created: {output_file}")
    print(f"  Sheets: Measurements" + (", Statistics" if len(measurements) > 1 else ""))
    print(f"  Rows: {len(measurements)}")
    print(f"  Columns: {', '.join(df.columns)}")


def main():
    parser = argparse.ArgumentParser(
        description='Convert ARM latency JSON results to spreadsheet format',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s results.json -o output.csv
  %(prog)s results.json -o output.xlsx
  %(prog)s results.json  # Creates results.csv
        """
    )

    parser.add_argument(
        'input_file',
        help='Input JSON file with latency measurements'
    )

    parser.add_argument(
        '-o', '--output',
        help='Output file (CSV or Excel). If not specified, uses input filename with .csv extension'
    )

    parser.add_argument(
        '-f', '--format',
        choices=['csv', 'excel'],
        help='Output format (auto-detected from filename if not specified)'
    )

    args = parser.parse_args()

    # Load JSON data
    print(f"Loading data from: {args.input_file}")
    data = load_json_data(args.input_file)

    # Determine output file
    if args.output:
        output_file = args.output
    else:
        # Use input filename with .csv extension
        input_path = Path(args.input_file)
        output_file = input_path.with_suffix('.csv')

    # Determine format
    if args.format:
        output_format = args.format
    else:
        # Auto-detect from extension
        ext = Path(output_file).suffix.lower()
        if ext == '.xlsx':
            output_format = 'excel'
        elif ext == '.csv':
            output_format = 'csv'
        else:
            print(f"Warning: Unknown extension '{ext}', defaulting to CSV")
            output_format = 'csv'
            output_file = Path(output_file).with_suffix('.csv')

    # Convert based on format
    print(f"Converting to {output_format.upper()}...")

    if output_format == 'csv':
        convert_to_csv(data, output_file)
    elif output_format == 'excel':
        convert_to_excel(data, output_file)

    print("\nDone!")


if __name__ == '__main__':
    main()
