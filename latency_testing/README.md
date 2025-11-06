# Latency Testing Suite

A comprehensive automated testing framework for measuring ARM command latency across multiple communication protocols in PX4 autopilot systems.

## Overview

This suite measures end-to-end latency for ARM commands sent to PX4 through three communication architectures:
- **DDS**: Micro-XRCE-DDS protocol via ROS 2
- **MAVLink**: MAVROS-based communication
- **Hybrid**: MAVLink commands with DDS telemetry feedback

## Core Components

### Testing Scripts
- `measure_arm_latency_dds.py` - DDS protocol latency measurement
- `measure_arm_latency_mavproxy.py` - MAVLink/MAVROS protocol latency measurement
- `measure_arm_latency_hybrid.py` - Hybrid architecture latency measurement
- `run_all_tests.py` - Orchestrates automated testing across all three protocols

### Analysis & Reporting
- `plot_latency_analysis.py` - Generates comprehensive statistical visualizations
- `plot_presentation_summary.py` - Creates publication-ready summary plots
- `json_to_excel.py` - Converts JSON results to Excel spreadsheets
- `show_stats.py` - Displays quick statistical summaries
- `generate_reports.py` - Automated report generation

## Quick Start

### Prerequisites
```bash
# ROS 2 environment
source /opt/ros/humble/setup.bash

# PX4 workspace (with px4_msgs)
source ~/px4_ros2_ws/install/setup.bash

# Python dependencies
pip3 install pymavlink pandas openpyxl matplotlib numpy scipy
```

### Running Tests

**Automated full suite** (recommended):
```bash
# Run 100 iterations of each protocol
python3 run_all_tests.py -n 100 --delay 1.0

# Custom output directory
python3 run_all_tests.py -n 50 -o my_experiment_results
```

**Individual protocol tests**:
```bash
# DDS (requires MicroXRCEAgent running)
python3 measure_arm_latency_dds.py --auto --num-tests 100

# MAVLink (requires MAVROS running)
python3 measure_arm_latency_mavproxy.py --auto --num-tests 100

# Hybrid (requires both)
python3 measure_arm_latency_hybrid.py --auto --num-tests 100
```

### Prerequisites Check
```bash
# Verify setup before running tests
python3 run_all_tests.py --check-only
```

## Output Structure

Results are saved to timestamped directories (`results_YYYYMMDD_HHMMSS/`):

```
results_YYYYMMDD_HHMMSS/
├── dds_results.json              # Raw DDS measurements
├── mavlink_results.json          # Raw MAVLink measurements
├── hybrid_results.json           # Raw hybrid measurements
├── latency_results.xlsx          # Consolidated Excel workbook
├── statistics_summary.txt        # Statistical summary
├── test_run.log                  # Complete execution log
└── plots/
    ├── latency_comparison.png    # Box plots comparing protocols
    ├── latency_distribution.png  # Histograms with KDE
    ├── latency_timeseries.png    # Time series plots
    └── presentation_summary.png  # Publication-ready summary
```

## Analysis Tools

### Generate Visualizations
```bash
# From existing results directory
python3 plot_latency_analysis.py -d results_20250105_143022/
python3 plot_presentation_summary.py -d results_20250105_143022/
```

### Quick Statistics
```bash
python3 show_stats.py results_20250105_143022/
```

### Export to Excel
```bash
python3 json_to_excel.py -d results_20250105_143022/ -o analysis.xlsx
```

## Configuration

All measurement scripts support common parameters:
- `--auto` - Run without manual confirmation prompts
- `--num-tests N` - Number of ARM/DISARM cycles (default: 100)
- `--delay T` - Delay between cycles in seconds (default: 1.0)
- `--json-output FILE` - Output JSON file path
- `--timeout T` - Maximum wait time per operation (default: 5.0s)

## Methodology

Each test performs repeated ARM/DISARM cycles:
1. Send ARM command via protocol-specific interface
2. Monitor telemetry for arming state change
3. Record time delta (command sent → confirmation received)
4. Send DISARM command and wait for state change
5. Repeat for configured number of iterations

Statistical metrics calculated:
- Mean, median, standard deviation
- Min/max latencies
- 95th/99th percentiles
- Success rate

## Expected Results

Typical latency ranges (hardware dependent):
- **DDS**: 5-15 ms (direct protocol, lowest overhead)
- **MAVLink**: 10-30 ms (translation layer overhead)
- **Hybrid**: 8-20 ms (command via MAVLink, telemetry via DDS)

## Troubleshooting

**No telemetry received**:
- Verify `MicroXRCEAgent` or `MAVROS` is running
- Check `ros2 topic list` for `/fmu/*` topics
- Ensure PX4 parameter `UXRCE_DDS_CFG` is configured

**High latency outliers**:
- Normal for first few iterations (setup overhead)
- Check system load and CPU throttling
- Verify serial baud rate (921600 recommended)

**Test failures**:
- Increase `--timeout` for slower systems
- Reduce `--num-tests` for quicker diagnostics
- Check logs in `test_run.log` for detailed errors

## Citation

If using this testing framework in research, please cite the associated work describing the latency measurement methodology and experimental validation.
