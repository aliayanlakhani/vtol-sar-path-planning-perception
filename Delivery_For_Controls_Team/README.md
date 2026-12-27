# Delivery Package for the Controls Engineering Team

This folder contains standardized multi-regime and single-regime 3D flight trajectory datasets, visual comparison graphics, mathematical formulas, and telemetry logs.

## Folder Structure

```
Delivery_For_Controls_Team/
├── MASTER_FLIGHT_BENCHMARKS.xlsx      (Cross-scenario benchmark comparison)
├── MASTER_FLIGHT_BENCHMARKS.csv       (Plain-text CSV of master benchmarks)
├── EMAIL_TEMPLATE_FOR_CONTROLS_TEAM.md(Ready-to-send email content with technical notes)
├── README.md                          (This documentation file)
├── 01_Multi_Regime_Corridor/          (Full 3-regime flight: Hover -> Trans -> Full Flight 26m/s)
│   ├── multi_regime_corridor.xlsx
│   ├── multi_regime_corridor.csv
│   ├── multi_regime_corridor_3d_comparison.png
│   └── multi_regime_corridor.mat
├── 02_Hover_Canyon_Slalom/            (Hover regime: 30 deg banking & 45 deg/s yaw tests)
│   ├── hover_canyon_slalom.xlsx
│   ├── hover_canyon_slalom.csv
│   ├── hover_canyon_slalom_3d_comparison.png
│   └── hover_canyon_slalom.mat
├── 03_Hover_Dense_Minefield_3D/       (Hover regime: 36 floating 3D cubes multi-elevation)
│   ├── hover_dense_minefield.xlsx
│   ├── hover_dense_minefield.csv
│   ├── hover_dense_minefield_3d_comparison.png
│   └── hover_dense_minefield.mat
└── 04_Hover_Vertical_Window_And_Dive/ (Hover regime: vertical aperture penetration & ceiling dive)
    ├── hover_vertical_window.xlsx
    ├── hover_vertical_window.csv
    ├── hover_vertical_window_3d_comparison.png
    └── hover_vertical_window.mat
```
