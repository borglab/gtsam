# GNSS carrier-phase odometry data

This excerpt contains the first 120 GPS epochs (2023-07-11, 06:04:30–06:06:29 GPST) from the kinematic example in Taro Suzuki's [MatRTKLIB repository](https://github.com/taroz/MatRTKLIB/tree/69bcbd3faebc39815adb03e4b329033a4a7deb4a/examples/data/kinematic), pinned to commit `69bcbd3faebc39815adb03e4b329033a4a7deb4a`. The upstream repository is MIT licensed. Its license is included here.

The original inputs are `rover_1Hz.obs`, `base.nav` (broadcast navigation messages), `rover_1Hz_spp.pos`, and `reference_1Hz.pos`. No base-station observations are used. Suzuki's MatRTKLIB classes compute ECEF satellite position, clock bias, Sagnac-corrected geometric range, broadcast ionospheric correction and Saastamoinen tropospheric correction at the interpolated standalone receiver position. The reference trajectory is interpolated to the same whole-second GPS times, for evaluation only. The observation times retain the original fractional seconds.

- `epochs.csv.gz` stores epoch number, GPS time of week, standalone ECEF seed and reference ECEF position (meters).
- `observations.csv.gz` stores the available GPS L1 rows, satellite ECEF position and clock (seconds), raw pseudorange (meters), raw carrier phase (cycles), modeled ionosphere and troposphere (meters), elevation (degrees), SNR (dB-Hz), RINEX loss-of-lock indicator, dual-frequency geometry-free phase (meters), unit line of sight, corrected phase and pseudorange residuals (meters), and satellite health. Missing geometry-free values are NaN.

To regenerate the CSV files, unpack the pinned MatRTKLIB release, then call the accompanying MATLAB `export_odometry` function with the toolkit root and an output directory. The function uses the upstream code and its RTKLIB bindings.

```matlab
export_odometry('/path/to/MatRTKLIB', '/path/to/output')
```

Compress the resulting CSV files with `gzip -n`. They are deliberately shipped preprocessed so the Python notebook runs without MATLAB, RTKLIB, or extra GNSS dependencies.
