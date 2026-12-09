# Algorithms

Alternative and earlier algorithms developed alongside the deployed firmware
in [`../firmware`](../firmware). They all build with the top-level `Makefile`
(`make algorithms`) and use the same pins and frame format as the module they
replace.

| Directory | Replaces | Algorithm |
|---|---|---|
| [`mirror_geometry_tracking`](mirror_geometry_tracking/main.c) | Tracking Module | Analytic two-mirror model (half-angle rule, coupled axes) → per-axis angle-to-duty calibration; deadband + slew-rate limiter; start-up config validation; RX statistics |
| [`configurable_mapping_tracking`](configurable_mapping_tracking/main.c) | Tracking Module | Compile-time switch between a linear per-axis map and a bilinear 4-corner map; deadband + slew limiting; `LEARN_MAX_MODE` auto-ranging of the coordinate span |
| [`direct_pulse_width_tracking`](direct_pulse_width_tracking/main.c) | Tracking Module | First prototype: geometry → standard servo pulse width (1500 µs + 10 µs/°), with the result shown on the LCD |
| [`message_module_diagnostics`](message_module_diagnostics/main.c) | Message Module | Final JSON framer and parser plus link statistics (framing, overflow, parse OK/FAIL, TX counts) reported whenever the line goes idle |
| [`json_trajectory_generator`](json_trajectory_generator/main.c) | Mainframe + Message Module | Synthetic elliptical trajectory → JSON → parse → 10-byte checksummed frame, so tracking can be tested without a backbone |

[`../docs/calibration.md`](../docs/calibration.md#approaches-compared) compares
the tracking approaches, and [`../docs/development.md`](../docs/development.md)
explains why the deployed versions were chosen.
