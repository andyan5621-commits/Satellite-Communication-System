# Development Path

The system was built bottom-up: each interface was proven on hardware before
the next layer went on top. Earlier experiments and alternative algorithms
are kept in `bringup/` and `algorithms/` because they show how the final
design was reached.

## Timeline

| Step | Code | What it established |
|---|---|---|
| 1 | [`bringup/uart_hello`](../bringup/uart_hello/main.c) + [`bringup/uart_rx_lcd`](../bringup/uart_rx_lcd/main.c) | Switchbox routing; first board-to-board UART link; message checked on the oscilloscope and the LCD |
| 2 | [`bringup/coordinate_frame_v0`](../bringup/coordinate_frame_v0/main.c) | First binary coordinate frame (5 bytes, fixed-point) and loopback test |
| 3 | [`algorithms/json_trajectory_generator`](../algorithms/json_trajectory_generator/main.c) | Message path prototype: synthetic trajectory → JSON → parse → 10-byte checksummed float frame |
| 4 | [`algorithms/direct_pulse_width_tracking`](../algorithms/direct_pulse_width_tracking/main.c) | First tracker: two-mirror geometry → servo pulse width, with LCD feedback |
| 5 | [`bringup/servo_sweep`](../bringup/servo_sweep/main.c) | Usable PWM duty band of the mirror servos (92.0–94.2 %, inverted signal path) |
| 6 | [`algorithms/mirror_geometry_tracking`](../algorithms/mirror_geometry_tracking/main.c) | Analytic model with angle → duty calibration, deadband, slew limit, config validation, RX stats |
| 7 | [`algorithms/configurable_mapping_tracking`](../algorithms/configurable_mapping_tracking/main.c) | Empirical mapping: linear vs bilinear switch, smoothing, learn-max auto-ranging |
| 8 | [`tools/servo_calibration`](../tools/servo_calibration/main.c) | Corner-based calibration workflow |
| 9 | [`firmware/tracking_module`](../firmware/tracking_module/main.c) | **Final tracker:** bilinear 4-corner map, safety clamp, resync |
| 10 | [`tools/coordinate_simulator`](../tools/coordinate_simulator/main.c) | Tracking tested on its own with known trajectories |
| 11 | [`algorithms/message_module_diagnostics`](../algorithms/message_module_diagnostics/main.c) | Backbone link commissioning with full framing, parse and transmit statistics |
| 12 | [`firmware/message_module`](../firmware/message_module/main.c) | **Final gateway:** streaming JSON framer, fan-out, event-driven debug |
| 13 | [`firmware/laser_module`](../firmware/laser_module/main.c), [`firmware/decoding_module`](../firmware/decoding_module/main.c) | End-to-end optical text link |

## Design iterations worth noting

- **Coordinate frame v0 → v1.** v0 carried bare `uint16` centi-degrees. v1
  adds a checksum and mid-frame resync, and carries floats in satellite-plane
  units, so the mainframe never needs to know about mirror angles.
- **Analytic model → empirical calibration.** The geometric model
  (half-angle rule, coupled axes) explains the system, but in practice its
  accuracy depends on measuring `s`, `Dy`, neutral offsets and servo gain
  precisely. A 4-corner end-to-end calibration absorbs all of those errors at
  once and takes a minute to redo, so it went into the final firmware. The
  measured corners show the coupling the model predicts.
- **Linear → bilinear mapping.** The intermediate tracker supported both.
  Measuring all four corners showed that the X duty depends on Y (and the
  other way round), which a per-axis linear map can't represent.
- **Smoothing vs latency.** The intermediate trackers apply deadband and
  slew-rate limiting to the commanded duty. The final firmware writes the
  interpolated duty directly, giving up that smoothing for minimum lag when
  following a moving target.
- **Polling debug summaries → event-driven debug.** The diagnostics build
  prints aggregate counters whenever the line goes idle, which is good for
  commissioning a link. The final firmware prints each framed object with its
  parse result instead, which makes it easier to correlate with what the
  mainframe sent, and it can be compiled out (`DEBUG_ENABLE`).
- **Integration fix: UART polarity.** The backbone's UART output had the
  opposite polarity to the PYNQ input. The tracker was validated with
  injected coordinates while this was investigated, and once the polarity was
  corrected the full chain ran on live data
  ([verification T3](verification.md#t3-satellite-tracking-using-live-coordinates)).
