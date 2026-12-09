# Beam Steering and Calibration

The Tracking Module turns a satellite position `(x, y)` into two PWM duty
cycles, one per mirror servo. This page covers the optics, the two mapping
approaches that were built, and the calibration procedure.

## 1. Optics: two-mirror steering

The beam reflects off the **X mirror** first and then the **Y mirror**,
which is a distance `s` further along the beam path. The satellite plane is
at distance `Dy` from the Y mirror.
Rotating a mirror by φ deflects the reflected beam by 2φ (the **half-angle
rule**). That gives the mirror angles needed to hit `(x, y)`:

$$\varphi_y = \tfrac{1}{2}\arctan\!\left(\frac{y}{D_y}\right) \qquad
\varphi_x = \tfrac{1}{2}\arctan\!\left(\frac{x}{s + \sqrt{D_y^2 + y^2}}\right)$$

The X deflection acts over the lever arm `s` plus the slanted distance from
the Y mirror to the target, `√(Dy² + y²)`, so the X angle needed depends on
`y`. **The axes are coupled**, and a separate linear map per axis cannot be
exact.

This model is implemented in
[`algorithms/mirror_geometry_tracking`](../algorithms/mirror_geometry_tracking/main.c)
(`s` = 15.8 cm, `Dy` = 23 cm). It feeds a per-axis angle → duty calibration
with deadband and slew-rate limiting.

## 2. Servo signal

The Hitec MD245MW takes standard servo pulses: about 1500 µs at neutral and
roughly 900–2100 µs for ±60°, at 50 Hz. On this hardware the servo signal
path is **inverted**: the early servo bring-up code compensated for this by
commanding `period − pulse`. The final firmware therefore works directly in "commanded duty"
`d`, and the servo sees a pulse of about `(1 − d) × 20 ms`. The measured
working band of `d` = 0.920 … 0.942 corresponds to pulses of about
1.60 … 1.16 ms.

## 3. Final approach: 4-corner bilinear calibration

The analytic model needs accurate measurements of `s`, `Dy`, mirror neutral
positions and servo gain, and every error adds up. The deployed firmware
calibrates **end to end** instead: it measures the duty cycles that put the
beam on each corner of the satellite plane and interpolates between them.

Measured calibration:

| Corner | X duty | Y duty |
|---|---|---|
| `(0, 0)` | 0.9420 | 0.9420 |
| `(Xmax, 0)` | 0.9200 | 0.9410 |
| `(0, Ymax)` | 0.9410 | 0.9200 |
| `(Xmax, Ymax)` | 0.9190 | 0.9190 |

The X duty differs between the top and bottom edges, and the Y duty between
the left and right edges. This is the axis coupling predicted in §1.

**Mapping:**

1. Clamp and normalise: `u = (x − x_min)/(x_max − x_min)`, `v = (y − y_min)/(y_max − y_min)`, with `u, v ∈ [0, 1]`.
2. Interpolate each servo's duty:

   $$d(u, v) = (1-u)(1-v)\,d_{00} + u(1-v)\,d_{10} + (1-u)v\,d_{01} + uv\,d_{11}$$

3. Clamp to the safe band (0.905 … 0.955), so that no input, valid or
   corrupt, can drive a mirror into its end stops.
4. `ticks = round(d × 20 000 000)`; `SERVO_INVERT_OUTPUT` can flip the
   polarity in software if the driver stage changes.

The result is exact at the four corners and continuous everywhere, and it
takes only a few multiply-adds per update.

### Approaches compared

| Approach | Code | Calibration effort | Handles axis coupling | Notes |
|---|---|---|---|---|
| Geometry → pulse width (v0) | `algorithms/direct_pulse_width_tracking` | Measure `s`, `Dy`, neutral offset | ✅ (model) | Sensitive to every geometric and servo error |
| Geometry → angle → duty | `algorithms/mirror_geometry_tracking` | Geometry plus a per-axis duty window | ✅ (model) | Adds deadband, slew limit and config validation |
| Linear per axis (4 values) | `algorithms/configurable_mapping_tracking` (`USE_BILINEAR=0`) | 4 edge measurements | ❌ | Simplest |
| **Bilinear 4-corner (8 values)** | `firmware/tracking_module` | 4 corner measurements | ✅ (empirical) | **Deployed:** robust and simple to recalibrate |

## 4. Calibration procedure

1. On the tracking board, run:
   ```bash
   make run-servo_calibration
   ```
2. Jog the beam with `a`/`d` (X) and `w`/`s` (Y). Each key press changes the
   duty by 0.000025 of the period (0.5 µs).
3. Put the spot on each corner of the satellite plane and save it:

   | Key | Corner |
   |---|---|
   | `1` | `(0, 0)` |
   | `2` | `(Xmax, 0)` |
   | `3` | `(0, Ymax)` |
   | `4` | `(Xmax, Ymax)` |

4. Press `p` and paste the eight printed `#define X.._DUTY` / `Y.._DUTY`
   lines into `firmware/tracking_module/main.c`.
5. Set `X_MAX_UNITS` / `Y_MAX_UNITS` to the mainframe's coordinate range (0–200
   by default), and `COORD_MAX` in the coordinate simulator to match.
   If the range is unknown,
   [`configurable_mapping_tracking`](../algorithms/configurable_mapping_tracking/main.c)
   with `LEARN_MAX_MODE=1` records the largest coordinates received.
6. Verify with `coordinate_simulator`: the beam should trace the sweeps and
   the circle inside the calibrated rectangle.

> `SERVO_INVERT_OUTPUT` must be the same in the calibration tool and the
> tracking firmware.
