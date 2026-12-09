# Verification and Validation

Every requirement in [system-design.md](system-design.md) was verified on
hardware, first per submodule (functional and interface tests) and then for
the whole product.

**Instruments:** Keysight/Agilent InfiniiVision DSO-X 2002A oscilloscope,
digital multimeter, and the VS Code terminal on each PYNQ-Z2 for debug
output.

## Summary

| Level | ID | Test | Result |
|---|---|---|---|
| Communication | COM-T1 | Coordinate frame v0 loopback (encode → UART → decode) | ✅ Pass |
| Communication | COM-T2 | `USR_MSG` electrical levels and UART framing on the oscilloscope | ✅ Pass |
| Laser | LM-FR-1 | Laser output is modulated by the UART data | ✅ Pass |
| Laser | LM-FR-2 | Continuous modulation while data is present (~10 s) | ✅ Pass |
| Laser | LM-IF | `USR_MSG` input and `Laser` output interfaces | ✅ Pass |
| Laser Decoding | LD-FR-1 | Photodiode responds to the laser | ✅ Pass |
| Laser Decoding | LD-FR-2 | Schmitt trigger produces a clean 0/3.3 V signal | ✅ Pass |
| Laser Decoding | LD-FR-3 | UART decodes the optical message exactly | ✅ Pass |
| Laser Decoding | LD-IF | `Laser` input and `Decoded_Message` output interfaces | ✅ Pass |
| Tracking | TM-FR-1 | Coordinates received and converted to `float` | ✅ Pass |
| Tracking | TM-FR-2 | Bilinear coordinate → PWM; smooth, repeatable mirror motion | ✅ Pass |
| Tracking | TM-IF | `SAT_COORD` input and `Motor_Drive` PWM output interfaces | ✅ Pass |
| Message | MM-FR-1 | JSON framing and parsing with zero overflow/parse failures | ✅ Pass |
| Message | MM-FR-2 | Coordinates → Tracking and payload → Laser, end to end | ✅ Pass |
| Message | MM-IF | JSON input, `SAT_COORD` and `USR_MSG` output interfaces | ✅ Pass |
| **System** | **T1–T4** | **End-to-end optical link and tracking** | ✅ **4/4 Pass** |

---

## 1. Communication submodule

### COM-T1: coordinate frame v0 loopback

**Goal:** show that a pair of values can be serialised, framed, sent over
UART and reconstructed exactly.

**Setup:** one PYNQ-Z2 with UART0 TX (PMOD A1) looped back to UART0 RX
(PMOD A2). The code is [`bringup/coordinate_frame_v0`](../bringup/coordinate_frame_v0/main.c).

**Procedure:** encode 120.56 and 90.338 as `uint16` hundredths behind a
`0xAA` start byte, transmit the 5 bytes, resynchronise on `0xAA`, reassemble
`lo | hi << 8`, and divide by 100.

| Expected bytes | `AA 18 2F 4A 23` |
|---|---|
| Console output | `Received: 120.56, 90.34` |

| Pass criterion | Result |
|---|---|
| Start byte detected (resync works) | ✅ |
| Byte order correct (low byte, then high byte) | ✅ |
| Decoded values equal the source within the 0.01 resolution | ✅ |

**Findings during development:** the first board-to-board runs were accurate
but slow. Removing an unnecessary `sleep_msec` in the TX loop fixed that
without affecting accuracy. A fixed receive-buffer size broke values with
more digits, so the receiver was changed to size buffers from the transmitted
length.

### COM-T2: `USR_MSG` signal on the oscilloscope

**Goal:** confirm that the message signal is a 0–3.3 V digital UART
waveform.

**Setup:** PYNQ-Z2 UART0 TX on PMOD A1 to the oscilloscope probe, with a
common ground. The string `"Hello World!"` was sent byte by byte and also
shown on the LCD.

**Result:** clean rectangular transitions between about 0 V and 3.3 V,
matching the UART start, data and stop bits.

<p align="center"><img src="images/uart_waveform_scope.jpg" width="420" alt="UART waveform on oscilloscope"> <img src="images/usr_msg_test_setup.jpg" width="380" alt="Test setup"></p>

---

## 2. Laser Module

The Laser Decoding front-end was used only as a **measurement instrument**
here, because the modulation is too fast to judge by eye.

| Test | Procedure | Observed |
|---|---|---|
| LM-FR-1 | Send a known string at 9600 baud and probe the photodetector output | A time-varying signal during transmission, so the beam is modulated rather than constant |
| LM-FR-2 | Transmit continuously for ~10 s | Uninterrupted modulation for the whole duration |
| LM-IF `USR_MSG` | Probe the Laser Module input while sending `"HELLO\n"` | Clean 0 ↔ 3.3 V transitions; bit timing matches the baud rate; no distortion |
| LM-IF `Laser` | Aim at the photodiode, block and unblock the beam | Clear, repeatable sensor response when lit; returns to baseline when blocked |

---

## 3. Laser Decoding Module

| Test | Setup and procedure | Observed |
|---|---|---|
| LD-FR-1 | Photodiode in the beam path, ambient light present; block and unblock the beam; measure with DMM and scope | Output voltage rises when lit and falls when blocked; clearly distinguishable from ambient noise |
| LD-FR-2 | Probe the photodiode node and the 74HC14 output while the laser carries UART data | Small but consistent analog swing at the sensor node; a **clean square wave with sharp edges** after the Schmitt trigger; noise and slow edges removed |
| LD-FR-3 | Schmitt trigger output to PYNQ UART RX (9600 baud); send `"HELLO\n"` optically | **Printed message identical to the transmitted one**, with no missing or corrupted characters |
| LD-IF `Laser` | Scope on the sensor node while blocking and unblocking | Continuous (analog) intensity response with a baseline when blocked, consistent with the signal spec |
| LD-IF `Decoded_Message` | Compare the terminal output with the transmitted text | 0–3.3 V digital waveform; correct UART framing; content matches; `'\n'` delimits messages |

---

## 4. Tracking Module

### TM-FR-1: receive coordinates as `float`

Message Module → Tracking Module over UART at 9600 baud, with debug prints
showing the raw input and the converted values. **Result:** received values
match the transmitted coordinates exactly.

### TM-FR-2: coordinate → PWM through the 4-corner calibration

**Procedure:**

1. Calibrate: align the beam with the satellite at `(0,0)`, `(Xmax,0)`,
   `(0,Ymax)` and `(Xmax,Ymax)`, and record both servo duty cycles at each
   corner ([`tools/servo_calibration`](../tools/servo_calibration/main.c)).
2. Send corner and intermediate coordinates.
3. Print the computed PWM set-points and watch the mirrors.
4. Repeat identical inputs to check repeatability.

| Expected | Observed |
|---|---|
| Two PWM set-points per coordinate, within the servo range (~900–2100 µs at 50 Hz) | ✅ Valid set-points for every tested pair |
| Smooth variation with coordinate, consistent with bilinear interpolation | ✅ Smooth, continuous mirror motion across the area |
| Same input gives the same PWM and the same mirror position | ✅ Repeatable, with no sustained jitter |

### TM-IF: interfaces

- **`SAT_COORD`:** every coordinate set was received; the float conversion
  was exact and matched the Message Module's own debug output; no missing or
  corrupted frames.
- **`Motor_Drive` (PWM_X, PWM_Y):** values stayed in range, updated in real
  time, and gave stable mirror positioning.

---

## 5. Message Module

### MM-FR-1: JSON framing and parsing

**Setup:** mainframe TX → `IO_AR0` with a shared ground, using the
diagnostics build ([`algorithms/message_module_diagnostics`](../algorithms/message_module_diagnostics/main.c)),
which counts framed objects, overflows and parse OK/FAIL.

| Expected | Observed |
|---|---|
| Complete objects framed consistently | ✅ Complete objects framed repeatedly |
| X, Y and payload extracted correctly | ✅ Correct and stable |
| Overflow and parse-fail counters stay at 0 in normal operation | ✅ No overflows or parse failures |
| Malformed or over-long input handled safely | ✅ Partial or invalid objects discarded and never parsed into bad output |

### MM-FR-2 and interfaces: end-to-end forwarding

**Setup:** `IO_AR1` (UART0 TX) → Tracking, `IO_AR3` (UART1 TX) → Laser →
optical → Laser Decoding, with a common ground.

- **Coordinates:** every valid JSON update produced one 10-byte frame
  (`0xAA` + X + Y + checksum). The Tracking Module accepted it (checksum OK),
  the decoded floats equalled the JSON values, and the mirrors moved.
- **Payload:** sent as ASCII plus `'\n'` and decoded optically. **The
  decoded message equalled the JSON payload**, with no corruption while the
  beam was aligned.

---

## 6. Product-level tests

**Setup:** mainframe (backbone) → Message Module → Tracking Module and Laser
Module → optical link → Laser Decoding Module. All logic runs at 3.3 V.

### T1: optical transmission of a digital message

A known message was injected, forwarded to the Laser Module, transmitted as
light and reconstructed by the Laser Decoding Module. The laser modulated
visibly and the UART stream was reconstructed correctly.

### T2: message integrity

Several messages were transmitted optically and compared with the
originals. **All received messages matched the transmitted ones exactly.**

### T3: satellite tracking using live coordinates

> **Issue:** live backbone coordinates could not be read at first. The
> backbone's UART output had the **opposite polarity** to what the PYNQ UART
> RX expects.
>
> **Mitigation:** the Tracking Module was validated on its own with injected
> representative coordinates, and the mirrors followed them correctly.
>
> **Resolution:** with the UART polarity between backbone and PYNQ
> corrected, the Message Module received live coordinates. The mirrors were
> driven continuously and **the beam followed the moving satellite model**.

### T4: continuous mirror steering

With a stream of changing coordinates, the PWM updated on every received
frame, and the mirrors followed smoothly while keeping the beam aligned.
