# Satellite Laser Communication System

[![Static analysis](https://github.com/andyan5621-commits/Satellite-Communication-System/actions/workflows/static-analysis.yml/badge.svg)](https://github.com/andyan5621-commits/Satellite-Communication-System/actions/workflows/static-analysis.yml)
![Language](https://img.shields.io/badge/language-C99-00599C?logo=c&logoColor=white)
![Platform](https://img.shields.io/badge/platform-PYNQ--Z2%20(Zynq--7000)-E01F27)
![Interfaces](https://img.shields.io/badge/interfaces-UART%20%7C%20PWM%20%7C%20optical-6f42c1)
![Tests](https://img.shields.io/badge/system%20tests-4%2F4%20passed-brightgreen)
![License](https://img.shields.io/badge/license-MIT-green)
[![Release](https://img.shields.io/github/v/release/andyan5621-commits/Satellite-Communication-System)](https://github.com/andyan5621-commits/Satellite-Communication-System/releases/latest)

An autonomous **ground-to-satellite free-space optical link**. A ground station sends a text message to a moving satellite model over a **laser beam**, and two **servo-driven mirrors** keep the beam on the satellite as it moves. The system runs on Xilinx **PYNQ-Z2** (Zynq-7000) boards, and all firmware is written in embedded C.

**Docs:** [System design](docs/system-design.md) · [Verification](docs/verification.md) · [Architecture & wiring](docs/architecture.md) · [Protocols](docs/protocol.md) · [Calibration](docs/calibration.md) · [Development path](docs/development.md)

<p align="center">
  <img src="docs/images/uart_waveform_scope.jpg" width="48%" alt="UART message waveform captured on an oscilloscope">
  <img src="docs/images/usr_msg_test_setup.jpg" width="48%" alt="PYNQ-Z2 transmitter connected to the oscilloscope for signal validation">
</p>
<p align="center"><sub>Left: the message signal (UART, 0–3.3 V) captured on the oscilloscope. Right: the PYNQ-Z2 transmitter on the validation bench.</sub></p>

---

## How it works

A mainframe (the "backbone") streams JSON containing the satellite's live position and a user message:

```json
{"coordinates": {"X": 120.5, "Y": 42.0}, "payload": "HELLO"}
```

```mermaid
flowchart LR
    MF["Mainframe<br/>(backbone)"]

    subgraph GS["Ground station"]
        MSG["Message Module<br/>JSON framing + parsing"]
        TRK["Tracking Module<br/>bilinear coordinate → PWM"]
        LAS["Laser Module<br/>UART → laser OOK"]
    end

    subgraph SAT["Satellite"]
        RX["Optical receiver<br/>BPW34 + 74HC14"]
        DEC["Laser Decoding Module<br/>UART line reassembly"]
    end

    MF -- "UART · JSON" --> MSG
    MSG -- "UART · 10-byte frame<br/>0xAA · X · Y · checksum" --> TRK
    MSG -- "UART · payload + newline" --> LAS
    TRK -- "PWM 50 Hz" --> MIR(["X / Y mirror servos"])
    LAS -- "635 nm laser" --> MIR
    MIR -- "steered beam" --> RX
    RX -- "UART (3.3 V logic)" --> DEC
```

1. The **Message Module** frames complete JSON objects from the raw UART byte stream and splits each object into a coordinate command and a message.
2. The **Tracking Module** receives the coordinates as a checksummed binary frame. It maps them to two servo duty cycles through a 4-corner bilinear calibration, which steers the beam with the X and Y mirrors.
3. The **Laser Module** drives the laser straight from a UART TX line, so the message travels as **on-off-keyed light carrying a standard UART waveform**.
4. On the satellite, a **photodiode + Schmitt-trigger** receiver turns the light back into a clean 3.3 V logic signal. The **Laser Decoding Module**'s hardware UART demodulates it and rebuilds the message line by line.

---

## Results

The system passed every product-level test in its V-model verification plan ([full report](docs/verification.md)):

| ID | Requirement | Result |
|---|---|---|
| T1 | Transmit a digital message ground → satellite over an optical (laser) channel | ✅ Pass |
| T2 | Transmitted and received messages match | ✅ Pass: all test messages matched exactly |
| T3 | Track the moving satellite using the backbone's live coordinates | ✅ Pass: beam followed the satellite model |
| T4 | Continuously steer the mirrors to keep the beam aligned | ✅ Pass: PWM updated on every frame, smooth mirror motion |

> **Integration issue found and fixed:** the backbone's UART output turned out to have the opposite polarity to the PYNQ UART input, so live coordinates were unreadable at first. The tracker was validated with injected coordinates while this was investigated. Once the polarity was corrected, the full chain ran on live backbone data. ([details](docs/verification.md#t3-satellite-tracking-using-live-coordinates))

---

## Engineering highlights

- **Streaming JSON framer.** A brace-depth state machine that is aware of string literals and escape sequences pulls complete objects out of an unbounded UART byte stream. It skips noise between objects and drops oversize objects (counted) instead of overrunning the buffer. No heap use and no JSON library.
- **Inter-board binary protocol.** The 10-byte coordinate frame is a `0xAA` start byte, two little-endian IEEE-754 floats, and an 8-bit additive checksum. The receiver resynchronises when it sees a start byte mid-frame and discards frames that fail the checksum, so line noise is rejected before it can move a mirror. This replaced an earlier 5-byte fixed-point format that had no error detection. → [docs/protocol.md](docs/protocol.md)
- **Calibrated beam steering.** The two-mirror optics couple the axes: the X deflection depends on the beam path length set by the Y mirror. Each servo's duty cycle is therefore **bilinearly interpolated from 4 measured corners (8 values)** and clamped to a safe mechanical band. An analytic mirror-geometry model (half-angle rule) and a linear-mapping variant were also built and compared. → [docs/calibration.md](docs/calibration.md), [`algorithms/`](algorithms/)
- **UART as an optical modem.** Modulating the laser with a UART waveform gives per-byte synchronisation (start and stop bits) for free. The receiver needs only a photodiode, a Schmitt trigger and a stock UART peripheral; no custom bit-sampling code is involved.
- **Tooling for repeatable bring-up.** An interactive corner-calibration tool prints paste-ready constants. A trajectory simulator streams cosine-eased sweeps and a circle at 50 Hz to test tracking without the backbone. A link-diagnostics build of the message module counts framing, parse and transmit events.
- **Documented trade-off studies.** These cover UART vs I²C, SPI, parallel GPIO and PWM signalling; servos vs steppers (DRV8825/A4988); photodiode vs phototransistor; and checksummed framing vs raw bytes. → [docs/system-design.md](docs/system-design.md)

---

## Repository layout

```
.
├── firmware/                    # Deployed firmware, one program per board
│   ├── message_module/          #   JSON framing/parsing, fan-out to tracking + laser
│   ├── tracking_module/         #   frame RX, bilinear map, mirror-servo PWM
│   ├── laser_module/            #   UART → laser diode
│   └── decoding_module/         #   optical UART RX → message lines
├── tools/
│   ├── servo_calibration/       # interactive 4-corner calibration
│   └── coordinate_simulator/    # hardware-in-the-loop trajectory generator
├── algorithms/                  # alternative / earlier algorithms kept for comparison
├── bringup/                     # first hardware experiments (UART, servo band, protocol v0)
├── docs/
│   ├── system-design.md         # requirements, signal specs, design choices, alternatives
│   ├── verification.md          # submodule + system test procedures and results
│   ├── architecture.md          # hardware, pin map, wiring
│   ├── protocol.md              # JSON input, binary frame, optical link
│   ├── calibration.md           # mirror geometry + bilinear calibration
│   └── development.md           # how the design evolved
└── Makefile
```

---

## Hardware

| Part | Used for |
|---|---|
| Xilinx **PYNQ-Z2** (Zynq-7000 XC7Z020) | One board per module role; UART and PWM routed to the Arduino header via the libpynq switchbox |
| **Hitec MD245MW** digital servos × 2 | Rotate the X and Y steering mirrors (6 V rail from a buck converter on the 12 V backbone) |
| 635 nm laser diode, ≤ 1 mW (Class 2) | Optical transmitter |
| **BPW34** photodiode, 100 kΩ load, **74HC14** Schmitt trigger, 100 nF decoupling | Optical receiver front-end, 3.3 V logic output |

<p align="center"><img src="docs/images/optical_receiver_schematic.png" width="420" alt="Optical receiver schematic: BPW34 photodiode with 100k load into a 74HC14 Schmitt trigger"></p>

Wiring and pin assignments: [docs/architecture.md](docs/architecture.md).

---

## Build and run

The code targets the TU/e **libpynq** library (`5EWC0-2023 v0.2.6`), which comes preinstalled on the course PYNQ image. Build natively on the board:

```bash
git clone https://github.com/andyan5621-commits/Satellite-Communication-System.git
cd Satellite-Communication-System

make firmware                      # the four deployed modules
make                               # everything: firmware, tools, algorithms, bring-up
make LIBPYNQ=/path/to/libpynq      # if libpynq is not in ~/libpynq-5EWC0-2023-v0.2.6
```

Run one module per board (libpynq needs raw register access, hence `sudo`):

```bash
make run-message_module      # ground station: backbone gateway
make run-tracking_module     # ground station: mirror steering
make run-laser_module        # ground station: transmitter
make run-decoding_module     # satellite: receiver
```

All 16 targets compile without warnings with `-std=c99 -Wall -Wextra` on the board's GCC 11.2, and every push is checked with [cppcheck](.github/workflows/static-analysis.yml) in CI.

**Bring-up sequence:**
1. `make run-servo_calibration`: jog the beam onto the 4 corners of the satellite plane, then paste the printed constants into `firmware/tracking_module/main.c`.
2. Connect `coordinate_simulator` → `tracking_module` and check that the beam traces the sweeps and the circle.
3. Run `laser_module` + `decoding_module` and check that the messages are reproduced exactly.
4. Connect the backbone to `message_module` for the full system.

---

## About

Designed, built and verified end to end as part of the TU/e **Communication Challenge** course (2025–2026): requirements and architecture, protocol design, firmware, the optical receiver circuit, calibration, integration and testing.

## Known limitations and future work

- **Open-loop pointing.** Accuracy rests on calibration. Feedback from the receiver (for example a quadrant photodiode) would correct drift.
- **Lightweight JSON extraction.** Targeted `strstr`/`sscanf` look-ups are fast and allocation-free, but an escaped quote inside the payload ends it early.
- **Additive checksum.** It catches every single-byte error but not reordered bytes; CRC-8 would be a drop-in upgrade.
- **No link-layer ARQ.** The optical channel is one-way, with no acknowledgements or retransmission.

## Dependencies

Builds against **libpynq** (Eindhoven University of Technology, MIT licence), which is not included in this repository.

## License

[MIT](LICENSE)
