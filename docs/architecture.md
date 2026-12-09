# Architecture, Hardware and Wiring

Each module is an independent C program running on a PYNQ-Z2. The boards
are connected by point-to-point UART links, so every module can be tested
alone against a simple stand-in source (see `tools/` and `bringup/`).

```mermaid
sequenceDiagram
    participant MF as Mainframe
    participant MSG as Message Module
    participant TRK as Tracking Module
    participant LAS as Laser Module
    participant DEC as Laser Decoding Module

    MF->>MSG: {"coordinates":{"X":120.5,"Y":42.0},"payload":"HELLO"}
    Note over MSG: frame JSON object<br/>parse X, Y, payload
    MSG->>TRK: AA 00 00 F1 42 00 00 28 42 47  (10-byte frame)
    Note over TRK: verify checksum<br/>bilinear map → PWM duty
    TRK-->>TRK: rotate X/Y mirrors (steer beam)
    MSG->>LAS: "HELLO\n"  (UART1)
    LAS-->>DEC: laser OOK, UART waveform through free space
    Note over DEC: photodiode → 74HC14 → UART RX<br/>reassemble line
    DEC-->>DEC: Received message: "HELLO"
```

## Hardware

| Subsystem | Parts |
|---|---|
| Controllers | Xilinx PYNQ-Z2 (Zynq-7000 XC7Z020: dual Cortex-A9 + FPGA fabric), Linux, libpynq |
| Beam steering | 2 × Hitec MD245MW digital servos, each rotating a mirror (X and Y); 6 V rail from a buck converter on the 12 V backbone |
| Transmitter | 635 nm laser diode, ≤ 1 mW (Class 2), driven by a UART TX line |
| Receiver | BPW34 photodiode (reverse-biased, 3.3 V), 100 kΩ load, 74HC14 Schmitt-trigger inverter, 100 nF decoupling ([schematic](images/optical_receiver_schematic.png)) |

## Pin map

All pins are on the PYNQ-Z2 Arduino header and are assigned at runtime with
`switchbox_set_pin()`. All UARTs run at 9600 baud.

### Message Module

| Pin | Function | Connects to |
|---|---|---|
| `IO_AR0` | UART0 RX | Mainframe TX (JSON in) |
| `IO_AR1` | UART0 TX | Tracking Module `IO_AR0` |
| `IO_AR2` | UART1 RX | (unused) |
| `IO_AR3` | UART1 TX | Laser Module `IO_AR0` |

### Tracking Module

| Pin | Function | Connects to |
|---|---|---|
| `IO_AR0` | UART0 RX | Message Module `IO_AR1` (or Coordinate Simulator `IO_AR1`) |
| `IO_AR4` | PWM0 | X-mirror servo signal |
| `IO_AR5` | PWM1 | Y-mirror servo signal |

### Laser Module

| Pin | Function | Connects to |
|---|---|---|
| `IO_AR0` | UART0 RX | Message Module `IO_AR3` |
| `IO_AR1` | UART0 TX | Laser-diode driver input |

### Laser Decoding Module

| Pin | Function | Connects to |
|---|---|---|
| `IO_AR0` | UART0 RX | 74HC14 output (optical receiver) |

### Tools

| Tool | Pins |
|---|---|
| Servo calibration | `IO_AR4` PWM0 → X servo, `IO_AR5` PWM1 → Y servo (same as the Tracking Module) |
| Coordinate simulator | `IO_AR1` UART0 TX → Tracking Module `IO_AR0` |

> Every UART link needs a common ground between the boards. The mainframe's
> UART polarity must match the PYNQ input (idle high); see
> [verification T3](verification.md#t3-satellite-tracking-using-live-coordinates).

## Interface design decisions

| Decision | Rationale |
|---|---|
| Binary frame Message → Tracking, not JSON | The tracker needs only two numbers. A fixed 10-byte frame keeps its receive path trivial and deterministic, and a checksum makes corruption detectable. |
| Text with `'\n'` on the optical link | Readable on any serial terminal while debugging, and the newline gives the decoder a natural message boundary. |
| UART waveform as the optical modulation | Start and stop bits resynchronise every byte, so the receiver uses a hardware UART instead of custom sampling code. |
| Coordinates (not angles) between modules | Only the Tracking Module knows about mirrors and servos, which keeps the Message Module light and the interface independent of the mechanics. |
| Calibration constants as `#define`s | No file I/O or runtime configuration on the target; the calibration tool prints them ready to paste. |
