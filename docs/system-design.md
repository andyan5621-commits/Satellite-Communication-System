# System Design

This document describes the design of the satellite laser communication
system, from product-level requirements down to the individual submodules,
together with the alternatives that were considered. It follows the V-model:
every requirement here is verified in [verification.md](verification.md).

---

## 1. Product goal

> Build an autonomous system that transmits a message from a **stationary
> ground station** to a **moving satellite** using a **laser beam** steered by
> **motor-controlled mirrors**.

### 1.1 Product-level requirements

| ID | Requirement |
|---|---|
| SYS-1 | Transmit a digital message from the ground station to the satellite over an optical (laser) channel. |
| SYS-2 | The received message must match the transmitted message. |
| SYS-3 | Track the moving satellite model using the coordinates provided by the backbone (mainframe). |
| SYS-4 | Continuously steer the mirrors to keep the laser beam aligned with the satellite. |

### 1.2 Product inputs and outputs

| Signal | Direction | Description | Type / range | Timing |
|---|---|---|---|---|
| `SAT_COORD` | in | Live satellite position from the mainframe | ASCII JSON over UART; `0…X_MAX`, `0…Y_MAX` | Asynchronous, sent on every position update |
| `USR_MSG` | in | User text message entered at the ground station | ASCII (0–127) over UART, terminated by `'\n'` | Asynchronous |
| `Motor_Drive` | out | Servo control for the two steering mirrors | PWM, 0–3.3 V logic | 20 ms period (50 Hz) |
| `Decoded_Message` | out | Message reconstructed at the satellite | ASCII (0–127) text | Each time a full line is decoded |

---

## 2. Architecture

The product is split into five submodules: four functional modules, plus the
communication submodule that connects them.

```mermaid
flowchart LR
    MF["Mainframe"] -- "UART · JSON" --> MSG["Message<br/>Module"]
    MSG -- "UART · coordinates" --> TRK["Tracking<br/>Module"]
    TRK -- "PWM" --> MIR(["Mirror<br/>movement"])
    MSG -- "UART · message" --> LAS["Laser<br/>Module"]
    LAS -- "optical channel<br/>(UART pattern)" --> DEC["Laser Decoding<br/>Module"]
    DEC --> OUT(["Message<br/>output"])
```

| Submodule | Goal |
|---|---|
| **Communication** | Move data between the backbone and all submodules, and make sure the coordinates and the message each reach the right module reliably. |
| **Message Module** | Receive and parse the mainframe's JSON. Send the coordinates to the Tracking Module and the payload to the Laser Module. |
| **Tracking Module** | Turn satellite coordinates into PWM for the two mirror servos so that the beam stays on the satellite. |
| **Laser Module** | Turn the digital message into light pulses. |
| **Laser Decoding Module** | Detect the light pulses, turn them back into a UART logic signal and rebuild the message. |

### 2.1 Submodule requirements

| ID | Submodule | Requirement |
|---|---|---|
| COM-1 | Communication | Use a UART-based protocol for data exchange between the mainframe and all submodules. |
| COM-2 | Communication | Handle reception and forwarding of the user message and the intermittent coordinate updates. |
| COM-3 | Communication | Route each piece of information to the correct target module. |
| MM-FR-1 | Message | Parse the mainframe's JSON strings, ideally with zero overflows or parse failures. |
| MM-FR-2 | Message | Send the coordinates to the Tracking Module and the message to the Laser Module. |
| TM-FR-1 | Tracking | Accept the coordinates over UART and convert them to `float` for computation. |
| TM-FR-2 | Tracking | Generate the PWM that rotates the two mirrors so the laser points at the target. |
| LM-FR-1 | Laser | Convert the incoming digital message stream into a modulated optical signal. |
| LM-FR-2 | Laser | Operate continuously while valid data is present at the input. |
| LD-FR-1 | Laser Decoding | Receive the optical signal with an optical sensor. |
| LD-FR-2 | Laser Decoding | Convert the optical signal into an electrical signal with a circuit. |
| LD-FR-3 | Laser Decoding | Convert the electrical signal into a message via UART (LCD display optional). |

### 2.2 Internal signals

| Signal | From → To | Specification | Notes |
|---|---|---|---|
| `SAT_COORD` | Message → Tracking | Binary frame over UART; X, Y as `float32` in satellite-plane units (cm), range 0–200 | See [protocol.md](protocol.md#2-message-module--tracking-module-binary-coordinate-frame) |
| `USR_MSG` | Message → Laser | ASCII over UART, 0–3.3 V logic, `'\n'`-terminated | 3.3 V matches the PYNQ-Z2 I/O, so no level shifting is needed |
| `Laser` | Laser → Laser Decoding | Optical, on-off keyed; 635 nm, ≤ 1 mW (Class 2) | Carries the UART waveform through free space |

**Alternatives considered for the internal signals**

- *Send mirror angles instead of coordinates.* The Message Module could convert
  coordinates to angles before sending. This was rejected because it adds load
  to the Message Module (which handles both data paths) and couples it to the
  optics. Coordinates keep the interface independent of the mechanics.
- *5 V TTL signalling instead of 3.3 V.* A larger voltage swing gives a better
  noise margin. However, the PYNQ-Z2 is not 5 V tolerant, so level shifting
  would be needed, adding parts, wiring-error risk and crosstalk on longer
  wires. 3.3 V was kept.
- *Express the optical signal as power (mW) or as logic states.* Power is the
  unit used by laser-safety classes. A logic-level ON/OFF view simplifies
  receiver design. In practice the design uses both views: the optical power
  sets the safety class, and the receiver thresholds the light into logic
  levels.

---

## 3. Communication submodule

### 3.1 Protocol choice: UART

UART is used for every link: backbone → Message, Message → Tracking,
Message → Laser, and (optically) Laser → Laser Decoding.

| Parameter | Value | Reason |
|---|---|---|
| Baud rate | 9600 bit/s | Fast enough for short JSON and ASCII messages; slow enough for robust bit sampling between independent boards and through the optical link |
| Data bits | 8 | One ASCII character per UART frame |
| Logic level | 3.3 V | Native PYNQ-Z2 I/O |
| Mode | Asynchronous, point-to-point | No shared clock is needed between separate boards |

The UARTs are AXI UART Lite cores in the PYNQ overlay, so their framing is
fixed in hardware. libpynq exposes them as `UART0`/`UART1`, and the switchbox
routes them to any Arduino-header pin at runtime.

### 3.2 Alternatives evaluated

| Option | Advantages | Disadvantages |
|---|---|---|
| **Parallel GPIO** | High throughput, no protocol overhead | Many wires and pins; needs tight timing between boards (bit skew); degrades over longer cables |
| **PWM-encoded data** | Tolerant of voltage noise (only timing matters); trivial to generate | One period per value, so very low data rate; one channel per value, which wastes pins |
| **I²C** | Two wires, multi-device addressing, built-in ACK/NACK | 100–400 kHz shared bus; pull-ups needed; a shared bus between independent boards adds failure modes |
| **SPI** | Multi-Mbit/s, full duplex, deterministic timing | Four wires per link; distributing a clock between independent boards is fragile; no built-in error detection |
| **UART** ✔ | Byte-serial, a natural fit for ASCII and JSON; asynchronous (no shared clock); hardware support on PYNQ; start/stop framing; full duplex | Lower raw throughput; only basic error detection, so the coordinate link adds its own checksum |

**Decision:** UART. It carries text without re-encoding, needs no clock
between boards (the backbone and the satellite receiver are physically
separate), is supported by the PYNQ hardware, and its start and stop bits
are exactly what makes it usable as an **optical modem**.

---

## 4. Message Module

**Goal:** split each JSON object from the backbone into the coordinates (for
tracking) and the message (for the laser).

**Design:**

1. **Framing.** Bytes are collected into a buffer only between a top-level
   `{` and its matching `}`. Brace depth is counted outside string literals
   only, and escape sequences are honoured. Partial objects and noise are
   discarded, and objects longer than the buffer are dropped and counted.
2. **Parsing.** The parser looks up `"coordinates"` → `"X"` / `"Y"` and reads
   the numbers after the colon into `float`. For `"payload"` it copies the
   text between the quotes.
3. **Forwarding.**
   - The coordinates are packed into the 10-byte frame
     `[0xAA][X:4][Y:4][checksum]` and sent on UART0.
   - The payload plus `'\n'` is sent on UART1 to the Laser Module.

**Why a framed, checksummed coordinate link?** UART is a bare byte stream.
If a byte is lost or inserted (noise, a cable unplugged, a reset), the
receiver goes out of phase and decodes garbage. The coordinates drive
mechanical motion, so they get:

- a **start byte** (`0xAA`) as a resynchronisation anchor, and
- an **8-bit additive checksum** `C = (Σ frame[0..8]) mod 256`, so corrupted
  or misaligned frames are detected and dropped.

| Alternative: raw bytes, no start byte or checksum | |
|---|---|
| Pros | Simpler frame, one byte less per frame, no reserved values |
| Cons | Cannot resynchronise after noise and may stay misaligned; a single bit flip is accepted as valid data; a misaligned frame cannot be told apart from a valid one |

**Decision:** framed and checksummed. The 2-byte overhead is negligible at
this update rate, and corrupted data never reaches the servos.

---

## 5. Tracking Module

**Goal:** keep the laser on the satellite by rotating two servo-driven
mirrors.

**Design:**

1. Receive the frame, verify the checksum, and decode X and Y as `float`.
2. Normalise into the calibrated rectangle: `u = x / X_MAX`, `v = y / Y_MAX`.
3. For each servo, bilinearly interpolate between the duty cycles measured
   at the four corners:

   `d = (1−u)(1−v)·d₀₀ + u(1−v)·d₁₀ + (1−u)v·d₀₁ + uv·d₁₁`

4. Clamp to the safe duty band and write the PWM (20 ms period).

Each corner's influence grows as the target approaches it, which gives a
smooth, continuous map that is exact at the calibration points.
[calibration.md](calibration.md) covers the geometry, the calibration
procedure and the analytic alternative.

### 5.1 Actuator choice: servos vs steppers

| Option | Advantages | Disadvantages |
|---|---|---|
| **Stepper + driver** (DRV8825 / A4988, 1.8°/step with micro-stepping) | Very fine positioning; high holding torque | Separate 8–45 V supply, current-limit tuning and cooling; resonance; more wiring; open loop with no position feedback |
| **Hitec MD245MW digital servo** ✔ | Pulse width sets the angle directly (1500 µs neutral, about 900–2100 µs ≈ ±60°); internal closed-loop position control; smooth and quiet; ~0.13 s/60° at 6 V; single 5–6 V rail | Less torque and resolution than micro-stepped steppers |

**Decision:** servos, powered at 6 V from a buck converter on the 12 V
backbone and driven by the PYNQ-Z2 PWM. Steppers would only be worth it if
higher torque or sub-degree precision became necessary.

---

## 6. Laser Module

**Goal:** transmit the message as light.

The Laser Module forwards the Message Module's UART stream to the laser
driver, so the diode switches on and off with the UART waveform itself.

| Alternative | Advantages | Disadvantages |
|---|---|---|
| Analog intensity modulation (several power levels per symbol) | More bits per symbol | Incompatible with UART framing; the receiver needs multi-level amplitude classification, which is sensitive to alignment and ambient light |
| **On-off keying with the UART waveform** ✔ | Binary threshold at the receiver; UART framing and timing reused end to end | One bit per symbol |

---

## 7. Laser Decoding Module

**Goal:** turn the received light back into the original message.

**Hardware** (see the [schematic](images/optical_receiver_schematic.png)):

| Component | Value | Role |
|---|---|---|
| Photodiode | BPW34 | Reverse-biased from 3.3 V; photocurrent proportional to light |
| Load resistor | 100 kΩ | Converts photocurrent into a sensing-node voltage (≈ 0 V when dark) |
| Schmitt-trigger inverter | 74HC14 | Two thresholds plus hysteresis turn the slow analog node into clean 0 / 3.3 V edges |
| Decoupling capacitor | 100 nF | Supply decoupling |
| Supply | 3.3 V | Output directly compatible with the PYNQ UART RX |

**Software:** UART0 RX is routed to the receiver output. Bytes are buffered,
`'\r'` is ignored and `'\n'` completes a message, which is then printed.
Messages longer than the buffer are flagged as truncated, and the rest of the
line is discarded. Bit timing, start/stop detection and byte assembly are all
done by the UART hardware.

| Alternative | Advantages | Disadvantages |
|---|---|---|
| Phototransistor + resistor | Internal gain, so it is more sensitive in low light and over longer distances; fewer parts | Slower response, more temperature-dependent, more sensitive to ambient light |
| **Photodiode + Schmitt trigger** ✔ | Fast, linear response; hysteresis rejects noise and slow edges | Small signal that needs a high-value load resistor |
