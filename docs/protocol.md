# Communication Protocols

There are three links: mainframe → message module (JSON), message module →
tracking module (binary frame), and message module → laser → decoder (text
line over the optical channel). Every link is UART at **9600 baud**, using
the PYNQ overlay's AXI UART Lite cores (framing fixed in hardware), at
3.3 V logic.

---

## 1. Mainframe → Message Module: JSON stream

A continuous stream of JSON objects on UART0 RX. The fields used are:

```json
{
  "coordinates": { "X": 120.5, "Y": 42.0 },
  "payload": "HELLO"
}
```

| Field | Type | Used for |
|---|---|---|
| `coordinates.X`, `coordinates.Y` | number | Target position in target-area units (`0..200` by default) |
| `payload` | string | Message to transmit over the laser (max 127 chars) |

Either field may be absent. Coordinates and payload are handled independently,
and other fields are ignored.

### Stream framing

Objects are cut out of the raw byte stream by a small state machine:

```
             '{'                      '{' / '}' outside string: depth ±1
  IDLE  ─────────────►  IN_OBJECT  ◄──────────────────────────────────┐
   ▲                      │   │                                       │
   │   depth == 0         │   └── '"' toggles in_string; '\' escapes  │
   └──────────────────────┘        next char inside strings  ─────────┘
        (emit object)

  overflow (> 255 bytes) → drop object, back to IDLE
```

- Bytes outside an object (noise, line endings) are ignored.
- Braces inside string literals don't affect depth, and escaped quotes don't
  end a string.
- Only the most recent complete object is processed in each loop iteration.

---

## 2. Message Module → Tracking Module: binary coordinate frame

| Offset | Size | Content |
|---|---|---|
| 0 | 1 | Start byte `0xAA` |
| 1 | 4 | `X`: IEEE-754 float32, little-endian |
| 5 | 4 | `Y`: IEEE-754 float32, little-endian |
| 9 | 1 | Checksum: `(sum of bytes 0..8) mod 256` |

**Example:** `X = 120.5, Y = 42.0`

```
AA | 00 00 F1 42 | 00 00 28 42 | 47
^    X = 120.5     Y = 42.0      checksum
```

**Receiver behaviour** (`recv_frame_blocking()` in the tracking module):

1. Discard bytes until `0xAA`.
2. Collect the next 9 bytes. If another `0xAA` arrives before the frame is
   complete, restart the frame from that byte (resync).
3. On 10 bytes, compare the checksum. If it matches, decode the floats and act.
   If not, drop the frame silently and go back to step 1.

The floats are packed byte-by-byte with shifts on the sender, so the frame
format doesn't depend on host endianness.

### Evolution

The first prototype ([`bringup/coordinate_frame_v0`](../bringup/coordinate_frame_v0/main.c))
sent 5 bytes: `0xAA`, then X and Y as `uint16` centi-degrees, with no
integrity check. It passed its loopback test (`AA 18 2F 4A 23` →
`Received: 120.56, 90.34`; see [verification](verification.md#com-t1-coordinate-frame-v0-loopback)). The final format adds the checksum and resync logic, and
switches to floats in target-area units so the angle and servo details stay
inside the tracking module.

---

## 3. Message Module → Laser → Decoding Module: optical text link

```
payload bytes ... '\n'
```

- The message module sends the payload followed by `'\n'` on UART1 TX.
- The laser module forwards every byte unchanged to its UART0 TX pin, which
  drives the laser. The light is therefore on-off keyed with the UART
  waveform, including start and stop bits.
- The decoding module's UART0 RX, fed by the optical receiver circuit,
  recovers the bytes:
  - `'\r'` is ignored,
  - `'\n'` ends a message, which is then printed,
  - messages longer than 127 characters are truncated and reported as
    `TRUNCATED`.
