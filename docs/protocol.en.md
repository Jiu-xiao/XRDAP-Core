# XR-DAP Link Framing and XR Vendor Extension

[中文](protocol.md)

This document describes the protocol between the XR-DAP probes (XRDAP-ESP, XRDAP-F103C8, XRDAP-CH32) and host tools: the frame format XRDAP-ESP uses to carry CMSIS-DAP packets over serial and TCP, the XR vendor extension commands every probe implements (protocol version 2; 0x80 to 0x85 are data commands; 0x86 is Wi-Fi configuration, XRDAP-ESP only) and the rule that the probe is used over one link at a time, the probe identity and mDNS advertisement, how the ESP32-C3 USB port separates the DAP link from the command line, the USB/IP virtual device served by `xrdap share usbip`, the zero-length packet USB hosts must send, and the link between two radio probes. DAP packets on USB use the CMSIS-DAP v2 Bulk endpoints without any extra framing. These rules are implemented in `xrdap/` of this repository: serial frames in `xrdap/serial/`, the executor in `xrdap/session/`, the control port in `xrdap/control/`, the vendor extension in `xrdap/vendor/`, the radio link in `xrdap/radio/`.

All integers are little-endian. Spaces in hexadecimal examples are for readability only.

Contents: 1 Serial frames; 2 TCP frames; 3 XR vendor extension (3.1 rules and one link at a time, 3.2 status and reply space, 3.3 items, 3.4 commands, 3.5 sampling, 3.6 SWD access, 3.7 0x86, 3.7.1 control port, 3.8 byte examples); 4 Probe identity and discovery (DAP_Info, mDNS); 5 The ESP32-C3 USB port; 6 USB/IP virtual device; 7 Notes for USB hosts; 8 Radio link between two probes (8.1 packets, 8.2 sessions, 8.3 control port operations, 8.4 channels).

## 1. Serial frames

The serial frame has the same format as libxr's Topic packed frames. On the firmware side it is implemented by `xrdap/serial/` of this repository (`Framer` assembles frames, `SerialLink` sends and receives); on the host side by the `xrdap` library of XRDAP-Host (`transport::serial`).

```
prefix 0x5A(1) + data_len(3) + topic_crc32(4) + timestamp_us(6) + version(1) + header_crc8(1) + payload(data_len) + crc8(1)
```

| Field | Content |
|---|---|
| prefix | Fixed `0x5A` |
| data_len | Payload length in bytes, 24 bits |
| topic_crc32 | CRC32 of the topic name. The request topic is `dap_req` (`0xDC8309C5`), the response topic is `dap_resp` (`0x89E1A688`) |
| timestamp_us | 48 bits. The probe fills in its own microsecond time in responses; requests carry 0 and the probe ignores it |
| version | Fixed `0x01` |
| header_crc8 | CRC8 of the first 15 bytes |
| payload | `n(2) + DAP packet(n)`, where n is the DAP packet length; no padding |
| crc8 | CRC8 of the header and payload |

CRC8 uses the reflected polynomial `0x8C` with initial value `0xFF`. CRC32 uses the reflected polynomial `0xEDB88320`, initial value `0xFFFFFFFF` and no final inversion (the value for `"123456789"` is `0x340BC6D9`).

Example: the complete frame for the request `DAP_Info(0xFF)` (query packet size; the DAP packet is `00 FF`):

```
5A 04 00 00 C5 09 83 DC 00 00 00 00 00 00 01 B1 02 00 00 FF 32
```

The probe parses frames by these rules:

- Frames whose length is a multiple of 64 are followed by one 0x00 pad byte; receivers ignore bytes before 0x5A. A USB-serial bridge (CP210x, CH343, USB Serial/JTAG) carries data to the host in 64-byte full-speed bulk packets, and data that fills whole packets reaches the host program only when the next short packet arrives; the pad makes the last packet short. The probe pads its response frames this way.
- If the header CRC8 is wrong, version is not 1, the topic is not `dap_req`, or data_len is smaller than 2 or larger than 2 + the packet size (from DAP_Info), the current candidate frame is discarded and parsing restarts at the next `0x5A` in the buffer.
- A wrong trailing CRC8 likewise discards the frame and resynchronises.
- A frame with n larger than the packet size or n + 2 larger than data_len is discarded without a response.
- A discarded request gets no response; the host handles it as a timeout. When `xrdap share` gets no response from the probe within the response timeout (`--timeout-ms`, default 2000 ms), or a serial, USB or TCP read or write to the probe fails, it ends that debug tool's connection and reports the reason. `DAP_TransferAbort` (0x07) is forwarded to the probe as usual; it has no response under CMSIS-DAP, so `xrdap share` sends nothing back to the debug tool, and over serial the host discards the probe's n = 0 frame.

Requests and responses correspond one to one. The host sends one request at a time and sends the next after receiving the response. For a command with no response content, n in the response frame is 0.

The firmware baud rate is 4 000 000 (`kSerialBaud` in XRDAP-ESP `firmware/esp32sx/main/config.hpp` for the S2 and S3; the C3 uses USB Serial/JTAG, where the baud rate has no effect; the classic ESP32 is limited to 921 600 by its on-board USB-UART chip, see `firmware/esp32/main/config.hpp`), 8 data bits, no parity, 1 stop bit, no flow control.

A serial port has no notion of connecting or disconnecting. With the connection on serial, 5 seconds without any request make it lapse, see section 3.1.

## 2. TCP frames

The probe's TCP port 3241 and the listening port of `xrdap share openocd` use the same frame, matching OpenOCD `cmsis-dap backend tcp`:

```
"DAP\0"(4) + length(2) + type(1) + reserved(1) + DAP packet
```

Type 1 is a request, type 2 is a response, types 3 and 4 are a control request and a control answer (section 3.7.1); the reserved byte is 0. The length is the number of DAP packet bytes that follow.

- Only one client is served at a time; requests are executed and answered in order. When the client disconnects the TCP session ends (section 3.1).
- The probe closes the connection when it receives an invalid header (wrong magic, type other than 1 or 3, length 0 or larger than 1024).
- A command with no response content (for example `DAP_TransferAbort`) gets no TCP frame back.
- `xrdap share openocd` strips the 8-byte header from a TCP frame, hands the DAP packet to the probe (wrapped in a serial frame when the link is serial), and converts responses back; it does not interpret DAP content. After the client disconnects it sends `84 00` (stop sampling) to the probe once.

## 3. XR vendor extension

This section is protocol version 2 and is not compatible with version 1: version 1's SUB_SET and SUB_CTRL start are merged into SUB_START, and INFO no longer reports an access time. The host sends INFO first and does not use the extension unless the version is 2.

### 3.1 Rules

- The commands use the CMSIS-DAP vendor command range: 0x80 to 0x85 are data commands (sections 3.2 to 3.6), 0x86 is Wi-Fi configuration (section 3.7, XRDAP-ESP only). USB, TCP, serial and radio carry the same packets.
- A command the probe does not support is answered with the single byte `0xFF`, the standard CMSIS-DAP behaviour. A host that gets `FF` for INFO knows the probe does not implement the extension.
- SWD only. The target is treated as little-endian; values are the raw bytes in target memory.
- The host resolves variable addresses (symbol table, DWARF); the probe only handles addresses.
- Before using the extension commands, the host connects with `DAP_Connect` in SWD mode (port 0 or 1) and makes sure the target is reachable. The probe does not connect on the host's behalf; without a connection in the current session READ, WRITE and SUB_START return 0x04. After `DAP_Disconnect` or the end of the session, `DAP_Connect` is needed again.
- After READ, WRITE or sampling, the host must treat DP SELECT, AP CSW and TAR as unknown and write them again. OpenOCD caches these registers, so the extension commands and OpenOCD are not mixed on one connection.

#### One link at a time

That the probe is used over one link (USB, serial, TCP, radio peer) at a time is up to the user; the probe does not arbitrate: there is no session owner, no queue and no busy reply. Every command runs whoever sends it; when two links send commands at once, the probe runs one at a time and the others wait, not necessarily in arrival order: USB commands go first, so a command from another link runs only when no USB command is waiting and can wait behind several of them, and the other links take turns. Using two links at once can corrupt the SWD state.

`DAP_Connect` (port 0 or 1) notes the link it came from. This connection lapses in the cases below; the extension commands then need a new `DAP_Connect`, and sampling in progress stops:

| Case | Connection that lapses |
|---|---|
| `DAP_Disconnect` is sent (refused with `FF` while sampling) | the connection, on any link |
| A TCP client disconnects, the serial link stops | when the connection is on that link |
| No serial request for 5 s | when the connection is on serial |
| USB bus reset (unplugged or host reset) | when the connection is on USB |
| Radio session id changes or is 0, or no ping within the lease | when the connection is on the radio peer (XRDAP-CH32) |

When the connection is not on the link that was lost, nothing happens.

While sampling runs, a `DAP_Connect` on the link that started it means its host came back (the old one is gone without a `DAP_Disconnect`, for example killed): the probe ends the old connection and sampling and connects afresh. A `DAP_Connect` on another link is still answered `FF` (during sampling only `DAP_Info`, `DAP_HostStatus` and the vendor commands pass).

With the connection on serial, the host sends a request at least every 5 s (SUB_READ will do).

USB connecting and disconnecting (the host opens or closes USB, re-enumerates) belongs to USB alone: only when the connection is on USB or there is none does the probe reset the SWD and DAP state because of it; with the connection on another link, its SWD connection, clock and settings stay as they are.

The host should send `DAP_Disconnect` when it exits (XRDAP-Host does): closing a USB device on Windows produces no USB event, so this command is the only way the probe learns that the connection ended.

When earlier commands in a `DAP_ExecuteCommands` have used up the space in the packet and only 5 bytes are left for a READ whose reply needs 10, that READ is answered `81 03` and not executed. With only 1 byte left it is `FF`.

#### Sampling

Sampling belongs to the session that started it:

- From start to stop, only `DAP_Info` (0x00), `DAP_HostStatus` (0x01) and 0x80 to 0x86 are accepted. Every other command is answered with the single byte `0xFF` and not run.
- READ and WRITE may be used while sampling; they take turns with sampling on SWD and can cause skipped ticks.
- Sampling stops on SUB_CTRL stop (`84 00`) or when the session that started it ends. The frames left in the buffer stay; the next session can still read them with SUB_READ until the next SUB_START or clear.

### 3.2 Requests, responses and status

A request is `command byte + arguments`; a response is `command byte + overall status + data`, with the command byte echoed. When the overall status is not 0 the response has only these two bytes, except for SUB_READ's 0x02 (see section 3.4).

A request whose length does not match the count field in the command returns 0x01 and is not executed.

Reply space: before a vendor command runs, the probe works out from the request how many bytes its reply needs and compares that with the space it may write this time. The space is the packet size from DAP_Info (1024 bytes on XRDAP-ESP and XRDAP-CH32, 512 bytes on XRDAP-F103C8); inside `DAP_ExecuteCommands` it is the part of that packet not used yet. Vendor commands may sit inside `DAP_ExecuteCommands` and `DAP_QueueCommands`, as in the CMSIS-DAP reference implementation; the commands of a container are back to back and each one's length follows from its own content (READ, WRITE and SUB_START from the item count and the items, INFO 1 byte, SUB_CTRL 2, SUB_READ 3, 0x86 by operation: query 2, save 3 + ssid_len + 1 + pw_len, clear 3); a container with a length that cannot be worked out answers `7F FF` as a whole. With less than 2 bytes of space the reply is `FF` alone; when the whole reply does not fit it is `command 03`; in both cases the command does not run and nothing is written past the given space. The READ reply is 3 + Σ(3 + size) bytes, WRITE 3 + 3 × count, INFO 22, SUB_START and SUB_CTRL 2, SUB_READ at least 24.

| Overall status | Meaning |
|---|---|
| 0x00 | Success; see the item status for each item |
| 0x01 | Invalid argument: length mismatch, count of 0, size not 1/2/4/8, more than 8 dereferences, period of 0, div of 0 or phase ≥ div, reserved flag bits not 0, undefined SUB_CTRL op |
| 0x02 | State not allowed: SUB_START while sampling; SUB_READ while not sampling (the reply still carries data) |
| 0x03 | Insufficient resources: more than 32 items, the reply does not fit the space left, more than 8 distinct APs in one sampling run, the frame with every item due does not fit the buffer |
| 0x04 | No target connected: no `DAP_Connect` in this session yet, or reading an AP's CSW failed |
| 0x05 | Busy: a reserved value the current firmware no longer sends (section 3.1) |

Item status (one byte per item for READ and WRITE; in sample frames only 1 bit marks success or failure):

| Item status | Meaning |
|---|---|
| 0x00 | Success |
| 0x10 + k | SWD returned FAULT or timed out while reading the pointer at level k (0 to 7) |
| 0x1F | SWD failure on the final read or write (including a sticky error detected after a write) |
| 0x20 + k | The read address at level k is not 4-byte aligned |
| 0x2F | The final address is not aligned to size (4-byte alignment when size is 8) |
| 0x30 + k | The pointer read at level k is 0; stop |

### 3.3 Items

An item describes the location of one variable, through at most 8 levels of pointers.

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | ap: MEM-AP index |
| 1 | 2 | id: chosen by the host, echoed in the response |
| 3 | 1 | size: 1, 2, 4 or 8 |
| 4 | 4 | base: start address |
| 8 | 1 | n: number of dereferences, 0 to 8 |
| 9 | 2xn | deref_off[i], i16, i = 0 to n-1 |
| 9+2n | 2 | final_off, i16 |

An item is 11 + 2n bytes. A WRITE item is followed by `size` bytes of value; a sampling item is followed by `div(2)` and `phase(2)`; a READ item has no extra fields.

The probe computes the final address as follows:

```
cur = base
for i in 0..n-1:
    addr = cur + sign_extend(deref_off[i])      // 32-bit wraparound
    addr not a multiple of 4  -> item status 0x20+i, stop
    p = read32(addr)                             // SWD failure -> 0x10+i, stop
    p == 0                    -> item status 0x30+i, stop
    cur = p
addr = cur + sign_extend(final_off)
addr not a multiple of size (4 when size is 8) -> 0x2F, stop
read or write size bytes                         // SWD failure -> 0x1F
```

With n equal to 0 the item accesses `base + final_off` directly. A base of 0 is legal (address 0 is valid on Cortex-M); only a pointer read back as 0 counts as null. Array indexing and linked-list traversal are expanded by the host into multiple items.

### 3.4 Commands

#### 0x80 INFO

Request: `80`

The response is always 22 bytes:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | 0x80 |
| 1 | 1 | Overall status |
| 2 | 1 | Protocol version, currently 2 |
| 3 | 4 | Feature bits: bit0 READ, bit1 WRITE, bit2 sampling, bit3 8-byte access, bit4 Wi-Fi configuration (0x86), bit5 control port (3.7.1), bit6 compact frames (3.5), bit7 multi-packet SUB_START (3.4); 0xFF on XRDAP-ESP (0xEF without Wi-Fi configuration), 0xEF on XRDAP-CH32, 0xCF on XRDAP-F103C8 (older firmware without multi-packet SUB_START: 0x7F, 0x6F, 0x4F; without compact frames: 0x3F or 0x1F, 0x2F, 0x0F) |
| 7 | 2 | Maximum items per request or sampling run: 32 |
| 9 | 1 | Maximum dereference depth: 8 |
| 10 | 4 | Ring buffer size in bytes: 16384 on XRDAP-ESP (4096 on the ESP32-S2), 4096 on XRDAP-F103C8 and XRDAP-CH32 (2048 on the CH32V305 and CH32V208 boards) |
| 14 | 8 | Current probe time, µs |

#### 0x81 READ

Request: `81 count(1) item…`, count from 1 to 32.

Response: `81 status count(1)`, then per item `id(2) item_status(1) value(size)`. A failed item's value is all zeros.

#### 0x82 WRITE

Request: `82 count(1) (item value)…`, where value is size bytes in target byte order.

Response: `82 status count(1)`, then per item `id(2) item_status(1)`.

Items are executed in order; what has been written is not rolled back, and a failing item does not affect later ones. An 8-byte write is two 32-bit writes and is not atomic.

#### 0x83 SUB_START

Supports either a single-packet configuration (`MORE=0`, `APPEND=0`) or, when INFO feature bit7 (multi-packet `SUB_START`) is set, staging items across multiple packets: packets with `MORE` set only stage items, and the final packet with `MORE=0` validates and starts sampling.

Request: `83 period_us(4) flags(1) count(2) (item div(2) phase(2))…`

- period_us: tick period, greater than 0; for multi-packet configurations, the final `MORE=0` packet selects the effective period and `bit0`/`bit1` flags.
- flags: bit0 = 0 overwrites the oldest frame when the buffer is full, bit0 = 1 drops the new frame; bit1 = 1 makes SUB_READ use compact frames (section 3.5; only when INFO feature bit6 is set, otherwise answers 0x01); bit2 (`MORE`) = 1 stages the items and waits for further packets, replying `0x00`; bit3 (`APPEND`) = 1 appends to previously staged items (`0x02` if nothing is staged), bit3 = 0 clears any prior staged items first; bits 4..7 must be 0.
- count: items in this packet, up to the maximum reported by INFO (default 32; the combined staged total must also stay within that limit).

Response: `83 status`

- SUB_START while sampling returns 0x02 and does not affect the running sampling. `APPEND=1` with no staged items also returns 0x02.
- Invalid arguments return 0x01; total items above the INFO maximum, more than 8 APs, or a worst scheduled tick frame that with its ring header exceeds the ring buffer or a single `SUB_READ` reply limit returns 0x03.
- No `DAP_Connect` in this session, or a failed CSW read of an AP, returns 0x04.
- Any failing `SUB_START` (other than `0x02` while already sampling) or `SUB_CTRL` (stop/clear) clears staged items.
- When the final `MORE=0` request succeeds, the buffer and both counters are cleared, the tick index starts at 0, and tick 0 is sampled at once.

The probe does not estimate the frame time and does not refuse a period as too short. Whether sampling keeps up is judged at run time only: skipped ticks, dropped frames and the bytes left in the buffer, all in the head of every SUB_READ response (section 3.5).

#### 0x84 SUB_CTRL

Request: `84 op(1)`; op 0 stops, op 2 clears the buffer and the counters. Other ops return 0x01.

Response: `84 status`

- Stop: replies after the tick in progress has been read, and returns 0x00 also when not sampling. Frames left in the buffer can still be read with SUB_READ.
- Clear: also allowed while sampling; the counters count again from 0.

#### 0x85 SUB_READ

Request: `85 max_bytes(2)`

A 24-byte response head, followed by frames:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | 0x85 |
| 1 | 1 | Overall status: 0x00 sampling, 0x02 not sampling |
| 2 | 8 | Current probe time, µs |
| 10 | 4 | Frame bytes left unread in the buffer (length heads excluded) |
| 14 | 4 | Accumulated dropped frames |
| 18 | 4 | Accumulated skipped ticks |
| 22 | 2 | Number of frames returned |
| 24 | … | Frames |

Only whole frames are returned; their total length does not exceed `min(max_bytes, reply space - 24)`, counted after encoding for compact frames. The frame count is 0 when the buffer is empty. With status 0x02 the response still carries the full head and frames: the host learns that sampling has stopped (for example because its session ended) and keeps reading until no bytes are left. Both counters are cleared on a successful SUB_START and on op 2.

### 3.5 Sampling

#### Ticks

- The tick timer is the only clock. Its interrupt adds 1 to the tick count every period and wakes sampling only when the count reaches the next tick to sample; on waking, sampling reads the count, and the newest tick is the count value k. The time base only stamps frames.
- After a successful SUB_START the count is cleared, tick 0 is sampled at once, and one more tick comes every period.
- An item is sampled on ticks where `(k + phase) % div == 0`. A div of 1 samples every tick; phase staggers slow items. Items due in one tick are read in the order given in SUB_START.
- A tick with no item due produces no frame.

#### Frame format

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | Tick index k |
| 4 | 6 | Timestamp, µs, taken when the tick starts reading |
| 10 | ceil(m/8) | Status bitmap, m is the number of items due; due item i maps to bit i (low bit first), 1 means failed |
| … | … | Values of the due items in due order, size bytes each, all zeros on failure |

The items due are derived from k and each item's div and phase, so they are not listed in the frame.

#### Compact frames

When flags bit1 of SUB_START is 1, SUB_READ encodes its frames compactly until the next SUB_START. Only the encoding in the reply changes: the buffer still keeps the full frames above, and the buffer size, overwriting and dropping, and the bytes left (counted in full frames) are unchanged.

- The first frame of every reply is a full frame as above. Every reply decodes on its own, without the previous reply.
- Every later frame:

| Field | Size | Contents |
|---|---|---|
| h | variable | `(Δk << 1) \| f`: Δk is this frame's tick index minus the previous frame's in the reply (at least 1; more after skipped ticks or dropped frames); f = 1 when a due item failed |
| Δt | variable | This frame's timestamp minus the previous frame's, µs, wrapping at 48 bits |
| Bitmap | ceil(m/8) | Only when f = 1, as in a full frame; f = 0 means every due item succeeded |
| Values | … | As in a full frame |

- Variable fields are unsigned LEB128: 7 bits per byte, low bits first; the top bit is 1 when more bytes follow.
- Sampling every tick with no failure at a 1 ms period, the head is 3 bytes (11 in a full frame): a frame of one 4-byte item drops from 15 to 7 bytes, eight items from 43 to 35, 32 items from 142 to 134.

- The timestamp comes from libxr's Timebase: the probe's monotonic microsecond time, 48 bits, the same clock as the probe time in INFO and SUB_READ. The time axis is not reset when sampling starts; the tick index restarts from 0. After a probe restart the time axis starts from 0.
- Items in one frame are read one after another, so variables in the same frame are not sampled at the same instant.
- Aligning to the host clock: record the host time before and after an INFO or SUB_READ request, pair the midpoint with the probe time in the response, and take the offset; the error is about half a round trip. Every SUB_READ can refresh the offset.

#### Keeping up and skipped ticks

- When sampling wakes, every tick between the last one sampled and the current count that was not sampled counts as skipped and accumulates in the skipped tick count; the tick index then has a gap. The probe does not make up ticks and does not lower the rate or drop items by itself.
- When the next tick arrives while a tick is still being read, that tick is not made up; sampling waits for the one after it.
- After each frame, the next tick to sample is at least `busy + gap` after this frame's tick, with gap = `max(15 µs, period / 8, busy / 4)` and busy counted from the start of this frame's read to its end; the ticks in between count as skipped.
- Commands and sampling take turns in the same execution context: a round samples at most one frame, then looks for commands first (USB's, or those another link posted). A command therefore loses at most one frame to sampling, whatever the period; ticks that cannot be sampled count as skipped. Without overlap nothing changes; periodic SUB_READs add no skips.
- So the probe answers commands at any period: between two frames the other tasks on the same core (DAP commands, serial, TCP) get at least that gap, about 1/5 of the core or more. A period shorter than a frame only adds skipped ticks; commands still get the CPU.

#### Reading too slowly

Frames are first written to the ring buffer (its size is in INFO; each frame takes another 2 bytes for its length). When the buffer is full, the oldest frame is overwritten or the new frame is dropped according to flags.bit0; the number of frames overwritten or dropped accumulates in the dropped frame count, and gaps in the tick index also show which ticks were lost. When the unread byte count is not 0, the host should read again immediately.

Each tick takes 10 + bitmap + the sizes of the due items (usually 3 + the sizes for compact frames); averaged over div and compared with the real link speed, this estimates whether the bandwidth is enough.

The host judges keeping up from these three values and gives advice:

| Value | Meaning | Advice |
|---|---|---|
| Skipped ticks | growing: SWD cannot keep up | longer period, larger div, fewer items |
| Dropped frames | growing: reading too slowly or not enough link bandwidth | read more often, larger div, fewer items |
| Bytes left | staying close to the buffer size: frames are about to drop | as above |

### 3.6 SWD access

- DP SELECT: `ap << 24` when accessing a MEM-AP; CSW, TAR and DRW are in bank 0. The AP's IDR is read with bank 0xF (register 0xFC).
- CSW: the CSW of an AP is read once the first time a READ or WRITE command uses that AP, and at SUB_START; it is not read again within the same command or the same sampling run. While sampling is active, READ commands may reuse a CSW base successfully read at SUB_START or by an earlier READ; access width and increment mode are still programmed again, and target data is read on every request. A transfer failure, resynchronization, or a new sampling run invalidates this reuse. WRITE always clears the command cache first; outside active sampling, READ also continues to read CSW for every command. When HPROT1 (bit 25) of the CSW read is 0, the AP's IDR is read too: when the IDR class (bits 16:13) is 8 (MEM-AP) and its type (bits 3:0) is 1, 5 or 8 (AHB3, AHB5, AHB5 with enhanced HPROT), bit 24 (HPROT0, data access), bit 25 (HPROT1, privileged) and bit 29 (debug master) of Prot are set, the same bits as OpenOCD's `CSW_AHB_DEFAULT`; the other Prot bits (cache, buffer, secure attributes) keep the value read. Other AP types (for example AXI-AP, APB-AP) use these bits differently and keep them. Accesses write `(that value & ~0x37) | Size`, i.e. Size (bits 2:0) and AddrInc (bits 5:4) cleared, the access width set and auto-increment off. After one write HPROT1 in the AP is 1, so the IDR is not read again.
- Reading a word: write TAR, read DRW, then read DP RDBUFF for the result. Items are accessed one by one in order.
- Writing a word: write TAR, write DRW, then read DP CTRL/STAT and check STICKYORUN, STICKYERR and WDATAERR.
- 1- and 2-byte accesses: CSW Size is set to 8 or 16 bits; the value sits on the DRW byte lanes selected by the low address bits, and the probe moves it to the low bytes of value.
- 8 bytes: two 32-bit accesses, low address first, not atomic; a running target may yield an inconsistent value. Aligned accesses of 4 bytes or less are single accesses.
- WAIT responses: retried up to the count set by `DAP_TransferConfigure`; exceeding it is a failure.
- After any access with FAULT, a timeout or a sticky error, DP ABORT = `0x0000001E` (STKCMPCLR, STKERRCLR, WDERRCLR, ORUNERRCLR) is written before continuing with the next item.
- Memory is read and written through the MEM-AP; the core does not need to be halted.

### 3.7 0x86 Wi-Fi configuration

XRDAP-ESP only. Query, save and clear the Wi-Fi credentials through DAP itself (USB, serial or TCP), without a separate serial terminal. Supported only when INFO feature bit 4 is 1. The credentials are stored in NVS (namespace `rmlink`, key `wifi`), the same data that the serial console command `wifi set` saves.

The command does not touch the target and does not require `DAP_Connect`; it also works during sampling. A request is `86 op(1) parameters`; byte 1 of the response echoes `86` and byte 2 is the status.

| Status | Meaning |
|---|---|
| 0x00 | Success |
| 0x01 | Invalid argument: undefined op, request length does not match the op, SSID empty or longer than 32 bytes, password non-empty and not between 8 and 63 bytes (WPA password length) |
| 0x03 | Insufficient resources: NVS read or write failed, or the response buffer cannot hold the status response |

#### op 0 query

Request: `86 00` (the length must be 2 bytes)

Successful response:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | 0x86 |
| 1 | 1 | Status 0x00 |
| 2 | 1 | Flags: bit0 Wi-Fi started (it starts only when credentials are saved), bit1 IP obtained, bit2 NVS was damaged at this boot and was erased and rebuilt |
| 3 | 4 | IPv4 address in network byte order (`C0 A8 01 14` is 192.168.1.20); 0 when not connected |
| 7 | 1 | Signal strength RSSI, i8, in dBm; 0 when not connected |
| 8 | 1 | SSID length n |
| 9 | n | Saved SSID; n is 0 when none is saved; the password is not returned |
| 9+n | 1 | What last cleared the credentials (kept in NVS): 0 never or unknown, 1 board button, 2 console `wifi clear`, 3 0x86 clear, 4 NVS repair |
| 10+n | 1 | Reset reason of this boot: 0 unknown, 1 power-on, 2 software restart, 3 watchdog, 4 panic, 5 brown-out, 6 other |

On failure the response is just `86` and the status.

#### op 1 save

Request: `86 01 ssid_len(1) ssid(ssid_len) pw_len(1) password(pw_len)`

The total request length must equal `4 + ssid_len + pw_len`. For an open network pw_len is 0.

Response: `86 status`. With status 0x00 the credentials have been written to NVS, and about 0.5 seconds after the response is sent the probe restarts and connects to the access point with the new credentials. During the restart the USB device re-enumerates and serial and TCP connections are lost, so the host has to reconnect.

#### op 2 clear

Request: `86 02 A5` (the length must be 3 bytes; the third byte is the confirm byte 0xA5). A missing or wrong confirm byte returns 0x01 and does nothing, so a stray short command cannot clear the credentials.

Response: `86 status`. With status 0x00 the credentials have been cleared, and about 0.5 seconds after the response is sent the probe restarts; Wi-Fi does not start after the restart.

### 3.7.1 Control port

Settings requests (the Wi-Fi operations `0x00..0x0F` above, the radio operations `0x10..0x3F` of section 8.3, and generic diagnostics/UART operations `0x40..0x4F`) bypass DAP and use the probe's control port; the Wi-Fi operations can also use `0x86`. A request is `op(1) + payload` and the answer `op(1) + status(1) + payload`; for a Wi-Fi operation `op` and the payload are those of `0x86`, but the request has no `86` byte and the first byte of the answer is the `op`. The probe's execution context handles a control request one after the other with DAP commands; there is no connection, and the DAP connection and sampling are not affected. An operation the probe does not have answers status `0xF2` (the control port's own "unsupported"); `0xF0` to `0xFF` belong to the control port and a probe's own operations use the low status codes. An empty request is not an operation: on USB a `wLength == 0` SEND is routed through the execution context to answer `00 F1` (status `0xF1`: malformed request), on TCP the header is invalid and the connection is closed (section 2), and on serial the answer is `00 F1`.

| Link | How to send |
|---|---|
| USB | A vendor control transfer to the DAP interface: `bmRequestType 0x41 bRequest 0x01` sends the request (OUT data stage); `0xC1 / 0x02` takes the answer (IN; 0 bytes while it is not ready, retry later). One request at a time; sending another before the answer was taken is STALLed; a request cannot exceed the device's declared EP0 OUT receive capacity (96 bytes by default; a longer SEND is STALLed), and the host must then use another way (a Wi-Fi save request that is longer falls back to `0x86`) |
| Serial | The same frame with the topics `ctrl_req` (`0x3D2538F2`) and `ctrl_resp` (`0x31BDA5B6`) and the same payload layout (2-byte length + content); it does not renew the serial lease |
| TCP | The same connection, frame type 3 for a control request and 4 for the answer, otherwise as section 2 |

Generic control port operations (`0x40..0x4F`, defined in `xrdap/control/control.hpp`):

| op | Request payload | Answer payload (after `op status`) |
|---|---|---|
| `0x40` (`kOpDiag`) | None | `version(1)=1`, `flags(1)`, 11 little-endian u32s (46-byte payload, 48 bytes total with `op status`): `free_heap`, `min_free_heap`, `uptime_ms`, `radio_tx`, `radio_rx`, `radio_err`, `uart_tx_bytes`, `uart_rx_bytes`, `uart_tx_drop`, `uart_rx_drop`, `uart_retries` |
| `0x41` (`kOpUartConfig`) | None (query), or `data_bits(1) parity(1) stop_bits(1) baud(4 LE) line_state(1)` (set: 8-byte payload, 9 bytes total with `op`) | `data_bits(1) parity(1) stop_bits(1) baud(4 LE) line_state(1) flags(1)` (9-byte payload on success, 11 bytes total with `op status`) |

The firmware keeps `0x86`, and a new host prefers the control port on links that have one.

### 3.8 Byte examples

The values below are examples only.

#### INFO

Request: `80`

Response: `80 00 02 7F000000 2000 08 00400000 40420F0000000000`

Meaning: version 2, feature bits 0x7F, at most 32 items, depth 8, 16384-byte buffer, probe time 1 000 000 µs.

#### READ, one item

Read `*(uint32_t*)(*(uint32_t*)0x20000008 + 4)`:

Item: `00 0100 04 00000020 01 0800 0400` (ap 0, id 1, size 4, base 0x20000000, n 1, deref_off 8, final_off 4)

Request: `81 01 00 0100 04 00000020 01 0800 0400`

Response (the pointer reads 0x20001000 and the value there is 0x12345678): `81 00 01 0100 00 78563412`

Response when the pointer is 0: `81 00 01 0100 30 00000000`

#### WRITE, one item

Write the 16-bit value 0x1234 to 0x20000010:

Item: `00 0200 02 10000020 00 0000`, followed by the value `3412`

Request: `82 01 00 0200 02 10000020 00 0000 3412`

Response: `82 00 01 0200 00`

#### SUB_START, two items

Period 1000 µs, flags 0, 2 items:

- Item 1: id 0x10, size 4, base 0x20000100, n 0, div 1, phase 0: `00 1000 04 00010020 00 0000 0100 0000`
- Item 2: id 0x11, size 2, base 0x20000104, n 0, div 10, phase 3: `00 1100 02 04010020 00 0000 0A00 0300`

Request: `83 E8030000 00 0200`, followed by item 1 and item 2

Response: `83 00`; sampling has started.

Item 2 is due at k = 7, 17, 27, … (`(k + 3) % 10 == 0`).

Sent again while sampling: `83 02`; without `DAP_Connect` in this session: `83 04`

#### SUB_READ

Request: `85 0004` (at most 1024 bytes, on a probe with 1024-byte packets)

A response with two frames: at k = 6 only item 1 is due, at k = 7 both items are due.

```
85 00                      command, overall status (sampling)
80610F0000000000           current probe time 1 008 000 µs
00000000                   0 bytes left unread
00000000                   0 dropped frames
00000000                   0 skipped ticks
0200                       2 frames
06000000 B0590F000000 00 07000000              k=6, timestamp 1 006 000 µs, bitmap 00, item 1 value 7
07000000 985D0F000000 00 08000000 3412         k=7, timestamp 1 007 000 µs, bitmap 00, item 1 value 8, item 2 value 0x1234
```

The same two frames as compact frames (SUB_START flags 02): the first frame is unchanged, the second is `h = 02` (Δk 1, no failure), `Δt = E8 07` (1000 µs) and the two values.

```
06000000 B0590F000000 00 07000000              first frame: full
02 E807 08000000 3412                          k=7, timestamp 1 007 000 µs, item 1 value 8, item 2 value 0x1234
```

#### Stop

Request: `84 00`, response: `84 00`

#### Not enough reply space

Inside `DAP_ExecuteCommands` the commands before used up the packet, and 5 bytes are left when a READ whose reply needs 10 bytes comes: this READ's reply is `81 03`, and it does not run. With 1 byte left it is `FF`.

#### 0x86 query

Request: `86 00`

Response (connected to access point `lab`, IP 192.168.1.20, signal -52 dBm, credentials never cleared, power-on boot): `86 00 03 C0A80114 CC 03 6C6162 00 01`

After a 0x86 clear and the software restart: `86 00 00 00000000 00 00 03 02`

#### 0x86 save

Save SSID `lab` and password `12345678`:

Request: `86 01 03 6C6162 08 3132333435363738`

Response: `86 00`; the probe restarts about 0.5 seconds later.

#### 0x86 clear

Request: `86 02 A5`, response: `86 00`; the probe restarts about 0.5 seconds later.

Without the confirm byte: request `86 02`, response `86 01`; the credentials stay.

#### Standard command during sampling

Request: `05 …` (`DAP_Transfer`), response: `FF`

## 4. Probe identity and discovery

### 4.1 DAP_Info strings

The firmware returns these strings in `DAP_Info` (`xrdap/probe/probe_identity.hpp` in this repository). On probes with USB the USB device descriptor uses the same vendor and serial number.

| Info ID | Meaning | Content |
|---|---|---|
| 0x01 | Vendor | `XRobot` |
| 0x02 | Product | ESP32-S3: `XR-DAP-S3`; ESP32-S2: `XR-DAP-S2`; ESP32-C3: `XR-DAP-C3`; ESP32: `XR-DAP-ESP32`; STM32F103: `XR-DAP-F103`; CH32V307: `XR-DAP-V307`; CH32V305: `XR-DAP-V305`; CH32V208: `XR-DAP-V208` |
| 0x03 | Serial number | `XRobot-XRDAP-` followed by the chip's unique id in upper-case hexadecimal: the factory MAC on ESP (6 bytes from eFuse, 12 digits), e.g. `XRobot-XRDAP-0123456789AB`; the 12-byte UID on STM32F103, CH32V307, CH32V305 and CH32V208 (24 digits) |
| 0x04 | CMSIS-DAP protocol version | `2.0.0` |
| 0x05, 0x06 | Target device vendor, name | Not provided (empty) |
| 0x07 | Board vendor | `XRobot` |
| 0x08 | Board name | XRDAP-ESP: same as the product; XRDAP-F103C8: `STLINK-V2`; XRDAP-CH32: the board, e.g. `XR-DAP-WDAP`; the CH32V305 board is `CH32V305-LINKE`, the CH32V208 board `WCH-LINKW` |
| 0x09 | Firmware version | The version of each firmware |

The serial number is the same over every link (USB, serial, TCP, ...), which lets host tools recognise one probe across them.

### 4.2 mDNS advertisement

Once the probe has an IP address it advertises itself on the LAN:

| Item | Content |
|---|---|
| Host name | `xrdap-` followed by the last 3 MAC bytes in lower-case hexadecimal, e.g. `xrdap-6789ab.local` |
| Service | `_xrdap._tcp`, on the TCP DAP port 3241 |
| Instance name | The serial number, e.g. `XRobot-XRDAP-0123456789AB` |
| TXT `serial` | The serial number |
| TXT `chip` | `esp32s3`, `esp32s2`, `esp32c3` or `esp32` |
| TXT `fw` | Firmware version, e.g. `0.6.0` |

OpenOCD accepts the host name directly in `cmsis-dap tcp host`. Host tools browse the `_xrdap._tcp` service to list the probes on the LAN and match them with the same probe on USB or serial through the TXT `serial`. An mDNS startup failure is only logged and does not affect the TCP service.

## 5. The ESP32-C3 USB port

The USB port of the ESP32-C3 is USB Serial/JTAG, which appears on the computer as one CDC serial port. The DAP link (the serial frames of section 1) and the Wi-Fi command line share this port without any mode switch. For each chunk of received data the firmware (XRDAP-ESP `firmware/common/serial/serial_mux.hpp`) does the following:

1. The chunk is first given to the DAP link. The link finds the frame header `0x5A` and checks the CRC itself; bytes that are not part of a frame are discarded.
2. If the chunk executed at least one DAP frame, or a DAP frame was executed within the last 2 seconds, the data is not given to the command line.
3. Any other data goes to the command line byte by byte. The command line produces output only after a line typed by a person ends with Enter, and a line containing control characters is dropped as a whole.

As a result DAP frames and command-line output never mix: the debug tool always receives DAP response frames, and commands such as `help` and `wifi set` keep working in a terminal. The terminal must not change DTR/RTS, otherwise USB Serial/JTAG may reset the chip. The serial link of the ESP32-S3 is on UART0 and does not use this separation; its command line is on the USB CDC virtual serial port.

## 6. USB/IP virtual device

The probe carries no USB device model; it only speaks DAP (USB, serial, TCP). `xrdap share usbip` on a computer (the `usbip` module of the host xrdap library) serves USB/IP on TCP port 3240 (protocol in the Linux kernel document `usb/usbip_protocol.rst`, fields big-endian) and turns any probe attached over serial, TCP or USB into a USB CMSIS-DAP v2 probe. The device model is as follows.

| Operation | Handling |
|---|---|
| `OP_REQ_DEVLIST` (0x8005) | Replies with one device, bus ID `1-1`, then closes the connection |
| `OP_REQ_IMPORT` (0x8003) | Replies with the device information when the bus ID is `1-1`, followed by URBs; any other bus ID gets status 1 |
| `USBIP_CMD_SUBMIT` (1) | Endpoint 0: standard requests and descriptors; endpoint 1: Bulk OUT executes a DAP command, Bulk IN fetches the response |
| `USBIP_CMD_UNLINK` (2) | Cancels an IN that is still waiting for data; replies -ECONNRESET when found, otherwise 0 |

Device:

| Item | Value |
|---|---|
| VID:PID, bcdDevice | 1D50:6199, 0x0200 (the real USB device of the S3 uses 0x0100; Windows caches descriptors by these three items) |
| bcdUSB, speed | 2.10 (with BOS), high speed |
| Strings | 1 `XRobot`, 2 `XR-DAP-<chip> CMSIS-DAP` (`XR-DAP-S3`, `XR-DAP-S2`, `XR-DAP-C3`, `XR-DAP-ESP32`), 3 serial number (same as DAP_Info), 4 `CMSIS-DAP v2` |
| Interface | One, vendor class 0xFF, interface name is string 4 |
| Endpoints | Bulk OUT 0x01, Bulk IN 0x81, 512 bytes |
| BOS | MS OS 2.0 platform capability, vendor request code 0x20; descriptor set of 162 bytes: compatible ID `WINUSB`, `DeviceInterfaceGUIDs` = `{CDB3B5AD-293B-4663-AA36-1AAE46463776}` |

Descriptor bytes (the ESP firmware and the `usbip` module of XRDAP-Host both follow these):

```
Device descriptor (18 bytes)
12 01 10 02 00 00 00 40 50 1D 99 61 00 02 01 02 03 01

Configuration descriptor (wTotalLength 32 = configuration 9 + interface 9 + endpoint 7 + endpoint 7)
09 02 20 00 01 01 00 80 32
09 04 00 00 02 FF 00 00 04
07 05 01 02 00 02 00
07 05 81 02 00 02 00

Device qualifier descriptor (10 bytes)
0A 06 00 02 00 00 00 40 01 00

BOS (wTotalLength 33 = BOS header 5 + MS OS 2.0 platform capability 28)
05 0F 21 00 01
1C 10 05 00 DF 60 DD D8 89 45 C7 4C 9C D2 65 9D 9E 64 8A 9F 00 00 03 06 A2 00 20 00

MS OS 2.0 descriptor set (162 bytes = set header 10 + compatible ID 20 + registry property 132)
0A 00 00 00 00 00 03 06 A2 00
14 00 03 00 57 49 4E 55 53 42 00 00 00 00 00 00 00 00 00 00
84 00 04 00 07 00 2A 00
44 00 65 00 76 00 69 00 63 00 65 00 49 00 6E 00 74 00 65 00 72 00 66 00 61 00 63 00
65 00 47 00 55 00 49 00 44 00 73 00 00 00
50 00
7B 00 43 00 44 00 42 00 33 00 42 00 35 00 41 00 44 00 2D 00 32 00 39 00 33 00 42 00
2D 00 34 00 36 00 36 00 33 00 2D 00 41 00 41 00 33 00 36 00 2D 00 31 00 41 00 41 00
45 00 34 00 36 00 34 00 36 00 33 00 37 00 37 00 36 00 7D 00 00 00 00 00
```

- Device: bcdUSB 0x0210 (at least 2.01 when a BOS is present), class 0/0/0, EP0 packet size 64, 1D50:6199, bcdDevice 0x0200, string indexes 1/2/3, one configuration.
- Configuration: one interface, bus-powered, 100 mA; the interface is vendor class 0xFF/0x00/0x00 and its name is string 4 (CMSIS-DAP v2 requires an interface name containing `CMSIS-DAP`); Bulk OUT 0x01 first, then Bulk IN 0x81, 512 bytes each.
- The BOS platform capability UUID is MS OS 2.0's `{D8DD60DF-4589-4CC7-9CD2-659D9E648A9F}`, Windows version 0x06030000, descriptor set of 162 bytes, vendor request code 0x20. The host fetches the set with a `GET` vendor request (bRequest 0x20, wIndex 7).
- The set holds only the device-level compatible ID `WINUSB` and the registry property `DeviceInterfaceGUIDs` (REG_MULTI_SZ, ending in two zeros) with the GUID CMSIS-DAP v2 prescribes, `{CDB3B5AD-293B-4663-AA36-1AAE46463776}`.
- String 0 is `04 03 09 04` (English, United States); the other strings are UTF-16LE.
- `usbip_usb_device`: bus ID `1-1`, busnum 1, devnum 1, speed 3 (high), device class 0/0/0, configuration value 1, 1 configuration, 1 interface (FF 00 00).

DAP command pairing: every Bulk OUT is executed immediately and its response is queued (depth 4, equal to the packet count reported by DAP_Info) and handed to the waiting Bulk IN in order of arrival; an IN that arrives first waits in the queue for a response. A command without a response (DAP_TransferAbort) does not take an IN. When the queue is full the URB is answered with -EPIPE.

The replies caused by one command (the reply to the OUT and the response paired with an IN) are combined into a single `send()`. When sent in two parts, the second part waits for the peer's delayed ACK, which makes every round trip much slower.

## 7. Notes for USB hosts

A full-speed USB Bulk packet is 64 bytes. When a request length is an exact multiple of 64 (128, 192 bytes, ...) and smaller than the DAP packet size, the OUT transfer has no short packet to mark its end, so the probe keeps waiting: the request gets no response and later responses are misaligned. After sending such a request the host must send a zero-length packet. A SUB_START with 8 items is exactly 128 bytes and is the most likely case. `xrdap` handles this; clients written with libusb or pyusb must add it. For reception, the IN request length must be a multiple of the endpoint maximum packet size (and not smaller than the DAP packet size).

## 8. Radio link between two probes

Radio probes are used in pairs: one board on the PC's USB (the host) and one on the target (the remote). The host sends the PC's DAP commands over the radio to the remote, which executes them, and returns the answers to USB. The implementation is in `xrdap/radio/`; the radio driver is a template parameter and meets the contract in `xrdap/radio/transceiver.hpp`. Probes with different transceivers cannot work together. The radio link has no authentication: the CRC seed and the link address only keep pairs apart.

### 8.1 Packets

The radio has a high and a low rate, and each board defines their modulation and packet size (127 to 255 bytes). `wdap` uses the SX1281: the high rate is GFSK with packets of up to 255 bytes, the low rate is FLRC with packets of up to 127 bytes. `linkw` uses the CH32V208's own radio: the high rate is the 2M PHY with packets of up to 251 bytes, the low rate the 1M PHY with packets of up to 127 bytes. Apart from HELLO, every packet starts with a 6-byte header:

| Byte | Content |
|---|---|
| 0 | Kind: 1 COMMAND, 2 ANSWER, 3 PING, 4 PONG, 5 HELLO, 6 CONTROL, 7 CHANNEL, 8 CHANNEL_ACK, 9 UART_DATA, 10 UART_ACK, 11 UART_CONFIG, 12 UART_CONFIG_ACK |
| 1 | Sequence; ANSWER and PONG carry the one of their request |
| 2 | Fragment index |
| 3 | Fragment count |
| 4..5 | Message size, little endian |

A message (a DAP command, a control request or an answer) holds at most 1024 bytes and is split into fragments of fragment = largest packet - 6 bytes: a message of `total` bytes travels as max(1, ⌈total / fragment⌉) fragments, and fragment i carries up to `fragment` bytes from byte i × fragment. A receiver accepts a message only when every fragment of one (sequence, count, size) arrived with exactly its length. PING and PONG are one fragment whose payload is a 2-byte little-endian session id; host PINGs may append an optional 3rd byte `flags` (`0x01 = RENEW_ONLY`, reserved bits 0), instructing the remote to renew only if it already holds that active session id and otherwise keep its lease unchanged while echoing its held session id (e.g. 0) in PONG so the host detects peer reboots or expiry and resets both UART channels together before reopening a session. CHANNEL and CHANNEL_ACK are one fragment whose payload is a 2-byte little-endian session id and a 1-byte channel index (section 8.4); a CHANNEL_ACK carries the sequence of its CHANNEL.

HELLO is used for pairing only: `05`, the own 12-byte chip UID, and the peer's UID heard so far (zeros while none).

Wireless UART subchannel (`Kind 9..12`, all single unfragmented packets with `index = 0, count = 1`):
- `9 UART_DATA`: payload `[seq:u16][ack:u16][rx_credit:u16][flags:u8][rsv:u8][bytes...]` (chunk capped at `min(512, MaxPayload() - 14)`); outer header `seq` carries `seq & 0xFF`.
- `10 UART_ACK`: payload `[ack:u16][rx_credit:u16][flags:u8][rsv:u8]` (6 bytes); outer header `seq` carries `ack & 0xFF`.
- `11 UART_CONFIG`: payload `[cfg_seq:u8][data_bits:u8][parity:u8][stop_bits:u8][baud:u32][line_state:u8]` (9 bytes); outer header `seq` carries `cfg_seq`, and `line_state` permits only bit0 (DTR) and bit1 (RTS).
- `12 UART_CONFIG_ACK`: payload `[cfg_seq:u8][status:u8][applied_baud:u32]` (6 bytes); outer header `seq` carries `cfg_seq`.

Wireless UART subchannel rules:
- `flags` in `UART_DATA` / `UART_ACK`: bit0 (`0x01`, `ACK_VALID`) marks `ack` as valid cumulative acknowledge sequence, bit1 (`0x02`, `RESET`) requests stream resynchronization, and bit2 (`0x04`, `ACK_REQ`) requests a prompt ACK bypassing the 1 ms throttle; bits 3..7 and `rsv` must be 0 (packets with non-zero reserved bits or bytes are rejected).
- `seq` and `ack` use wrap-safe 16-bit arithmetic reset to 0 per confirmed wireless session. Transmission is stop-and-wait with one packet in flight, so the sender clears its in-flight packet only on an exact `ack == inflight_seq + 1` (mod 65536); the receiver writes bytes and advances `rx_expected_seq` only when `diff(packet.seq, rx_expected_seq) == 0` (or `diff > 0` with `RESET`); duplicates (`diff < 0`) ACK without writing, and out-of-order future packets drop payload and ACK `rx_expected_seq`. Senders retry unacked data every 15 ms (staggered `+3.5 ms` on the remote side) up to 20 times before gently dropping it; standalone `UART_ACK` packets are throttled to 1 ms unless `ACK_REQ` is received or local credit crosses recovery watermarks.
- `rx_credit` advertises free RX buffer space (bytes) on the sender's local UART port; peers never send chunks exceeding the advertised credit, send 50 ms `ACK_REQ` probes while credit is 0, and drop staged bytes after a 200 ms zero-credit stall.
- `UART_CONFIG` uses single-in-flight 15 ms retries (up to 20 attempts) until a matching `UART_CONFIG_ACK` arrives; the receiver deduplicates by `(cfg_seq, config)` so retransmits return the cached `status` and `applied_baud`, while changed configs or fresh wrapped sequences apply the settings and emit `UART_CONFIG_ACK`.

### 8.2 Sessions

A session is named by a 16-bit non-zero id the host picks. Before the first command of a session (or initial wireless UART activation) the host sends a 2-byte PING without `RENEW_ONLY`, which the remote answers with a PONG; after 1 s without a command it probes with `RENEW_ONLY`: once confirmed by PONG or Kind 9..12 UART traffic, `RENEW_ONLY` remains locked for the session, whereas against legacy 2-byte-only DAP firmware (when no `RENEW_ONLY` PONG or UART packet was observed yet) a timeout falls back once to the legacy 2-byte PING (full wireless UART forwarding requires both probes to run firmware supporting Kind 9..12 and `RENEW_ONLY` PING). On `DAP_Disconnect`, or after 5 s without a command from the PC while wireless UART is inactive, it ends the session with a PING carrying id 0. While the wireless UART subchannel is active, the host can establish and sustain a wireless session independently without `DAP_Connect`, refreshing the 5 s idle timer (without deferring the 1 s heartbeat) and keeping the session alive across `DAP_Disconnect` until UART becomes inactive, falling back to local UART whenever the peer is offline. The remote ends the session on id 0 or a new id (without `RENEW_ONLY`), or after 3 s without a packet from the host (the time it executes a command does not count: the end of the execution starts the 3 s again); it drops the cached answer, resets its UART state, and a connection on the radio lapses together with its sampling. When a host `RENEW_ONLY` PING receives a PONG echoing `0` or another id, the host rotates to a fresh non-zero session id, resets its own UART state, and re-handshakes with an unconditional PING so both UART sides reset together before traffic resumes. COMMAND and CONTROL outside a session are neither executed nor answered.

After sending a command the host waits for the answer: first 3 ms plus the command's expected execution time, then twice as long with every resend, up to 200 ms each and 1 s plus the execution time in total; each answer fragment that arrives adds 3 ms. The expected execution time is the command's own wait (`DAP_Delay`, and the wait of `DAP_SWJ_Pins` counted up to 3 s) plus twice the time of its SWD transactions at the forwarded `DAP_SWJ_Clock` (500 kHz before there is one); `DAP_ResetTarget`, `DAP_QueueCommands` and `DAP_ExecuteCommands` add 0.5 s, and the total is 3 s at most. A control request counts as 250 ms, as the peer may be writing flash. The remote keeps its last answer and answers a command with the same sequence from it instead of executing it again. The host cannot hear an answer while it transmits, so the remote executes and answers only when the burst of fragments is over (the last fragment arrived, or no next fragment for 3 ms); for a resend of a completed command one fragment is enough for the cached answer.

In the AUTO role a paired probe acts as the remote while it has no session of its own; a `DAP_Connect` on USB that reaches the peer runs the session over the radio, otherwise locally. `SWJ_Clock`, `TransferConfigure` and `SWD_Configure` before `DAP_Connect` run locally, and the last of each is sent to the remote when the session goes over the radio.

Pairing: once both probes are in pairing (for up to 10 s) they send a HELLO every 20 ms or so on the control channel F with the default identity (high rate, link address `XRDP`, CRC seed 0xFFFF); a probe that hears a HELLO naming its own UID is done and keeps answering for 1 s. Both probes compute the same link id from the two UIDs, and the CRC seed and the link address follow from it; for the frequency see section 8.4.

### 8.3 Control port operations

The settings and radio operations of a radio probe go through the control port (section 3.7.1). Answer status: 0 OK, 1 timeout, 2 flash error, 3 bad argument, 4 not paired, 5 pairing is running (operations other than 0x11 and 0x13 have to wait for its end).

| op | Request payload | Effect |
|---|---|---|
| 0x10 | Role (0 local, 1 host, 2 remote) | Use this role until the settings apply again, not stored; only 0 while unpaired |
| 0x11 | None | Radio statistics, answer below |
| 0x13 | None | Read the settings, answer below |
| 0x14 | Role setting (0 AUTO, 1 local, 2 host, 3 remote) | Stored, in effect once the answer is out |
| 0x15 | Rate (0 high, 1 low) | Stored, in effect once the answer is out |
| 0x16 | None | Forget the pairing, in effect once the answer is out |
| 0x17 | None | Bootloader slot information (CH32 boards) |
| 0x19 | None, or mode and channel | Read the channel; mode 0 chooses the channel automatically, 1 locks this channel (stored, in effect at the next choice of channel). The answer is `19 00`, the current channel and the locked channel (0xFF when automatic) |
| 0x20 | None | Start pairing |
| 0x30 | A control request (not 0x30) | Sent to the peer over the radio; the answer is the peer's; status 1 when the peer does not answer. Without a wireless DAP session both probes return to F after the forward |

Answer of 0x13 (24 bytes):

| Byte | Content |
|---|---|
| 0..1 | `13 00` |
| 2 | Role setting |
| 3 | Rate (0 high, 1 low) |
| 4 | 1 paired |
| 5 | 1 safe mode (after repeated watchdog resets; the settings are not applied) |
| 6 | Current role |
| 7 | Pairing state: 0 idle, 1 running, 2 done, 3 failed |
| 8..11 | Link id, little endian |
| 12..23 | The peer's chip UID |

Answer of 0x11: `11 00 n` followed by n little-endian u32 (n = 13): packets sent, good packets received, bad packets, failed transmissions, forwarded commands and control requests, resends, forwards without an answer, answers the remote sent from its cache, round trip of the last one (µs), longest round trip (µs), current channel, receiver re-entries of the radio, resets of the radio.

### 8.4 Channels

A frequency is a channel index in steps of 0.5 MHz: frequency = 2402 MHz + index × 0.5 MHz, index 0 to 159 (2402.0–2481.5 MHz), all within the licence-free 2400–2483.5 MHz. The control channel F is 93 (2448.5 MHz) on every probe; the CRC seed and the link address keep pairs apart. On `wdap` the FLRC sync word is fixed at `XRDP` (SX1281 errata 16.4), so at the low rate only the CRC seed does; `linkw` uses the link address at both rates. The channels of `linkw` are 2 MHz apart (2402–2480 MHz); an index between two of them goes to the nearer one.

Pairing and opening a session happen on F. Once the host has reached its peer on F with a PING (waiting up to 300 ms on `DAP_Connect`), it picks the data channel: the locked one (0x19), or the best of the scan; the first session scans first (one point per MHz, 1.5 ms each, 4 passes keeping the worst pass of each point, about 0.6 s). Busy is the share of time the RSSI is above -85 dBm; the point with the lowest busy share wins, and the lower mean RSSI breaks a tie. The host sends CHANNEL on F, and the remote moves once its CHANNEL_ACK is out; on the ACK the host moves too and confirms with a PING (up to 30 ms) on the new channel. After every 4 CHANNELs without an ACK the host pings on the target channel once (the peer may have moved and only the ACK was lost); when the change does not succeed within 100 ms the host bans the point and stays on the channel the peer is on.

During a session the host checks the resends every 200 exchanges: with more than 10, or when a command was sent 3 times with nothing heard for 60 ms, it bans the channel and the points less than 2 MHz from it for 10 minutes and moves to the next best point; when that fails it looks for the peer again, first on the data channel the peer may have stayed on, then on F. A locked channel does not change; after 3 sends with nothing heard, the radio is reset on F or on a locked channel. Only the host scans. The remote returns to F after 2.5 s on a data channel without a packet from the host (again not counting the time it executes a command), and when the session ends; the PING that ends the session (id 0) is sent on a data channel until the remote answers.

Several pairs of probes can work at the same time: they share F and tell their packets apart by the CRC seed and the link address. The host sends a PING on F about every 3 ms, with an offset of up to about 1 ms in the interval computed from the time and the CRC seed, so that two pairs do not keep sending together. During pairing all probes use the default identity and hear each other, so only one pair is paired at a time. The behaviour of several pairs is checked by host tests (2 to 4 pairs), and the isolation between two probes was tested on hardware; it has not been tested on several pairs of probes.
