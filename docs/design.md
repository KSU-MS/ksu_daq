# `ksu_daq` System Design

This document describes the architecture, design rationale, wire contracts, and verification strategy of the C++ car-computer stack in `ksu_daq`—covering the CAN logger (`ksu_daq`), the real-time supervisor controller (`ksu_daq_control`), shared vehicle models (`ksu_daq_models`), and the virtual car simulation suite (`ksu_daq_plant`, `ksu_daq_bms_sim`).

---

## 1. Context & Problem Statement

`ksu_daq` is the on-vehicle Linux software stack for KSU Motorsports' electric Formula SAE cars. It targets Raspberry Pi 5, NVIDIA Jetson Orin NX / Xavier NX, and developer laptops (for software-in-the-loop simulation), with all board-specific details isolated in `ksu_nixos` so the application itself is board-independent.

### 1.1 Why Replace the Python Logger (`py_data_acq`)

The original logger (`py_data_acq`, exposed as `services.data_writer`) proved the CAN → Protobuf → MCAP + Foxglove workflow, but hit structural limits as the team moved from passive logging toward multi-bus high-rate telemetry and real-time torque supervision:

| Problem area | Legacy Python (`py_data_acq`) | C++ stack (`ksu_daq` + `ksu_daq_control`) |
|---|---|---|
| **CPU & serialization overhead** | Single-threaded `asyncio` loop running pure-Python `cantools.decode_message()`, `setattr()` reflection, and **double protobuf serialization** (once for Foxglove, once inside `mcap_protobuf.Writer`). | Per-bus `SocketCanReader` threads using `recvmmsg(32)` → compiled `cantools` C unpackers → generated switch table into pre-allocated protobuf structs → **single serialization** → Foxglove SDK fan-out. |
| **Backpressure & memory bounds** | Two unbounded `asyncio.Queue` instances; slow SD card writes or stalled WebSocket clients grow RAM without bound. | Single bounded MPSC queue (65,536 records) with non-blocking tail-drop and an explicit `queue_drops` counter. |
| **Timestamps & clock discipline** | Stamps messages with `time.time_ns()` at dequeue/write time (skewed by queueing and inconsistent between MCAP and live stream). No GPS clock sync or cold-boot clock-step handling. | Captures kernel RX timestamps (`SO_TIMESTAMPNS`, `CLOCK_REALTIME`) at frame arrival and shares them between MCAP and Foxglove. Feeds `vectornav_time` to `chrony` via its `SOCK` refclock and rotates recordings automatically on clock steps. |
| **Bus resilience & observability** | Single CAN interface (silently falling back to `vcan0`), no recovery when a USB-CAN adapter disconnects, bare `except: pass` swallowing errors, no drop/unknown telemetry. | Repeatable `-c` multi-bus ingestion, 1 s auto-reopen on interface loss, kernel RX overflow tracking (`SO_RXQ_OVFL`), per-ID unknown-frame tracking, and live `/ksu_daq/status` telemetry. |
| **Crash safety & file lifecycle** | No periodic flush or file rotation; an abrupt power cut loses the recording, and shutdown cancellation bugs previously left MCAP files without footers. | 1 s chunk flushes, 1 GiB size rotation, clock-step rotation, Foxglove start/stop/rotate services, and signal-safe ordered shutdown that drains the queue and writes the MCAP summary/footer. |
| **DBC / schema drift** | Loads `car.dbc`, `ksu_can.bin`, and `ksu_can_pb2` separately at runtime, allowing silent mismatches between vehicle variants. | One build per vehicle (`ksu-can-<vehicle>`) with DBC, C unpackers, decoders, and protobuf descriptors compiled in; `car.dbc`, `ksu_can.proto`, and git revisions are attached to every MCAP file. |
| **Safety-critical control** | Cannot host a 100 Hz torque supervisor against a 30 ms VCU watchdog alongside Python GC, disk I/O, and Zstd compression. | Isolated `ksu_daq_control` OS process with `mlockall`, `SCHED_FIFO` control loop, lock-free status monitoring, and a clean disengage sequence. |

### 1.2 Design Goals & Non-Goals

**Goals:**
1. **Drop-in data compatibility:** Preserve the Python logger's topic names (`<message>_data`), protobuf schema (`ksu_can.proto`), decoded signal semantics, and MCAP filename convention so existing Foxglove layouts and analysis notebooks continue to work unchanged.
2. **Single sources of truth:**
   - CAN definitions and vehicle list come from `ksu-ms-dbc` (`gen_tool/vehicles.json` and `vehicles/car_<vehicle>.dbc`).
   - Vehicle parameters, physical models, and reference lap plans come from `kmslap` (`python-data-analysis`).
   - The Pi/VCU supervisor wire contract follows `kms-vcu` (`docs/pi-supervisor.md`).
3. **Fault isolation:** Disk stalls, Zstd compression, Foxglove clients, or a logger crash must never interrupt real-time vehicle control; CAN reader threads must never block on disk.
4. **Reproducible, verifiable parity:** Every decoder, physical model, and simulation step is checked in CI against reference vectors from the Python logger, `kmslap`, and `kms-vcu`'s real Linux SIL firmware.

**Non-goals / intentional scope changes:**
- The legacy XBee serial reader (`--serial-port` / `/dev/xboi`) and Python HTTP `MCAPServer` are not ported to C++.
- Camera and perception pipelines belong in separate Jetson-only services, not inside `ksu_daq`.

---

## 2. System Architecture & Process Boundaries

### 2.1 Three-Layer Boundary

```mermaid
flowchart TB
    subgraph L3["Board Layer (ksu_nixos/hosts/)"]
        B1["pi5 (nixos-raspberrypi)"]
        B2["orin-nx / xavier-nx (jetpack-nixos)"]
        B3["Laptop / VM (native Linux)"]
    end

    subgraph L2["Service Layer (cpp-module.nix)"]
        S1["services.ksu_daq"]
        S2["services.ksu_daq_control"]
        S3["services.chrony (SOCK refclock)"]
    end

    subgraph L1["Application Layer (ksu_daq, board-independent)"]
        P1["ksu_daq (Logger)"]
        P2["ksu_daq_control (RT Supervisor)"]
        P3["Virtual Car: ksu_daq_plant + ksu_daq_bms_sim"]
    end

    L3 --> L2 --> L1
```

Nothing in the C++ applications knows which board it runs on. All vehicle selection, CAN interfaces, recording paths, ports, and RT priorities enter via build-time vehicle packages and CLI arguments configured by `cpp-module.nix` (or `nix/virtual-car.nix` on a laptop).

### 2.2 Process Isolation: Logger vs. Controller

Although early planning considered a single drivebrain-style monolith, **`ksu_daq` and `ksu_daq_control` are deliberately separate OS processes**:

- The VCU's Pi supervisor reverts to local control if `pi_torque_command` stops or fails validation for **30 ms**.
- `ksu_daq` performs disk writes, Zstd compression, MCAP rotation, protobuf serialization, and WebSocket I/O—any of which can incur latency spikes on flash storage or crash independently.
- Isolating `ksu_daq_control` lets systemd grant `LimitRTPRIO` and `LimitMEMLOCK = "infinity"` only to the minimal controller binary, keep its control thread lock-free and `SCHED_FIFO`, and restart it within 1 s without touching the logger (or vice versa). Both processes read the same DAQ CAN bus independently through Linux SocketCAN's kernel frame fan-out.

### 2.3 Codebase Layout

| Component | Type | Responsibility |
|---|---|---|
| `ksu_can` (generated) | CMake `OBJECT` lib | Per-vehicle `ksu_can.pb.{h,cc}`, `can_frames.{h,c}`, `ksu_can_decode.{hpp,cpp}` |
| `ksu_daq_core` | Static lib | CLI argument parsing (`args`), POSIX signal blocking & `sigtimedwait` (`signals`) |
| `ksu_daq_comms` | Static lib | `SocketCanReader`, `SocketCanSender`, `ChronySock` |
| `ksu_daq_logging` | Static lib | `BoundedQueue`, `Recorder` (MCAP), `Logger` (Foxglove SDK channels, services, status) |
| `ksu_daq_control` | Static lib | `pi_torque_command` encoding (CRC-8 SAE J1850 + rolling counter), `vcu_pi_status` decoding |
| `ksu_daq_models` | Static lib + `nanobind` module | CAN-independent TOML `VehicleParams`, `estimate_wheel_loads`, `Pack` solver & stepper |
| `ksu_daq_sim` | Static lib | CasADi `PlantModel` wrapper (`car_step_{dti,amk}.c`), `Track`, `Gamepad`, `PlanFollower` |
| `ksu_daq_app` | Executable (`ksu_daq`) | Production CAN-to-MCAP/Foxglove logger + VectorNav chrony bridge |
| `ksu_daq_control_app` | Executable (`ksu_daq_control`) | Real-time VCU torque-ceiling supervisor process |
| `ksu_daq_plant_app` | Executable (`ksu_daq_plant`) | Real-time 5 kHz double-track vehicle plant + CAN I/O + Foxglove 3D view |
| `ksu_daq_bms_sim_app` | Executable (`ksu_daq_bms_sim`) | Per-cell 144-cell accumulator & Orion BMS CAN simulator |
| `codegen/` | Build-time Python | `gen_decoders.py` (C++ decoder generator) and `gen_test_vectors.py` (Python parity vectors) |
| `nix/` | Nix packaging | Per-vehicle `vehicle-can.nix`, `ksu-daq-cpp.nix`, `foxglove-sdk.nix`, `virtual-car.nix`, `vm-test.nix` |

---

## 3. Per-Vehicle Build & CAN Codegen Pipeline

### 3.1 One Build Per Vehicle

`ksu-ms-dbc`'s `gen_tool/vehicles.json` defines each drivetrain variant (`rwd_emrax`, `awd_emrax_dti`, `awd_emrax_amk`, `4wd_dti`, `4wd_amk`) and its DBC (`vehicles/car_<vehicle>.dbc`). For each vehicle, `nix/vehicle-can.nix` builds a `ksu-can-<vehicle>` derivation and `flake.nix` exposes `packages.<system>.ksu_daq-<vehicle>` (with `.#ksu_daq` aliasing the default vehicle).

```mermaid
flowchart LR
    V["ksu-ms-dbc car_vehicle.dbc"] --> D2P["dbc_to_proto.py"]
    V --> CT["cantools generate_c_source"]
    D2P --> P["ksu_can.proto"]
    P --> PROTOC["protoc --cpp_out + descriptor_set_out"]
    PROTOC --> PB["ksu_can.pb.h/cc + ksu_can.bin"]
    CT --> CF["can_frames.h/c"]
    V --> GD["codegen/gen_decoders.py"]
    P --> GD
    GD --> DEC["ksu_can_decode.hpp/cpp"]
    V --> GTV["codegen/gen_test_vectors.py"]
    PB --> GTV
    GTV --> VEC["decode_vectors.txt"]
```

Compiling `ksu_can` as a CMake **`OBJECT` library** solves two problems at once:
1. **No runtime schema drift:** The DBC, C unpackers, generated decoders, and protobuf descriptors are locked together at build time.
2. **Guaranteed descriptor registration:** Static libraries drop unreferenced translation units during linking; an `OBJECT` library guarantees `ksu_can.pb.cc` is linked into `ksu_daq` even though the logger discovers message types dynamically via `DescriptorPool::generated_pool()`.

### 3.2 Signal Mapping & Parity Fixes

`py_dbc_proto_gen/dbc_to_proto.py` is shared by both the Python and C++ builds, emitting `syntax = "proto3";` (no package) with lowercase message names (`can_msg.name.lower()`) and sanitized field names (spaces → `_`, parentheses stripped). Signals map to protobuf types in priority order:

1. `float` — floating-point signals or signals with `scale != 1.0`
2. `string` — signals with DBC `choices` (value tables)
3. `bool` — 1-bit signals
4. `uint32` — unsigned 32-bit signals
5. `int32` — other signals with `1 < length <= 32`
6. `uint64` / `int64` — unsigned / signed signals wider than 32 bits

Cross-checking the generated C++ decoders against `py_data_acq` across 29,174 test vectors uncovered and fixed two latent bugs in the legacy Python stack:
- **Unsigned 32-bit overflow:** Unsigned 32-bit signals (such as `vcu_set_parameter`) previously mapped to `int32`, causing protobuf to reject values `>= 2^31` and drop frames. They now map to `uint32`.
- **Small extended CAN IDs:** Extended frames with IDs `<= 0x7FF` (used by DTI inverters) were previously looked up without distinguishing the extended flag—either dropping them or misdecoding `0x202` as `BMS_Current_Limit`. Both Python and C++ now key frames with bit 31 set for extended IDs (`extended ? (id | 0x80000000u) : id`).

### 3.3 Generated `ksu_can::Decoder`

`codegen/gen_decoders.py` generates a self-contained `ksu_can::Decoder`:
- **Zero lock contention:** Each CAN bus owns its own `Decoder` instance.
- **Pre-allocated message pool:** `Decoder` holds a `std::unique_ptr<Messages>` containing one reusable protobuf message object per DBC message (`m.Clear()` before populating), avoiding per-frame heap allocation on the hot path. A returned `const google::protobuf::Message*` remains valid until the next `decode()` of the same CAN ID.
- **Exact drop parity:** `decode()` switches on the bit-31-tagged CAN ID, calls `can_frames_<msg>_unpack()`, verifies multiplexed frames against the set of defined `multiplexer_ids` (returning `nullptr` on short frames or undefined multiplexers, matching Python `cantools`), applies scale/offset or generated `choice_*()` string lookup switches, and returns the populated message.
- **Embedded provenance:** `ksu_can::dbc_text()` and `ksu_can::proto_text()` embed the exact `car.dbc` and `ksu_can.proto` bytes used to build the binary so `Recorder` can attach them to every MCAP file.

---

## 4. The C++ Logger (`ksu_daq`)

### 4.1 Threading & Dataflow

```mermaid
flowchart LR
    subgraph Readers["Per-Bus Reader Threads (1 std::jthread per interface)"]
        R0["SocketCanReader: recvmmsg(32) + SO_TIMESTAMPNS"]
        D0["Bus-local Decoder + Protobuf Serialize"]
        C0["ChronySock (vectornav_time)"]
        R0 --> D0
        D0 -.-> C0
    end

    Q["BoundedQueue (MPSC, cap 65536, tail-drop)"]

    subgraph LogThread["Logger Thread (1 std::jthread)"]
        L["Logger::run (pop_all + 1s tick)"]
        F["Foxglove SDK Default Context (RawChannel)"]
        M["Recorder (McapWriter: 1s flush, size/clock rotate)"]
        S["/ksu_daq/status (JSON)"]
        L --> F
        F --> M
        L --> S
    end

    WS["Foxglove WebSocket Server :8765 (foxglove.sdk.v1)"]
    SVC["Service Handlers (start / stop / rotate)"]

    D0 -->|"non-blocking push"| Q
    Q --> L
    F --> WS
    SVC -->|"pending_ queue"| L
```

1. **Main thread:** Calls `block_shutdown_signals()` (`pthread_sigmask` blocking `SIGINT` and `SIGTERM`) before spawning any threads so every thread inherits the mask. Validates `ksu_can.proto` (and `vectornav_time.unix_time_ns` if `--chrony-sock` is set), initializes `Bus` instances and `Logger`, starts readers, and blocks in `sigtimedwait` while emitting periodic per-bus statistics.
2. **CAN Reader threads (`SocketCanReader`):** One `std::jthread` per `-c` interface:
   - Opens `socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC, CAN_RAW)` with `SO_TIMESTAMPNS = 1`, `SO_RXQ_OVFL = 1`, `SO_RCVTIMEO = 100 ms`, and `SO_RCVBUF = 1 MiB`.
   - Reads up to 32 frames per syscall via `recvmmsg(..., MSG_WAITFORONE, nullptr)` along with control messages for kernel RX timestamps (`CLOCK_REALTIME`, falling back to `clock_gettime` only if absent) and socket overflow deltas (`kernel_drops`).
   - Skips malformed, error (`CAN_ERR_FLAG`), and remote (`CAN_RTR_FLAG`) frames.
   - Tolerates missing or unplugged interfaces (e.g., USB-CAN adapters): on `ENETDOWN`, `ENODEV`, `ENXIO`, or `EBADF`, closes the socket and retries every 1 s (in 100 ms stop-responsive increments), counting `reopens`.
   - Synchronously decodes the frame on the reader thread, records unknown IDs once per `(extended, id)` key, serializes the protobuf payload into a `Record`, and pushes it into `BoundedQueue`.
3. **Logger thread (`Logger`):** Exclusively owns `Recorder` (`foxglove::McapWriter`):
   - Drains batches from `BoundedQueue` (`pop_all`, 100 ms wait timeout) and logs each record to its pre-created Foxglove `RawChannel`. Because `McapWriter` and `WebSocketServer` share the default Foxglove context, each `channel.log(...)` call fans out once to both disk and connected live clients.
   - Executes any pending WebSocket service commands enqueued by Foxglove's internal network threads.
   - Every 1 s (`steady_clock`), runs `tick()`: flushes the MCAP writer, checks for clock steps, checks file size against `--rotate-mib`, and publishes `/ksu_daq/status`.

### 4.2 Backpressure & Shutdown Guarantees

- **Bounded non-blocking queue:** `BoundedQueue` holds up to 65,536 `Record`s. If full, `push()` drops the newest record immediately and increments an atomic `drops_` counter—so a stalled SD card or slow Zstd chunk never stalls CAN reception or chrony samples.
- **Clean shutdown (`SIGINT` / `SIGTERM`):**
  1. Main thread wakes from `sigtimedwait`.
  2. Stops and joins every `SocketCanReader` (bounded by the 100 ms `SO_RCVTIMEO`).
  3. Signals `Logger` to stop; before exiting, the logger thread drains all remaining records from `BoundedQueue` and closes `McapWriter` (writing the MCAP summary and footer).
  4. Stops `WebSocketServer`.

### 4.3 Topics, MCAP Format, Rotation & Live Control

- **CAN topics:** Named `<message_name>_data`, `encoding = "protobuf"`, `schema.name = message->full_name()`, `schema.encoding = "protobuf"`, with the serialized `FileDescriptorSet` of `ksu_can.proto`—byte-compatible with `py_data_acq`.
- **Live view protocol:** Served via `foxglove-sdk` (v0.31.0, compiled with the Rust `ring` crypto feature in `nix/foxglove-sdk.nix`) speaking `foxglove.sdk.v1` on `0.0.0.0:8765`. Requires a current Foxglove app (archived Foxglove Studio only speaks the older `foxglove.websocket.v1` subprotocol).
- **MCAP filenames:** Local-time `MM_DD_YYYY_HH_MM_SS.mcap` (`localtime_r`), appending `_1`, `_2`, … on same-second collisions.
- **Self-describing logs:** Every MCAP file writes:
  - Metadata record `"ksu_daq"`: `vehicle`, `ksu_daq_revision`, `ksu_ms_dbc_revision`.
  - Attachments: `"car.dbc"` and `"ksu_can.proto"` (`text/plain`).
- **Crash safety & rotation:**
  - `writer_->flush()` every 1 s closes the current MCAP chunk, bounding power-loss exposure to ~1 s.
  - Size rotation starts a fresh file once `bytes() >= rotate_bytes` (default 1 GiB).
  - **Clock-step rotation:** Tracks `clock_offset_ns = CLOCK_REALTIME - CLOCK_MONOTONIC`. If `|offset - clock_offset_ns| > 1 s`, the logger updates the baseline and rotates into a new MCAP file so timestamps remain monotonic within each file and filenames reflect the corrected wall clock.
- **Recording services & status:**
  - `std_srvs/Trigger` JSON services on the WebSocket server: `/ksu_daq/start_recording`, `/ksu_daq/stop_recording`, and `/ksu_daq/rotate`.
  - `/ksu_daq/status` (`ksu_daq.Status`, JSON, 1 Hz + post-command): `recording`, `file`, `file_bytes`, `messages_logged`, `queue_drops`, `clients`, plus per-interface `<if>_frames`, `<if>_unknown_frames`, `<if>_kernel_drops`, `<if>_reopens`.

### 4.4 VectorNav GPS Clock Discipline (`ChronySock`)

Car computers without battery-backed RTCs boot with stale wall clocks, producing misdated MCAP files and jumped timestamps once network or GPS time arrives. When `--chrony-sock PATH` is enabled:

1. Each decoded `vectornav_time` frame's `unix_time_ns` (`uint64`) is read on the reader thread.
2. `--vectornav-epoch` interprets the counter as either `unix` (UTC ns since 1970-01-01, default) or `gps` (GPS ns since 1980-01-06, converted via `+315,964,800 s - 18 s` leap seconds).
3. Values outside `[2025-01-01T00:00:00Z, 2100-01-01T00:00:00Z)` (e.g., pre-fix zeros or a misconfigured epoch) are ignored with a one-time warning per bus.
4. Valid samples are sent non-blocking over `AF_UNIX` `SOCK_DGRAM` using chrony's `SOCK` refclock datagram (`magic = 0x534f434b`), pairing the frame's kernel RX timestamp (`tv = rx_time_ns`) with `offset = (true_ns - rx_time_ns) / 1e9`.
5. `cpp-module.nix` (`services.ksu_daq.clockFromVectornav.enable`) disables `systemd-timesyncd`, configures `chronyd` with `refclock SOCK /run/ksu_daq/chrony.sock refid GPS poll 2 delay 0.01` and `makestep 1 -1`, and hands socket ownership to `services.ksu_daq.user` via a `chronyd` `ExecStartPost` hook. On the first GPS fix after cold boot, `chrony` steps the clock by `> 1 s`, which immediately triggers `ksu_daq`'s clock-step file rotation; subsequent fixes slew smoothly.

### 4.5 `ksu_daq` CLI Reference

| Flag | Default | Description |
|---|---|---|
| `-c, --can-interface NAME` | `can0` | Repeatable SocketCAN interface(s) to read |
| `-r, --recordings DIR` | `recordings` | Output directory for MCAP files |
| `--no-record` | *(record on start)* | Start idle until `/ksu_daq/start_recording` is called |
| `--rotate-mib N` | `1024` | Rotate recording past `N` MiB (`1 .. 2^30`) |
| `--host ADDR` / `-p, --port PORT` | `0.0.0.0` / `8765` | Foxglove WebSocket bind address and port |
| `-s, --stats-interval SEC` | `60` | Periodic stats log interval (`0` disables) |
| `--chrony-sock PATH` | *(disabled)* | Chrony `SOCK` refclock path for `vectornav_time` |
| `--vectornav-epoch unix\|gps` | `unix` | Epoch of `vectornav_time.unix_time_ns` |

---

## 5. The Real-Time Supervisor Controller (`ksu_daq_control`)

### 5.1 Safety Model (Ceiling-Only Supervision)

`ksu_daq_control` implements the Pi side of `kms-vcu`'s supervisor (`kms-vcu/docs/pi-supervisor.md`). The VCU computes the driver's torque request locally and applies:

$$\tau_{\text{cmd}} = \min(\tau_{\text{driver}}, \tau_{\text{ceiling}})$$

Because the Pi only supplies an upper bound—and the VCU reverts to local control within **30 ms** if frames stop, fail CRC, skip/repeat the rolling counter, or contain invalid values—a faulty Pi can only reduce torque, never cause unintended acceleration. After any fallback, the VCU enforces a **500 ms** settling window and requires a driver pedal lift before handing control back.

### 5.2 Real-Time Loop & Lock-Free Design

`ksu_daq_control` runs three threads with **zero mutexes** on the control path:
- **Control thread (`std::jthread`):** When `--rt-priority N` (`1..99`) is set, the main thread calls `mlockall(MCL_CURRENT | MCL_FUTURE)` before thread creation and the control thread elevates **only itself** to `SCHED_FIFO` priority `N` via `pthread_setschedparam`. It paces transmissions using `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` at `--rate` Hz (default 100 Hz / 10 ms period). Wake-up lateness is tracked in an atomic `max_late_ns`; if a wakeup slips past a full period, `overruns` increments and the deadline re-anchors to `now` so the loop never emits a catch-up burst.
- **TX path (`SocketCanSender`):** Opens `SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC`, disables RX queuing (`CAN_RAW_FILTER` cleared), and transmits via `::send(..., MSG_DONTWAIT)`. On interface loss (`ENETDOWN`/`ENODEV`/`ENXIO`/`EBADF`), closes the socket and lazily reopens on the next tick. The rolling counter advances **only when `send()` succeeds**.
- **RX status thread (`SocketCanReader`):** Listens for 8-byte standard `vcu_pi_status` frames on the DAQ bus and publishes each frame lock-free by storing all 8 bytes into a single `std::atomic<uint64_t>` (`memory_order_release`) paired with a frame counter.
- **Main monitoring thread:** Wakes every 100 ms via `wait_for_shutdown_signal(100ms)` to log VCU mode/reason transitions, warn if `vcu_pi_status` goes silent for `> 1 s`, log TX errors/recoveries, and emit periodic timing statistics.

### 5.3 Wire Protocol & Clean Disengage

**`pi_torque_command` (`0x010`, standard 11-bit, DLC 8):**

| Byte(s) | Signal | Encoding |
|---|---|---|
| `0..1` | `pi_torque_ceiling` | LE `uint16`, `0.1 Nm/LSB` (`0.0 .. 6553.5 Nm`; non-finite clamped to `0.0`) |
| `2` | `pi_engage` | `1` to request Pi control, `0` to release |
| `3..5` | *(reserved)* | `0x00` |
| `6` (bits 0–3) | `pi_counter` | 4-bit rolling counter (`0..15`, incremented per successful TX) |
| `7` | `pi_frame_crc` | CRC-8 SAE J1850 (`poly=0x1D`, `init=0xFF`, `xorout=0xFF`) over `{id_lo, id_hi, byte0..byte6}` (9 bytes) |

**`vcu_pi_status` (standard 11-bit, DLC 8):** Unpacks `pi_in_control`, reason (`0=ok`, `1=silent`, `2=not requested`, `3=bad checksum`, `4=bad counter`, `5=bad value`, `6=settling`, `7=waiting for lift`), `rejected_frames`, `driver_torque_nm`, `torque_sent_nm`, and `ceiling_nm` (raw `0xFFFF` decoded as `-1.0` for "no ceiling").

**Clean shutdown:** On `SIGINT`/`SIGTERM`, the control thread transmits `max(1, rate_hz / 10)` paced frames (~100 ms at 100 Hz) with `pi_engage = 0` before exiting, so the VCU transitions cleanly with reason `"not requested"` instead of logging a `"silent"` fault.

**Extension point:** Today the loop sends a fixed `--ceiling` (default `240 Nm`, matching the VCU's `MAX_TORQUE_LIMIT_NM`, taking no torque away). The real traction/torque-vectoring controller plugs into `ksu_daq_control_app/main.cpp` (and will emit per-wheel `pi_motor_torque_command` `0x11` on hub-motor cars).

### 5.4 `ksu_daq_control` CLI Reference

| Flag | Default | Description |
|---|---|---|
| `-c, --can-interface NAME` | `can0` | DAQ bus interface shared with the VCU supervisor |
| `--ceiling NM` | `240` | Fixed torque ceiling (`0 .. 6553.5 Nm`) |
| `--no-engage` | *(engage on)* | Transmit frames with `pi_engage = 0` |
| `--rate HZ` | `100` | Transmit loop frequency (`1 .. 1000 Hz`) |
| `--rt-priority N` | `0` (off) | Enable `mlockall` + `SCHED_FIFO` priority `1..99` on control thread |
| `-s, --stats-interval SEC` | `60` | Periodic stats log interval (`0` disables) |

---

## 6. Shared Vehicle Models (`ksu_daq_models`)

`ksu_daq_models` is a standalone C++20 static library (`POSITION_INDEPENDENT_CODE ON`, depending only on `tomlplusplus`) decoupled from `ksu_can`. Decoupling it from any vehicle's CAN build serves two purposes:
1. The same library compiles into `ksu_daq_bms_sim`, `ksu_daq_plant`, and future C++ estimators/controllers.
2. `nix/ksu-daq-models-py.nix` wraps it with **`nanobind`** into a Python extension (`.#ksu_daq_models_py`) so `kmslap` can call and cross-check the exact C++ implementations alongside its own Python versions.

### 6.1 Provenance-Tracked Vehicle Parameters

Each vehicle has a parameter file `vehicle_params/<vehicle>.toml` exported by `kmslap export-params` (`schema = 1`, strictly validated on load). Every `[car.<key>]` and `[pack.<key>]` entry records not just its numeric `value` (scalar or array), but also `unit`, `source` (`measured`, `datasheet`, `fitted`, `estimate`, `placeholder`, `rule`, `standard`, `config`, `numerical`), and a human-readable `note` citing the test or datasheet. Config strings/booleans are intentionally ignored by the numeric loader.

### 6.2 Implemented Physics & Estimators

- **Wheel load estimator (`estimate_wheel_loads`):** Exact port of `kmslap`'s `TorqueController.estimate_fz`. Computes per-wheel normal forces `{FL, FR, RL, RR}` from static weight distribution, aerodynamic downforce ($\frac{1}{2}\rho v_x^2 C_L A$ split by `aero_front`), longitudinal transfer ($m a_x h_{\text{cg}} / L$), and lateral transfer ($m a_y h_{\text{cg}}$ split across front/rear tracks via `roll_stiffness_front`), clamping each wheel at `50.0 N`.
- **Battery pack model (`pack_ocv`, `pack_resistance`, `pack_solve_at`, `pack_step`):** Exact port of `kmslap`'s `Pack`:
  - Piecewise-linear `OCV(SOC)` (`numpy.interp` endpoint clamping) scaled by `series`.
  - Temperature-dependent internal resistance $R(T) = (R_{\text{cell}} N_s / N_p)\,e^{-k_T (T - 25^\circ\text{C})}$.
  - `pack_solve_at`: solves $V_{\text{oc}} I - R I^2 = P$ for bus voltage and pack current, clamping discharge to `discharge_continuous_a` and `v_cell_min`, and regen charge to `charge_peak_a` / `charge_continuous_a` and `v_cell_max`.
  - `pack_step`: explicit Euler step for `soc` (applying `regen_coulombic_eff` when charging), lumped thermal mass (`I^2 R` heating vs. `h_a` ambient cooling), and the regen peak duration budget (`charge_peak_used` with `charge_peak_recovery`).

---

## 7. The Virtual Car & Closed-Loop Simulation

To test logging, BMS telemetry, VCU supervision, and future controllers without hardware, `nix run .#virtual-car` launches a full multi-bus virtual car on `vcan_acc`, `vcan_inv`, and `vcan_daq` (matching `kms-vcu`'s `tools/sil/setup_vcan.sh`):

```mermaid
flowchart LR
    PAD["Gamepad / --autodrive (or kms-vcu SIL)"] -->|"M192_Command_Message (vcan_inv)"| PLANT["ksu_daq_plant (5 kHz CasADi physics)"]
    PLANT -->|"M165/M166/M167/M172 100 Hz (vcan_inv)"| BMS["ksu_daq_bms_sim (144 cells @ 125 Hz)"]
    PLANT -->|"AN1_*_WHEELSPEED + VECTORNAV_* (vcan_daq)"| LOG["ksu_daq Logger (:8765)"]
    BMS -->|"0x6B1-3, 0x1806E5F4, 0x6B5/0x6B6 (vcan_acc + vcan_daq)"| LOG
    PLANT -->|"3D scene, /tf, /plant/state"| FG3D["Foxglove 3D (:8770)"]
    LOG -->|"CAN topics + MCAP"| FGLOG["Foxglove Live (:8765)"]
```

### 7.1 `ksu_daq_plant` & `ksu_daq_sim`

- **Bit-exact CasADi physics:** `plant/car_step_dti.c` and `plant/car_step_amk.c` are CasADi-exported C functions (29 states, `dt = 0.2 ms` / 5 kHz) paired with `plant/<vehicle>.json` metadata. `CMakeLists.txt` compiles `ksu_daq_plant_model` with `-O2 -ffp-contract=off -fno-fast-math` so the compiler cannot contract `a*b + c` into fused multiply-add instructions, matching `kmslap`'s reference trajectories to `~3e-13` (libm precision).
- **Real-time stepping & CAN I/O:** Runs a 1 kHz `CLOCK_MONOTONIC` loop (`5 × 0.2 ms` substeps per tick, resetting without burst catch-up if `> 10 ms` late). Consumes `M192_Command_Message` from `--inv` and emits at 100 Hz:
  - Inverter bus (`--inv`): `M165_Motor_Position_Info`, `M166_Current_Info`, `M167_Voltage_Info`, `M172_Torque_and_Timer_Info`.
  - DAQ bus (`--daq`): 4× `AN1_*_WHEELSPEED` and 5× `VECTORNAV_*` (converting plant ENU/body-left coordinates to VectorNav NED/body-right and equirectangular lat/lon around the track origin).
- **Foxglove 3D view (`:8770`):** Publishes `/plant/track` (1 Hz cones, centerline, racing line), `/plant/car` (30 Hz chassis + steerable front wheels), `/tf` (100 Hz `world -> car` transform), and `/plant/state` (100 Hz JSON telemetry).
- **Driver inputs:**
  - **Gamepad (`/dev/input/js*`):** Non-blocking hot-plug joystick reader; `--torque-from-gamepad` maps throttle through an open-loop 230 Nm pedal map when no VCU SIL is attached.
  - **`--autodrive` (`PlanFollower`):** 100 Hz port of `kmslap`'s `PathFollower` tracking exported lap plans (`plans/<track>_<vehicle>.{json,csv}`) using feedforward curvature/slip + selectable lateral feedback (`--lateral lqr` with 2D speed/`ay`-fraction gain scheduling, or `--lateral pid`), preview speed PI, rear-slip slide lift, and course-cone collision detection. Reproduces `kmslap`'s standing-start flying second lap times (`ac18` LQR: `59.10 s` vs `59.11 s`; `michigan2026` PID: `59.85 s` vs `59.85 s`).

### 7.2 `ksu_daq_bms_sim`

Simulates all `series` (144) cells individually at 125 Hz (`8 ms` tick) by scaling `ksu_daq_models`'s `PackParams` per cell and optionally applying seeded Gaussian spread (`soc`, `capacity`, `resistance`, `cooling`; `--no-spread` matches the lumped pack exactly). Pack current comes from either a fixed `--current` or live `M166_Current_Info` (`--current-from vcan_inv`). Every frame is replicated across all `-c` buses (`vcan_acc`, `vcan_daq`):
- **125 Hz:** Orion summary `0x6B1` (current & voltages) and `0x6B2` (min/max/avg temps & cell voltages).
- **~10.4 Hz (96 ms):** `0x6B3` (`pack_soc`).
- **1.25 Hz (800 ms):** Extended `0x1806E5F4` (`pack_ccl`, `maximum_pack_voltage`).
- **5 Hz full sweep (200 ms, paced across ticks):** Per-cell `0x6B5` (`bms_cell_voltages`, 3 cells/frame) and `0x6B6` (`bms_cell_temps`, 7 sensors/frame).

---

## 8. Packaging, Deployment & Verification

### 8.1 Nix Flake & NixOS Services

`flake.nix` targets both `x86_64-linux` and `aarch64-linux` on `nixos-26.05` (with binary caching via `mathbrook.cachix.org`) and exports:
- `overlays.default`: adds `foxglove-sdk`, per-vehicle `ksu_can.<v>`, per-vehicle `ksu_daq.<v>`, and legacy Python packages.
- `packages.<system>`: `ksu_daq` (default vehicle), `ksu_daq-<v>`, `ksu-can-<v>`, `ksu_daq_models_py`, `virtual-car`, and legacy `py_data_acq_pkg`.
- `nixosModules.default`: imports both `module.nix` (`services.data_writer`) and `cpp-module.nix` (`services.ksu_daq`, `services.ksu_daq_control`) so the C++ and Python loggers can run side-by-side on the same CAN bus (on different ports/directories) during rollout.

### 8.2 Verification Pyramid

Every `nix flake check` runs two tiers of automated verification:

**1. Build-time unit & parity checks (run for every vehicle on every architecture):**
- `decode_test` (`tests/decode_test.cpp`): Verifies `ksu_can::Decoder` against `decode_vectors.txt` (generated from the Python logger across random frames, every multiplexer value, every choice value, and short frames) — requiring byte-for-byte serialized protobuf equality and identical drops.
- `foxglove_smoke` (`tests/foxglove_smoke.cpp`) + `mcap list channels`: Verifies one valid MCAP channel per message in `ksu_can.proto`.
- `pi_command_test` (`tests/pi_command_test.cpp`): Verifies CRC-8 SAE J1850 check value (`0x4B`), 4 reference frames from `kms-vcu/renode/fakepi.py`, torque clamping, and `vcu_pi_status` unpacking.
- `models_test` (`ksu_daq_models/tests/models_test.cpp`): Verifies `VehicleParams`, `estimate_wheel_loads`, `pack_solve_at`, and `pack_step` against `kmslap`'s exported CSV vectors (`wheel_loads_*.csv`, `pack_solve_*.csv`, `pack_step_*.csv`) to `1e-9` relative tolerance.
- `plant_test` (`tests/plant_test.cpp`): Replays `kmslap` 3 s drive vectors across all 5 vehicles (`tests/vectors/plant_*.csv`) and executes full offline closed-loop laps on `ac18` (LQR) and `michigan2026` (PID).
- `ksu-daq-models-py` `installCheckPhase`: Verifies the `nanobind` Python module directly from Python.

**2. QEMU/KVM NixOS VM integration suite (`checks.x86_64-linux.vm-test`, `nix/vm-test.nix`):**
Runs with the kernel `vcan` module, `services.ksu_daq` (with `clockFromVectornav`), `services.ksu_daq_control`, and `kms-vcu`'s real Linux SIL firmware (`vcu-sil`):
1. `socket_can_test`: Standard/extended RX, RTR skip, kernel timestamp bounds, prompt idle stop, and interface hot-plug reopen.
2. `tests/e2e_cpp.py`: Live `foxglove.sdk.v1` client, `/ksu_daq/{start_recording,stop_recording,rotate}` service calls, `/ksu_daq/status` unknown-frame counters, `SIGINT` shutdown, MCAP metadata/attachments, and decoded protobuf values.
3. `tests/parity.py`: Runs `runner.py` (Python) and `ksu_daq` (C++) simultaneously on `vcan0` with the full decode vector set and asserts identical topic sets and byte-for-byte identical message sequences per topic.
4. `tests/send_vectornav_time.py`: Injects `vectornav_time` shifted `+5 s` into `ksu_daq.service` → verifies `chronyd` steps the clock, `ksu_daq` logs the step, and MCAP recording rotates to `>= 2` files.
5. `tests/control_sil.py`: Exercises `ksu_daq_control` against `vcu-sil` across engagement, single corrupted-CRC rejection and recovery, `SIGKILL` `< 30 ms` VCU fallback, restart settling with zero rejections, and clean `SIGTERM` disengage (`not requested`).
6. Systemd service RT check: Verifies `ksu_daq_control.service` runs as non-root `nixos`, engages `vcu-sil` at 150 Nm, and applies `SCHED_FIFO 80` (`FF 80`) to its control loop thread only.
7. `tests/bms_sim_check.py`: Multi-bus cell sweeps, lumped-pack voltage-drop parity (`--no-spread`), and live `M166` current tracking with cell spread.
8. `tests/plant_check.py`: Closed-loop `ksu_daq_plant` + `ksu_daq_bms_sim` under 100 Hz `M192` torque commands, verifying Foxglove 3D/state topics, inverter/wheel-speed/VectorNav CAN feedback, and BMS DC current tracking.

---

## 9. Roadmap & Evolution

With the C++ logger, supervisor transport, shared models, and virtual car in place and verified, the remaining steps toward full hub-motor torque vectoring are:

1. **MCAP replay source:** Feed recorded or `kmslap`-exported MCAP files through the same CAN decoding interface as `SocketCanReader`, enabling deterministic offline controller verification against logged runs.
2. **State estimation library (`ksu_daq_estimation`):** Real-time vehicle speed (VectorNav + wheel speeds), filtered `ax`/`ay`, wheel loads (via `ksu_daq_models::estimate_wheel_loads` or AN1 load cells), and per-wheel slip.
3. **QP torque-vectoring controller:** Port `kmslap/vcu/torque_control.py` (4-wheel/AWD QP with `qpOASES` at 100 Hz, 80 kW electrical limit, tire grip/yaw constraints, and regen vectoring) into `ksu_daq_control_app`, emitting `pi_motor_torque_command` (`0x11`) alongside live controller switching and parameter tuning over Foxglove.
4. **External-car SIL closed loop:** Connect `kms-vcu`'s SIL directly to `ksu_daq_plant` once `kms-vcu` exposes an external-plant mode, closing the loop across plant, BMS, VCU firmware, Pi controller, and logger.
