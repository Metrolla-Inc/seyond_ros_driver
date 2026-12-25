# AGENTS.md — seyond_ros_driver

## What this repo is

The **Seyond (Innovusion) lidar ROS 2 driver**, packaged into Docker images
for Metrolla edge units:

- `src/seyond_lidar_ros/` — the vendor driver source (ROS 1 + ROS 2
  adapters, ROS 2 Jazzy is what we ship). `seyond_node` connects to the
  lidar over TCP/UDP (`lidar_ip`, default `172.168.1.10`) and publishes the
  pointcloud on `frame_topic` (default `/iv_points`).
- `src/seyond_lidar_ros/launch/start_with_config.py` — the launch entry the
  images use; it selects the YAML config that drives the node.
- `src/seyond_lidar_ros/config/config.yaml` — single-lidar config.
- `src/seyond_lidar_ros/config/two-config.yaml` — dual-lidar config
  (lidar-2 on `/iv_points2`). **Exists only from v1.0.7-dual /
  `feat/dualdriver`** — not on `main` yet.
- `Dockerfile` / `Dockerfile.deb` / `Dockerfile.unified` + entrypoints —
  image builds; the vendored SDK ships as
  `seyond-ros2-jazzy-*.deb` (+ a git submodule), which is why CI has **no
  colcon build job** (Phase-5 work; see TESTS.md).

## Single vs dual images, fleet usage

- Version tags: `v1.0.x` = single-lidar; `v1.0.x-dual` = dual-lidar image.
- Edge fleets (self-hosted **openBalena** at `ob.metrolla.com`, repo
  `balena-fleets`) pin the image via the **`DRIVER_VERSION`** fleet/device
  variable — bumping `DRIVER_VERSION` is how a unit moves driver versions.
- Dual behavior at runtime is selected by the **`DUAL_LIDAR`** env var on
  the device (`1`/`true` ⇒ `two-config.yaml`; unset/`0`/`""`/`false` ⇒
  `config.yaml`).
- History: `v1.0.5-dual`/`v1.0.6-dual` were broken in the field (crash-loop
  at plant1 precise-doorway, stopgap patched in-container);
  `v1.0.7-dual` (commits `4a4e5f2`/`e7f10f0`, branch `feat/dualdriver`) is
  the repo fix. Registry blobs live in Cloudflare R2 — pushes are capped by
  a ~40 Mbps uplink; never run parallel/duplicate pushes.

## Driver settings: legacy mode and the opt-in contract (C9)

The main image (`Dockerfile`, `ghcr.io/metrolla-inc/seyond_drivers:<tag>`) runs in one of two
modes, chosen per container by **`METROLLA_DRIVER_CONTRACT`**:

| `METROLLA_DRIVER_CONTRACT` | Mode | Who |
|---|---|---|
| unset, empty or `0` | **legacy**: exactly the released image (v1.0.8-packets) | every existing fleet |
| `1` | **contract**: the environment contract below | metrolla-edge, new deployments |
| anything else | refused: exit 1, one line naming the variable and `1` | — |

`entrypoint.sh` (and `entrypoint-unified.sh`) start with a block that, only when the switch is set
and not `0`, execs `/opt/metrolla/seyond/docker/contract-entrypoint.sh`; the rest is the released
entrypoint byte for byte (`tests/legacy`). The `-hb` and `-unified` images have no contract: the
block refuses the switch there (exit 1) instead of ignoring it. Image entrypoint, default command
and user (root) are unchanged.

**Legacy mode** is unchanged: the command (image CMD `ros2 launch seyond start_with_config.py`,
or the fleets' `bash -lc "... ros2 launch seyond start.py lidar_ip:=..."`) runs with the
environment as given; `DUAL_LIDAR` selects `two-config.yaml` in `start_with_config.py`. One driver difference
from v1.0.4-metrolla.6: a file without the key `time_source` is stamped `auto` ("Cloud stamps" below).

**Contract mode** follows the contract of the LSLiDAR, Quanergy and Hesai images
(`Metrolla-Inc/lslidar_ros2_driver`, `Metrolla-Inc/quanergy_client_ros`,
`Metrolla-Inc/HesaiLidar_ROS_2.0`). `docker/seyond_env.py` checks the environment, renders the
vendor-format `config.yaml` for one lidar to `$SEYOND_RUN_DIR/config.yaml` (`/tmp/seyond`), and
execs `seyond_node --ros-args [-r __ns:=/<SENSOR_ID>] -p config_path:=<that file>` (PID 1, gets
SIGTERM). Subcommands: none or `run` (the image CMD means `run` too); `check` / `check --json`.
Anything else is refused. Refusal = exit 1, one stderr line per problem naming the variable and
what it accepts.

| Variable | Required | Accepted | Default | Becomes |
|---|---|---|---|---|
| `METROLLA_DRIVER_CONTRACT` | yes | `1` | — | contract mode |
| `LIDAR_MODEL` | yes | `robin-w`, `robin-elite` (`robin-e1x`), `robin-e2`, `falcon-k1`, `falcon-k2`, `falcon-k24`; any case, optional `seyond-`, `-`/`_` ignored. `hb-d1`/`hummingbird` refused (-hb image), `robin`/`falcon` refused (ambiguous) | — | a check and the file header; the SDK identifies the sensor itself |
| `SENSOR_IP` | yes (optional with `RECORDING_FILE`) | the sensor's IPv4 address, unicast | — | `lidar_ip` (the SDK drops UDP from other sources); with a recording `""` when unset, never contacted |
| `SENSOR_ID` | no | `^[a-z][a-z0-9_]{0,30}$` without `__` | none | namespace `/<id>` and `lidar_name` |
| `DATA_PORT` | no | 1024-65535 | 8010 | `udp_port` (always UDP data) |
| `DEVICE_PORT` | no | 1024-65535 | 8010 | `port` (the sensor's TCP command port; equal to `DATA_PORT` is fine) |
| `HOST_IP` | no | IPv4, optionally `/1`-`/32`; not the sensor; with a prefix the sensor must be inside | none | a check only |
| `FRAME_ID` | no | 1-64 of letters, digits, `_`, not starting with a digit | `seyond` | `frame_id` |
| `POINTCLOUD_TOPIC` | no | a ROS topic name | `iv_points` (relative: `/iv_points` without `SENSOR_ID`) | `frame_topic` |
| `TIME_MODE` | no | `auto`, `host`, `sensor`; `gps`, `ptp`, `ntp` (= `sensor`); any case | `auto` | the Metrolla key `time_source` (`auto`/`host`/`sensor`), live only (a recording: header only, `RECORDING_STAMPS` decides); "Cloud stamps" below |
| `PUBLISH_SCAN` | no | false values only | — | the driver has no LaserScan |
| `SEYOND_RUN_DIR` | no | an absolute path | `/tmp/seyond` | where `config.yaml` is written |
| `MIN_RANGE` | no | metres: a decimal number >= 0, at most three decimals and 999999.999 (`0.4`, `2`, `2000.0`; not `nan`, `inf`, `1e3`, `+1`, `.4`, `0.4m`); below `MAX_RANGE` | `0.1` (vendor `config.yaml`) | `min_range` (points nearer are dropped); live and recording alike |
| `MAX_RANGE` | no | the same form; above `MIN_RANGE` (either compared with the other's default when that is unset) | `2000.0` (vendor `config.yaml`) | `max_range` (points farther are dropped); live and recording alike |
| `DUAL_LIDAR` | no | unset, empty or false | — | one container per sensor (each with its own `DATA_PORT`) |
| `RECORDING_FILE` | no | an absolute path under `/var/lib/metrolla/recordings/` (letters, digits, `_ . - /`, no `.`/`..` components, at most 255 characters), a readable regular file there | unset = live sensor | `pcap_file` (recording playback, below) |
| `RECORDING_FORMAT` | with `RECORDING_FILE` | `pcap` (any case); `pcapng` refused by name ("convert on the host: editcap -F pcap") | — | a check; refused without `RECORDING_FILE` |
| `RECORDING_LOOP` | no | `1` or `0` | `1` | `file_rewind: -1` (loop for ever) or `0` (play once); refused without `RECORDING_FILE` |
| `RECORDING_STAMPS` | no | `now` or `recorded` (any case) | `now` | `stamp_host_time: true` (host-clock stamps keeping the recorded spacing) or `false` (the packets' own time); refused without `RECORDING_FILE` |
| `RECORDING_METADATA` | for compact data | the sensor's angle table (`sensor-tool get-hv-table`): `RECORDING_FILE`'s path rules, a file that passes the table check below; refused without `RECORDING_FILE` | unset | `hv_table_file` |
| `RECORDING_STATE_FILE` | no | the Hesai image's rule: `/run/metrolla/recording-state/<name>.json`, the name 1-123 of letters, digits, `_ . -` (not starting with `.` or `-`), no directories; refused without `RECORDING_FILE` | unset = no state file | the Metrolla key `recording_state_file` (only when set): the playback state, below |

- Fixed in every render: `continue_live: true` (gotcha 4), UDP data, no file source except
  `pcap_file` with `RECORDING_FILE`, `packet_rate: 10000` (1.0x), `packet_topic: iv_packets`
  (relative); every other key is the vendor `config.yaml` value. `tests/unit/test_legacy_parity.py`
  pins the ones Lane 4's 2.3.3 parity inventory calls "image-baked, equal today" (`reflectance_mode`,
  `multiple_return`, `coordinate_mode`, `aggregate_num`, `enable_falcon_ring`, `packet_mode`,
  `continue_live`, `log_level`) to `config.yaml` and `two-config.yaml`, in live and recording renders.
- `MIN_RANGE` / `MAX_RANGE` (from v1.0.4-metrolla.4): the release's live path (metrolla-edge's legacy
  `config.yaml.j2`) renders `min_range: 0.4`, the contract's default is the vendor's 0.1, so a host
  that wants a recording to replay as live sets `MIN_RANGE=0.4` (and `MAX_RANGE=2000.0`). The driver
  itself only logs (and keeps running) when `min_range >= max_range`, `max_range < 2.0` or
  `min_range > 550` (`input_parameter_check`); the contract refuses the first, accepts the others.
- Empty values refused; typos and other drivers' names refused with "did you mean" (`LIDAR_IPS` ->
  `SENSOR_IP`, `UDP_PORT` -> `DATA_PORT`, ...) for names starting `SEYOND_`, `LIDAR_`, `SENSOR_`,
  `DATA_`, `DEVICE_`, `HOST_`, `TIME_`, `FRAME_`, `POINTCLOUD_`, `POINT_`, `PUBLISH_`, `UDP_`,
  `DUAL_`, `CONTINUE_`, `RECORDING_`, `MIN_`, `MAX_` (`MIN_DISTANCE` -> `MIN_RANGE`,
  `MAX_DISTANCE` -> `MAX_RANGE`, `RECORDING_STATE` -> `RECORDING_STATE_FILE`). `METROLLA_*`, `ROS_*`, `RMW_*`, `FASTRTPS_*`, `HOME`, `TZ` pass through.
- Any uid (97000 in the product), read-only root with a tmpfs `/tmp` (else "cannot write"), host
  network and IPC, `cap_drop: [ALL]`, `no-new-privileges`; no privileges or `NET_ADMIN` needed. No
  health check is built in (it would change legacy containers); compose can use
  `grep -qsx seyond_node /proc/[0-9]*/comm` (liveness only).
- Without a sensor the node stays up and retries `inno_lidar_start` every 10 s (continue_live).

### Cloud stamps (`TIME_MODE`, the key `time_source`, from v1.0.4-metrolla.6)

The 2.3.3 certification of a real Robin E1X without a PTP grandmaster found every cloud stamped
1970 + the sensor's uptime (the vendor driver stamps with the sensor's clock whatever its state) and
the contract refusing `TIME_MODE=host`. `src/driver/time_source.hpp` (header only, unit-tested with g++)
and `driver_lidar.cc` (`begin_frame`, `frame_stamp_us`) now stamp a live sensor's clouds by the key
`time_source`:

| `time_source` (TIME_MODE) | The cloud's stamp |
|---|---|
| `auto` (`auto`, the default; also when the key is absent: vendor files, the fleets' `config.yaml`, `start.py`) | the sensor's clock while it is synced, else this host's clock at the frame's first packet |
| `host` (`host`) | this host's clock at the frame's first packet (`std::chrono::system_clock`, the ROS clock without sim time) |
| `sensor` (`sensor`, `gps`, `ptp`, `ntp`) | the sensor's clock, the frame's `ts_start_us`: the vendor behaviour (an unsynced sensor stamps from 1970) |

- **Synced** = the data packet's `InnoCommonHeader.timestamp_sync_type` (4 bits, `enum InnoTimeSyncType`,
  `inno_lidar_packet.h`) is `GPS_LOCKED` (4), `PTP_LOCKED` (7) or `NTP_LOCKED` (11), **and** its
  `ts_start_us` is after 2000-01-01. INIT, UNLOCKED, LOST, HOST, NONE and RECORDED are not synced. The
  SDK itself never reads the field (only its Wireshark dissector names it). Real packets (2.3.3
  certification captures, outside the repository): the E1X without a grandmaster (firmware
  robine-lite-release-1027, `ptp-lost`) sent type 14 `PTP_LOST` in all 13,795 data packets read, with
  `ts_start_us` 1970-01-01T00:23Z; a lab Robin-W set to NTP sent type 11 `NTP_LOCKED` in all 2,837, with
  2026-12-02 UTC. A fleet Robin-W locked to the unit's ptp4l should send 7; not seen in a capture.
- The decision is per frame, from the frame's first packet. When the source changes the stamp is
  max(the new source's time, last stamp + 1 ms), so stamps never go back at a switch; within one
  source they are that source's. A synced sensor's stamps are exactly the vendor's.
- One log line at the first frame and at each change, naming the source and the sensor's sync state
  (a warning when the sensor is not synced); per direction at most one a minute, with the number of
  changes held back.
- Not changed: a recording (pcap, `inno_pc`, rosbag replay) keeps the recorded time and
  `stamp_host_time` (`RECORDING_STAMPS`) decides; packet mode (`packet_mode: true`) publishes the
  sensor's `ts_start_us`; the IMU message and the points' own `timestamp` field keep the sensor's time.
- Legacy mode: the entrypoint and the files are the released ones, but the driver reads an absent key
  as `auto`, so an unsynced sensor's clouds carry this host's clock there too. `time_source: sensor`
  in the file keeps the old stamps.

**The sensor's PTP lines.** A Seyond relays its own ptp4l's log as remote messages tagged
`[FROM_PTP4L]`; the E1X without a grandmaster gave "Waiting for ptp4l..." once a second and "selected
local clock ... as best master" about every 2.5 s, each logged by the driver as a warning (895 of the
1,210 driver lines in 635 s, 1.4 lines/s; with the limit: 2 kinds, about 22 lines in that time). Now a remote warning carrying the tag is logged the first time,
then at most once a minute per kind (the text after the tag with digit runs folded to `#`, at most 64
kinds), with "repeats are logged at most once a minute; N held back since the last". Other sensor
messages, and every error, are logged as before.
- `seyond_node` exits with status **0** when its YAML does not parse (vendor code): a
  `restart: on-failure` policy would not restart it. The contract's render always parses.

### Recording playback (`RECORDING_FILE`, from v1.0.4-metrolla.3)

Contract mode only. With `RECORDING_FILE` the driver replays a classic pcap recording of a Seyond's
UDP stream instead of a sensor, publishing on the same topic, frame and namespace as live
(`SENSOR_ID`, `FRAME_ID`, `POINTCLOUD_TOPIC` as above). Legacy mode ignores every `RECORDING_*`
variable, and `MIN_RANGE` / `MAX_RANGE`, as the released image does
(`tests/legacy/cases/customer-b-retail-recording-vars.env`, `tests/regression/test_past_bugs.py` bug 4).

```yaml
    volumes:
      - /var/lib/metrolla/recordings:/var/lib/metrolla/recordings:ro
      - /run/metrolla/recording-state:/run/metrolla/recording-state   # writable, for the state file
    environment:
      METROLLA_DRIVER_CONTRACT: 1
      LIDAR_MODEL: seyond-robin-w
      SENSOR_ID: dock_west
      DATA_PORT: 8010                        # the port the sensor sent to in the recording
      RECORDING_FILE: /var/lib/metrolla/recordings/dock_west.pcap
      RECORDING_FORMAT: pcap
      RECORDING_LOOP: 1                      # default; 0 = play once
      RECORDING_STAMPS: now                  # default; recorded = the packets' own time
      RECORDING_METADATA: /var/lib/metrolla/recordings/dock_west.hvtable   # compact data (every Robin-W)
      RECORDING_STATE_FILE: /run/metrolla/recording-state/dock_west.json   # optional; playback state
      MIN_RANGE: 0.4                         # as the live template renders it (default 0.1)
      MAX_RANGE: 2000.0
```

What the driver does (read from the source; the line numbers move, the tests pin the text):

- `pcap_file` non-empty makes `DriverLidar::setup_lidar` take the pcap path before live
  (`driver_lidar.cc`): `inno_lidar_open_ctx` with `SOURCE_PCAP`. `InnoLidarClient(name, ctx)` creates
  `LidarClientCommunication` (the HTTP on TCP 8010 and the commands on TCP 8002) only for TCP and
  UDP sources, so with a recording nothing asks a sensor anything (`is_live_lidar_()` is false:
  no `before_read_start` HTTP, no `set_udp_ports_ip`), and `PcapInput` binds no UDP socket. The
  smoke tier runs it with `--network none` and finds no socket on 8010 or 8002.
- `SENSOR_IP` is therefore optional. `lidar_ip` is only copied into the pcap reader's parameters
  (it must be shorter than 16 characters); `PcapInput` does not filter by source address, so `""`
  is rendered when `SENSOR_IP` is unset. `DEVICE_PORT` is rendered and unused.
- `continue_live` does nothing for a file: it gates only the retry of `inno_lidar_start`, which
  does not open the file (the read thread does). Kept `true` as in every render.
- `packet_rate: 10000` is 1.0x: playback is paced by the packets' own `ts_start_us`, never by the
  pcap records' timestamps (which the SDK does not read). The SDK gives each frame the recorded time.
- Stamps (`RECORDING_STAMPS`, Lane 2, 2 Dec 2026: a demo unit judges a cloud by its stamp age, and
  tracking and TF dislike time going back). `now`, the default, renders the Metrolla key
  `stamp_host_time: true` (`driver_lidar.h`, `yaml_tools.hpp`, `ros2_driver_adapter.hpp`
  `frameStampNs`; with the playback state below, the vendor-code changes for playback). Each cloud's stamp is then the host
  clock with the recorded spacing: the offset (host - recorded) is set at the first cloud and
  again whenever the recorded time goes back (a loop) or jumps more than 1 s ahead, so stamps never
  go back in time. The per-point `timestamp` field keeps the recorded time. `recorded` renders
  `false`: the packets' own time, as the vendor driver does, so each loop goes back in time. The
  key is rendered only in recording mode (a live render is the vendor's keys), and a vendor file
  without it means `false`. Only the ROS 2 adapter reads it (the image ships ROS 2 Jazzy).
- At a re-anchor the stamp is max(host clock, last stamp + 1 ms): a real recording's loop gave one
  stamp 0.7 ms back (its last cloud was stamped ahead of the host clock).
- `file_rewind: -1` loops for ever; `0` plays the file once, then the node stays up and publishes
  nothing: the read stage ends with "reach file end" (`INNO_MESSAGE_CODE_READ_FILE_END`) and
  nothing restarts it (the start-retry thread only retries a failed `inno_lidar_start`). The driver
  logs "recording ended (played 1 time(s)); the node stays up and publishes nothing". The smoke tier
  checks the container is still running 10 s after the end.
- The reader keeps only IPv4/UDP datagrams to `udp_port` (`driver_lidar.cc` sets data, status
  and message port all to `DATA_PORT`), one InnoDataPacket per datagram, IP fragments reassembled.

**The playback state (`RECORDING_STATE_FILE`, from v1.0.4-metrolla.4).** The same file, keys and
rules as the Hesai image (`HesaiLidar_ROS_2.0`, `src/manager/recording_state.hpp`), so the host reads
one format for every vendor:

```json
{"state": "playing", "loops_done": 2, "started_at": "2026-12-04T23:10:05Z"}
{"state": "ended", "loops_done": 1, "started_at": "2026-12-04T23:10:05Z", "ended_at": "2026-12-04T23:10:15Z"}
```

- `run` writes the first state (`playing`, `loops_done` 0, `started_at` = now, UTC, whole seconds)
  before the driver starts and passes `started_at` in `METROLLA_RECORDING_STARTED_AT`; if it cannot
  write (no writable directory mounted at `/run/metrolla/recording-state/`), it refuses to start with
  one line naming `RECORDING_STATE_FILE`. `check` writes nothing.
- The driver (`src/driver/recording_state.hpp`, used only for a pcap source) counts a loop when a
  cloud's recorded start time is more than 1 ms earlier than the one before (the SDK has no rewind
  callback; the `stamp_host_time` re-anchor uses the same rule) and writes `playing` with
  `loops_done` from its publish thread, at most once a second. After the last play
  (`RECORDING_LOOP=0`: one) the SDK's message callback gets `INNO_MESSAGE_CODE_READ_FILE_END`; the
  driver writes `ended` with `loops_done` = plays (1) and `ended_at`, once. The message comes from the
  read stage, so the last cloud or two may be published just after `ended` is written. With
  `RECORDING_LOOP=1` it never ends.
- Every write is atomic: a temporary file `.<name>.<pid>.tmp` in the same directory, fsync, mode
  0644, rename. A failed write is logged once ("cannot write the recording state file") and playback
  goes on.

The start-up check (`inspect_recording` in `docker/seyond_env.py`, before the driver is started;
also run by `check`, whose `--json` reports `recording`: file, format, loop and what the scan found).
`PcapInput` `fread()`s the 24-byte header in host byte order (little-endian on amd64/arm64) with no
magic check, and a file it cannot open makes the read stage retry at once, for ever. Refused, one
line naming `RECORDING_FILE`, exit 1:

| File | Why |
|---|---|
| missing, not a regular file, unreadable by the driver's uid, a link out of the directory | the SDK would spin on it |
| pcapng (`0a 0d 0d 0a`) | not classic pcap: `editcap -F pcap IN.pcapng OUT.pcap` |
| big-endian pcap (`a1 b2 c3 d4`, `a1 b2 3c 4d`), modified pcap (`a1 b2 cd 34`), anything else | link type and lengths would be misread |
| link type other than 1 (Ethernet) or 113 (Linux cooked); `tcpdump -i any` on libpcap 1.10+ writes 276 | "pcap datalink not supported" |
| a record longer than 65536 bytes | the reader's buffer is 65536 bytes |
| no IPv4/UDP packet to `DATA_PORT` in the first 64 MiB (the ports it does hold are named, most common first) | every packet would be dropped |
| packets to `DATA_PORT` captured cut short (`-s` below the packet size) | the reader would copy past them |

Little-endian microsecond (`d4 c3 b2 a1`) and nanosecond (`4d 3c b2 a1`) pcap are both read: the
record timestamps are unused.

**Compact data and the angle table (`RECORDING_METADATA`).** A real Robin-W sends compact sphere
packets (`INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD`, 13): each block carries a polygon angle and a
scan line, and the SDK takes every point's direction from the sensor's angle table
(`get_block_full_angles_interpolate_impl`). Live, the driver fetches the table once over HTTP
(`GET :8010/command/?get_anglehv_table`, `lidar_client_communication.cpp`); a capture of the UDP
stream does not contain it, and a pcap source has no connection to ask. So the table is saved from
the sensor beside the recording (`sensor-tool get-hv-table`) and passed as `RECORDING_METADATA`,
rendered as the vendor key `hv_table_file` (read whole by `DriverLidar`'s constructor). The scan
types the packets to `DATA_PORT` (byte 38 of a UDP payload starting `6a 17`):

| Type | Packet types | Without `RECORDING_METADATA` |
|---|---|---|
| compact sphere | 13 Robin-W, 16 Robin-ELITE, 19 Robin-E2X, 22 Hummingbird, 25 Robin-E2 (`CHECK_CO_SPHERE_POINTCLOUD_DATA`) | **refused**: "...is compact (sphere) data (...), which needs the sensor's angle table: RECORDING_METADATA=<file saved with sensor-tool get-hv-table>" |
| sphere | 1, 7, 9 (angles in the block header) | fine |
| xyz | 4, 8, 10, 15, 18, 21, 24 | fine |

The table file is checked as the SDK checks a table packet; refused with one line naming
`RECORDING_METADATA` otherwise (the same `check_hv_table` is in `sensor_tool.py`; offsets are
little-endian):

| Bytes | Rule |
|---|---|
| 0-1 | `6a 17` (`kInnoMagicNumberDataPacket` 0x176A) |
| 10-13 | the packet's size (`common.size`) = the file's size |
| 38 | an angle-table type: 100 Robin-W, 101 Robin-ELITE, 103 Hummingbird, 104 Robin-E2X, 105 Robin-E2 |
| size | at least 70 + that model's `Inno*AngleHVTable` (Robin-W 50,512 in all; ELITE 100,432; E2X 200,272; E2 399,952; Hummingbird 197,200), at most 2,000,000 (`kInnoAngleHVTableMaxSize`) |
| 6-9 | CRC32C (start and final xor 0xffffffff) of bytes 0-5 and 10 to the end (`calculate_packet_crc32`) |
| 70-71 | the table version (0.1 on a Robin-W): reported, not checked |

With compact data the table's type must serve it (13 needs 100, 16 needs 101, 19 needs 104, 22 needs
103, 25 needs 105). A table with an xyz or sphere recording is accepted and unused. A real Robin-W's
table (firmware rwg-release-2835): 50,512 bytes, packet version 0.0, `lidar_type` 0, type 100, one
item of 50,442 bytes, flags 0x880, payload version 0.1, id 0; its capture was all type 13 (and
message packets, type 3). `check --json` reports `recording.data_type`, `packet_types` (counts by
type) and `hv_table` (file, bytes, sha256, type, model, version).

Driver changes for the table (`driver_lidar.cc`, the smallest that stop the flood): a pcap or
`inno_pc` source never asks the SDK for the table (in pcap mode `get_anglehv_table` returns -1 at
once, with no connection: a mutex and a map lookup per call, but the driver logged "Get Generic
Compact Table failed" for every compact packet, ~1,900 lines/s); the failure is logged once, then
at most once per 10 s with a count. A table from `hv_table_file` is also given to the SDK
(`inno_lidar_set_anglehv_table`, after `inno_lidar_open_ctx`): otherwise its deliver stage allocates
and frees 2 MB per compact packet trying to fetch one. Live behaviour is the vendor's (it still asks
for every compact packet until a table arrives; only the log is limited). Not verified here: a real
Seyond recording replayed by the image (Lane 4 on bench3, with a lab capture and its table); the
smoke tier replays `fake_seyond.py --data compact --hv-table`.

metrolla-edge's driver template would pass (instead of today's bind-mounted `config.yaml` and
`command`):

```yaml
    user: {{ ids.dds }}
    read_only: true
    tmpfs: [/tmp]
    environment:
      METROLLA_DRIVER_CONTRACT: 1
      SENSOR_ID: {{ sensor.id }}
      LIDAR_MODEL: {{ sensor.model }}        # seyond-robin-w
      SENSOR_IP: {{ sensor.ip }}
      DATA_PORT: {{ sensor.data_port }}
      FRAME_ID: seyond
      POINTCLOUD_TOPIC: /iv_points           # or the default /<sensor.id>/iv_points
      TIME_MODE: ptp                         # = sensor: 1970 stamps from an unsynced sensor; leave unset for auto
      ROS_LOCALHOST_ONLY: 1
```

Base images: `ros:jazzy-perception-noble` as before, pinned in all three Dockerfiles by its index
digest `sha256:233408de3a53d864d7f5e1c8c6ff7948d126162f22221c8f0a8785ab7b03095b` (Docker Hub,
2026-11-21). **Releases**: the three image workflows push only for a pushed `v*` git tag
(`seyond_drivers:<tag>`, `<tag>-hb`, `<tag>-unified`), never overwrite an existing image tag, and
record the digest; pull requests build without pushing; branch pushes push nothing (before: `main`,
`master` and `v*` branches pushed `:<branch>`, `-hb`, `-unified`, and every build rewrote the cache
tags `:latest`, `:latest-hb`, `:latest-unified`).

## sensor-tool: the sensor's own settings

`docker/sensor_tool.py` is installed in the main image as `/usr/local/bin/sensor-tool` (not in the
`-hb` and `-unified` images). The driver never runs it. The host does (`metrolla-hostd`, verb
`sensor.program`; metrolla-edge `docs/sensor-program.md` has the interface, version 1, and the job
around it), in its own container with `--entrypoint sensor-tool`, the host's network, and this
sensor's driver stopped.

```
sensor-tool probe    --ip A [--model M]
sensor-tool get-net  --ip A [--model M] --driver-stopped
sensor-tool set-net  --ip A --new-ip B --netmask M --gateway G [--no-reboot] [--dry-run] --driver-stopped
sensor-tool set-dest --ip A --dest-ip H --data-port P [--dry-run] --driver-stopped
sensor-tool set-ptp  --ip A --transport L2|UDPv4 --domain N --delay-mechanism E2E|P2P --timescale UTC|TAI [--dry-run] --driver-stopped
sensor-tool set-time --ip A --source host|ntp|ptp [--ntp-server B] [--dry-run] --driver-stopped   (Seyond only; not interface version 1)
sensor-tool get-hv-table --ip A --out FILE [--model M] [--timeout S]                                (Seyond only; not interface version 1)
```

One JSON object per run, also for a usage error; exit 0 reported/set/unchanged, 2 a dry run that
would change, 1 refused/failed/no answer, 3 unsupported, 5 a change sent and not read back.

Two channels: text commands on TCP 8002 (one connection per command; **the control session**:
every command that uses it needs `--driver-stopped`, and the tool never has two open at once)
and HTTP reads on TCP 8010 (`/command/?get_sn`, `get_model`, `get_fw_version`,
`get_udp_ports_ip`, `get_time_sync_type`, and the binary `get_anglehv_table`; the driver's own port,
not a control session). **Never
read a Seyond through its web pages**: on TCP 80 and 8088 some plain GETs act (`:8088/reboot?safe_code=1`,
`/cgi-bin/factory_reset.cgi`, `network_reset.cgi`, `safemode_boot.cgi`, `normal_boot.cgi`,
`create_backup.cgi`). The module's text names the
file and line of every fact (the SDK submodule, the fleet's PTP service
`core_system_containers/fs/usr/sbin/run_ptp4l.sh`, the vendor's binary).

| Command | Does | Cannot, or not known |
|---|---|---|
| `probe` | HTTP only: serial number, model letter, firmware | the MAC address: no command for it is known |
| `get-net` | `get_network`, `get_i_config time`, `get_status` (TCP 8002), `get_udp_ports_ip` (HTTP) | the form of the `get_network` reply is in no source: it is read leniently, and what is not understood is null with a warning |
| `set-net` | `set_network`: twelve numbers (address, netmask, gateway), and the three addresses only if the sensor answers `Invalid command`; then both addresses are watched, and `reboot 1` is sent when the new address is stored and not taken | **`set_network` and `get_network` are known only from the vendor's closed tool** (`innovusion_lidar_util` in the SDK: its help text and the disassembly of `handle_set_network`). Tried by hand on a Robin-W and a Falcon K (2 Dec 2026): the twelve-number form is taken, the reply is `Set network: IP=.. netmask=.. gateway=..` and "Please power cycle the LIDAR", `get_network` (`IP=.. netmask=.. gateway=..`) says the new values at once, and the address is taken at `reboot 1` (49-77 s) |
| `set-dest` | the sensor's file PCS_ENV (TCP 8002, `download_internal_file` / `upload_internal_file`, as the maker's tool): `UDP_IP` and the three `UDP_PORT_*` (all three to `--data-port`, as the driver's own request has them: message and status ports that were different are not brought back by setting the old address and data port again; the lines before are in the answer), every other byte kept; read back, and only when exact `reboot 1`; `set` when the sensor has restarted, says the new destination and still has the file. **It restarts the sensor** (49-77 s; `--verify-timeout` is one limit for the whole run, 180 s unless given; under 80 s it is `refused` and nothing is written). When the sensor comes back saying something else, the file it had is put back and it is restarted again (`failed`). The lines before are in `before.dest.file.lines` and in a warning: `--dry-run` shows them and writes nothing | a sensor that does not know the file commands (`unsupported`, nothing written); a file that is not understood (`refused`). The driver's request (`set_udp_ports_ip`, ports only) is no substitute: on a real Robin E1X it answered 200 and changed nothing. **Not run against a real sensor**: the steps were done by hand with the maker's tool on a Robin E1X (9 Dec 2026); what `get_udp_ports_ip` says for a unicast `UDP_IP` has not been seen |
| `set-ptp` | `set_i_config time ptp_automotive 0`, and `time_stamping` by the model letter (`h` 1, `w` and `l` 0, another letter: left alone); read back | **L2 and peer-to-peer PTP** (the whole step is `unsupported`: they exist only as gPTP); a domain other than 0; a timescale other than the model's (`w`, `l` TAI, `h` UTC). Where `[time]` has the source keys, it also sets `ptp_en 1` and the other sources 0 |
| `get-hv-table` | one HTTP GET of `/command/?get_anglehv_table` (after `get_sn`, `get_model`, `get_fw_version`); the reply checked with `check_hv_table` (the table rules above) and written to `--out` atomically (a temporary file beside it, fsync, rename), mode 0644. One JSON object: `ok`, `out`, `bytes`, `sha256`, `model`, `fw`, `table` (type, model, version), `outcome`, `exit_code` (0 reported; 1 refused, failed, no-answer), `message`, `sessions`, `warnings` (a table type other than the model letter's: `w` 100, `l` 101). No `--driver-stopped` (HTTP only); nothing written unless the reply passes | Tried on a Robin-W by hand (2 Dec 2026): 50,512 bytes, type 100, valid CRC; the tool itself only against the fake |
| `set-time` | the clock source: the other sources' keys (`ptp_en`, `ntp_en`, `gps_pps_en`) to 0, then `ntp_server "B"` (quoted), then the source's key to 1; read back with `get_i_config time`; for NTP, waits up to 30 s for `get_time_sync_type` 11 (locked) and warns if not | GPS (`unsupported`: it needs a receiver); a sensor without the source keys (`unsupported`). Found on real sensors, in no vendor source: an unquoted text value is answered `Invalid command parameters.` and not taken; `get_status` `time_config` stays 0 on a Robin-W with NTP, so the keys decide |

- A field is listed in `unsupported` only when a value other than the sensor's is asked for.
- Reading (`Reader`) and writing (`Writer`) are separate code. The reader refuses any text that is
  not one of its three read commands (and any file but PCS_ENV), and a writer exists only in a run that writes with
  `--driver-stopped`.
- The part of the file between "the interface" and "Seyond: the two channels" is the same text in
  every driver repository's sensor-tool (HesaiLidar_ROS_2.0, lslidar_ros2_driver, ouster-ros); a
  test pins its hash. Change it in all of them or in none.
- **The host clock source loses the time at every restart**: the clouds are then stamped in
  seconds since the boot (near 1970). A Seyond with no PTP grandmaster should run NTP from the
  unit (`set-time --source ntp --ntp-server <the unit's address on the sensor network>`); `get-net`
  and `set-time --source host` say so in `warnings`.
- **The tool itself has not been run against a real sensor**; the commands it sends were tried by
  hand on two (2 Dec 2026). Tests: `tests/unit/test_sensor_tool.py`, against
  `tests/unit/fake_seyond_sensor.py` on loopback.

## Gotchas (the bug classes this gate exists for)

1. **Always-true env checks.** `os.environ.get('X') is True or 1 or "1"`
   parses as `(x is True) or 1 or "1"` and is constant-true; and
   `environ.get(...) is True` alone is constant-FALSE (env values are
   strings). Either way the flag is not actually consulted. Parse env flags
   with an explicit truthy-string set (`{'1','true','yes','on'}`), and keep
   a source-level test asserting the broken pattern stays absent.
2. **Config files must be CMake-installed.** A config referenced by a
   launch file but missing from the `install(FILES … DESTINATION share/…)`
   block exists in the repo yet not in the image ⇒ crash-loop only at
   deploy time. Every new config needs an install rule AND a test.
3. **Topic-name typos are silent.** `/iv_point2` vs `/iv_points2` produces
   zero errors — data just never reaches downstream. Topic names are a
   contract with consumers; pin them in tests, don't eyeball them.
4. **`continue_live: false` = zombie driver.** The start-retry loop in
   `driver_lidar.cc` is gated on `continue_live`. False means one connection
   attempt ever; a lidar that is late to boot leaves a running-but-deaf node
   that connectivity checks call healthy. Ship `true` on edges. Since the
   2026-08-31 vendor sync (upstream `18c5c93`) there is no fatal-error
   reconnect any more: mid-run recovery is the SDK's UDP read loop, so ship
   UDP data (`udp_port >= 0`), never TCP data.

## Setup / running tests

CI uses Python 3.12; tests need only `pytest` and `pyyaml` (and the SDK submodule:
`git submodule update --init`):

```bash
python3 -m pip install pytest pyyaml
python3 -m pytest tests/ -v -ra
```

See **TESTS.md** for the full suite inventory, expected counts on `main`
vs `feat/dualdriver`, the strict-xfail policy, and the PASS/FAIL/SKIP/ABORT
outcome semantics.

## Rules for agents working here

- The regression-gate program is **strictly additive**: add tests/CI/docs;
  do not modify driver source or delete files. (C9 changed no driver source; it replaced the
  stale fatal-error-reconnect assertion in `tests/test_continue_live.py`, see TESTS.md.)
- Legacy mode must not change: `tests/legacy` compares fleet environments with goldens made
  from the released entrypoint. A contract change changes a golden: `REGEN=1`, read the diff,
  update the table above.
- Fix-presence tests are **conditional strict xfails** keyed off the tree
  itself. When `feat/dualdriver` merges to `main` they flip to required-PASS
  automatically; if one then errors as XPASS-strict, delete its marker —
  never loosen the assertion.
- Verify, don't guess: never report a suite that could not run as healthy
  (ABORT ≠ PASS).
