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
environment as given; `DUAL_LIDAR` selects `two-config.yaml` in `start_with_config.py`.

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
| `TIME_MODE` | no | `sensor`, `gps`, `ptp`, `ntp`; **`host` is refused**: the driver always stamps with the sensor's clock | `sensor` | the file header only |
| `PUBLISH_SCAN` | no | false values only | — | the driver has no LaserScan |
| `SEYOND_RUN_DIR` | no | an absolute path | `/tmp/seyond` | where `config.yaml` is written |
| `DUAL_LIDAR` | no | unset, empty or false | — | one container per sensor (each with its own `DATA_PORT`) |
| `RECORDING_FILE` | no | an absolute path under `/var/lib/metrolla/recordings/` (letters, digits, `_ . - /`, no `.`/`..` components, at most 255 characters), a readable regular file there | unset = live sensor | `pcap_file` (recording playback, below) |
| `RECORDING_FORMAT` | with `RECORDING_FILE` | `pcap` (any case); `pcapng` refused by name ("convert on the host: editcap -F pcap") | — | a check; refused without `RECORDING_FILE` |
| `RECORDING_LOOP` | no | `1` or `0` | `1` | `file_rewind: -1` (loop for ever) or `0` (play once); refused without `RECORDING_FILE` |
| `RECORDING_STAMPS` | no | `now` or `recorded` (any case) | `now` | `stamp_host_time: true` (host-clock stamps keeping the recorded spacing) or `false` (the packets' own time); refused without `RECORDING_FILE` |
| `RECORDING_METADATA` | — | refused, any value: Ouster recordings only | — | — |

- Fixed in every render: `continue_live: true` (gotcha 4), UDP data, no file source except
  `pcap_file` with `RECORDING_FILE`, `packet_rate: 10000` (1.0x), `packet_topic: iv_packets`
  (relative); every other key is the vendor `config.yaml` value.
- Empty values refused; typos and other drivers' names refused with "did you mean" (`LIDAR_IPS` ->
  `SENSOR_IP`, `UDP_PORT` -> `DATA_PORT`, ...) for names starting `SEYOND_`, `LIDAR_`, `SENSOR_`,
  `DATA_`, `DEVICE_`, `HOST_`, `TIME_`, `FRAME_`, `POINTCLOUD_`, `POINT_`, `PUBLISH_`, `UDP_`,
  `DUAL_`, `CONTINUE_`, `RECORDING_`. `METROLLA_*`, `ROS_*`, `RMW_*`, `FASTRTPS_*`, `HOME`, `TZ` pass through.
- Any uid (97000 in the product), read-only root with a tmpfs `/tmp` (else "cannot write"), host
  network and IPC, `cap_drop: [ALL]`, `no-new-privileges`; no privileges or `NET_ADMIN` needed. No
  health check is built in (it would change legacy containers); compose can use
  `grep -qsx seyond_node /proc/[0-9]*/comm` (liveness only).
- Without a sensor the node stays up and retries `inno_lidar_start` every 10 s (continue_live).
- `seyond_node` exits with status **0** when its YAML does not parse (vendor code): a
  `restart: on-failure` policy would not restart it. The contract's render always parses.

### Recording playback (`RECORDING_FILE`, from v1.0.4-metrolla.3)

Contract mode only. With `RECORDING_FILE` the driver replays a classic pcap recording of a Seyond's
UDP stream instead of a sensor, publishing on the same topic, frame and namespace as live
(`SENSOR_ID`, `FRAME_ID`, `POINTCLOUD_TOPIC` as above). Legacy mode ignores every `RECORDING_*`
variable, as the released image does (`tests/legacy/cases/resort-retail-recording-vars.env`).

```yaml
    volumes: [/var/lib/metrolla/recordings:/var/lib/metrolla/recordings:ro]
    environment:
      METROLLA_DRIVER_CONTRACT: 1
      LIDAR_MODEL: seyond-robin-w
      SENSOR_ID: dock_west
      DATA_PORT: 8010                        # the port the sensor sent to in the recording
      RECORDING_FILE: /var/lib/metrolla/recordings/dock_west.pcap
      RECORDING_FORMAT: pcap
      RECORDING_LOOP: 1                      # default; 0 = play once
      RECORDING_STAMPS: now                  # default; recorded = the packets' own time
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
  `frameStampNs`; the only vendor-code change for playback). Each cloud's stamp is then the host
  clock with the recorded spacing: the offset (host - recorded) is set at the first cloud and
  again whenever the recorded time goes back (a loop) or jumps more than 1 s ahead, so stamps never
  go back in time. The per-point `timestamp` field keeps the recorded time. `recorded` renders
  `false`: the packets' own time, as the vendor driver does, so each loop goes back in time. The
  key is rendered only in recording mode (a live render is the vendor's keys), and a vendor file
  without it means `false`. Only the ROS 2 adapter reads it (the image ships ROS 2 Jazzy).
- `file_rewind: -1` loops for ever; `0` plays the file once, then the node stays up and publishes
  nothing (the read stage ends with "reach file end"; for Lane 1 to verify on the bench).
- The reader keeps only IPv4/UDP datagrams to `udp_port` (`driver_lidar.cc` sets data, status
  and message port all to `DATA_PORT`), one InnoDataPacket per datagram, IP fragments reassembled.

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
record timestamps are unused. Not verified: a real Seyond recording (none exists in Metrolla's
repositories; the smoke tier uses `fake_seyond.py --format pcap`), and recordings in compact
(spherical) format without an angle table in the stream: the SDK fetches the table over HTTP only
from a live sensor (or takes it from a table packet in the stream), otherwise the driver converts
without it and logs "Get Generic Compact Table failed" for every compact packet
(`hv_table_file` is not part of the contract).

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
      TIME_MODE: ptp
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
```

One JSON object per run, also for a usage error; exit 0 reported/set/unchanged, 2 a dry run that
would change, 1 refused/failed/no answer, 3 unsupported, 5 a change sent and not read back.

Two channels: text commands on TCP 8002 (one connection per command; **the control session**:
every command that uses it needs `--driver-stopped`, and the tool never has two open at once)
and HTTP reads on TCP 8010 (`/command/?get_sn`, `get_model`, `get_fw_version`,
`get_udp_ports_ip`, `get_time_sync_type`; the driver's own port, not a control session). **Never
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
| `set-dest` | nothing: **always `unsupported`, exit 3, nothing sent, no connection** | a Seyond keeps no destination: the driver asks for the stream at each start (`set_udp_ports_ip`, ports only) and the sensor sends to the asker |
| `set-ptp` | `set_i_config time ptp_automotive 0`, and `time_stamping` by the model letter (`h` 1, `w` and `l` 0, another letter: left alone); read back | **L2 and peer-to-peer PTP** (the whole step is `unsupported`: they exist only as gPTP); a domain other than 0; a timescale other than the model's (`w`, `l` TAI, `h` UTC). Where `[time]` has the source keys, it also sets `ptp_en 1` and the other sources 0 |
| `set-time` | the clock source: the other sources' keys (`ptp_en`, `ntp_en`, `gps_pps_en`) to 0, then `ntp_server "B"` (quoted), then the source's key to 1; read back with `get_i_config time`; for NTP, waits up to 30 s for `get_time_sync_type` 11 (locked) and warns if not | GPS (`unsupported`: it needs a receiver); a sensor without the source keys (`unsupported`). Found on real sensors, in no vendor source: an unquoted text value is answered `Invalid command parameters.` and not taken; `get_status` `time_config` stays 0 on a Robin-W with NTP, so the keys decide |

- A field is listed in `unsupported` only when a value other than the sensor's is asked for.
- Reading (`Reader`) and writing (`Writer`) are separate code. The reader refuses any text that is
  not one of its three read commands, and a writer exists only in a run that writes with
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
