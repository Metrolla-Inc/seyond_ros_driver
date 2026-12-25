# CHANGELOG 

## [Unreleased] (next tag: v1.0.4-metrolla.6)

2.3.3 sensor certification findings on a real Robin E1X without a PTP grandmaster: every cloud was
stamped 1970 + the sensor's uptime, the contract refused `TIME_MODE=host`, and the driver relayed the
sensor's own ptp4l lines 1.4 times a second (895 of 1,210 driver lines in 635 s).

### Added
- **`sensor-tool set-dest` changes a Seyond's destination** (it was always `unsupported`): it reads the
  sensor's file PCS_ENV, changes `UDP_IP` and the three `UDP_PORT_*` and nothing else, sends it, reads it
  back, restarts the sensor and verifies; a sensor that comes back saying something else gets the file it
  had. **`metrolla-hostd`'s `sensor.program` runs set-dest for every Seyond**: with this image it writes the
  file and restarts a sensor whose destination is not the unit's address and data port (also a multicast
  one, `eth0`, or a commented-out `UDP_IP`), where it was told `unsupported` before. A sensor that does not
  know the file commands is still `unsupported`. Proved by `tests/unit/test_sensor_tool.py` against a fake;
  the bytes sent equal those of the maker's own `innovusion_lidar_util`, run against the same fake. Not
  proven: a real sensor.

### Changed
- **`TIME_MODE` auto, the new default** (contract mode; the driver key `time_source`, also when a
  vendor-format file or `start.py` leaves it out). Clouds of a live sensor carry the sensor's clock
  (the packets' `ts_start_us`, as before) while the sensor is synced, and this host's clock at the
  frame's first packet otherwise. "Synced" is read from every data packet's
  `InnoCommonHeader.timestamp_sync_type` (the SDK's `enum InnoTimeSyncType`): `GPS_LOCKED` (4),
  `PTP_LOCKED` (7) or `NTP_LOCKED` (11), with a time after 2000-01-01. Seen on real sensors: the
  unsynced E1X sent 14 (`PTP_LOST`) and a 1970 time, a Robin-W on NTP sent 11 with the right UTC time.
  When the source changes the stamp is at least the last one + 1 ms (never back in time), and the
  driver logs one line naming the source and the sensor's sync state (per direction at most one a
  minute, with the number held back). A synced sensor's stamps are exactly as before.
- Legacy mode (the fleets' bind-mounted `config.yaml`, `start.py` parameters): the entrypoint and the
  rendered files are unchanged (`tests/legacy`), but the driver's default is `auto` there too: an
  unsynced sensor's clouds now carry this host's clock instead of 1970; a synced sensor's are as before.
  Set `time_source: sensor` in such a file to keep the old stamps.
- `TIME_MODE=host` is accepted: always this host's clock at the frame's first packet. `sensor` keeps
  the vendor behaviour (always the sensor's clock, 1970 when unsynced); `gps`, `ptp` and `ntp` are
  still accepted and mean `sensor`, as before. Anything else is refused with the accepted list.
- A recording is not affected: it keeps its recorded time and `RECORDING_STAMPS` decides as before
  (`time_source` is rendered for a live sensor only; the header says TIME_MODE is not used).
  Packet mode (`packet_mode: true`), the IMU and the points' own `timestamp` keep the sensor's time.
- Goldens: every live render gains `time_source` (`auto`, or `sensor` where the case sets `ptp`/`gps`)
  and a new TIME_MODE header line; recording renders only the header line. `refused-host-time` is now
  `robin-w-host-time` (accepted, `time_source: "host"`); new `robin-e1x-sensor-time`.

### Fixed
- **The sensor's relayed PTP lines are rate-limited**: a remote warning tagged `[FROM_PTP4L]`
  ("Waiting for ptp4l...", "selected local clock ... as best master") is logged the first time, then
  at most once a minute per kind (the text after the tag, digits folded), with the number held back.
  Every other sensor message is logged as before.

Proved by `tests/unit/test_time_source.py` (`time_source.hpp` compiled with g++ and driven with
explicit clock values: the synced rule for all 16 sync types, the stamps of each mode, the switch in
both directions, the limiter over 150 s of the E1X's lines, the line kinds; the driver's wiring and
the SDK field read as text; the contract's mapping), the updated `tests/unit/test_env.py`,
`test_recording.py`, `test_recording_state.py`, `test_vendor_contract.py`, and the regression goldens.
Not proven: a real sensor (no sensor access); the live path is not in the smoke tier (it has no fake
live sensor), so the driver change is built by the smoke job and covered by the unit tier only.

## v1.0.4-metrolla.5

### Fixed
- **sensor-tool on a real Robin E1X** (2.3.3 sensor certification, firmware robine-lite-release-1027): `probe` and `get-net` give the MAC address (REST port 8088 `GET /get-lidar-info`, `mfginfo.MAC`; still `null` on a sensor without that port); a multicast destination is reported `persistent: true` (the sensor keeps it in its PCS_ENV file; the driver's `set_udp_ports_ip` answers 200 and changes nothing there); `set-dest` says where a kept destination lives. Tests on the sensor's own answers: `tests/unit/test_sensor_tool_real.py`, fixtures in `tests/fixtures/sensor_tool/`. Writes unchanged.

## v1.0.4-metrolla.4

Recording parity for the 2.3.3 pcap release (a recording replays exactly as live does) and the
playback state file. Each line names the tests that prove it.

### Added
- Contract mode: `MIN_RANGE` and `MAX_RANGE` (metres, live and recording alike) render the driver's
  `min_range` / `max_range`. Accepted: a decimal number >= 0 with at most three decimals, at most
  999999.999, and `MIN_RANGE` < `MAX_RANGE` (against the other's default when one is unset); `nan`,
  `inf`, exponents, signs, units, negative values and empty values are refused with one line each.
  Unset, the render is unchanged (0.1 and 2000.0, the vendor `config.yaml` values; no new header line).
  `check --json` reports `min_range`, `max_range` and their `sources`; both are in the accepted list,
  and `MIN_`/`MAX_` join the strict "did you mean" prefixes (`MIN_DISTANCE` -> `MIN_RANGE`,
  `MAX_DISTANCE` -> `MAX_RANGE`). Legacy mode ignores them. Proved by `tests/unit/test_ranges.py`
  (every value, refusal, the render, `check --json`, the prefixes), `tests/regression/test_goldens.py`
  (`robin-w-ranges`, `recording-parity-state-file`, `refused-ranges`, `refused-ranges-order`; every
  earlier render golden unchanged) and `tests/regression/test_past_bugs.py::test_bug6_a_recording_renders_live_ranges`
  and `::test_bug4_legacy_mode_ignores_recording_variables`.
- Contract mode: `RECORDING_STATE_FILE`, the Hesai image's rule: the absolute path of a `.json`
  file directly under `/run/metrolla/recording-state/` (a writable directory the host mounts), refused
  without `RECORDING_FILE`. `run` writes the first state (`{"state": "playing", "loops_done": 0,
  "started_at": ...}`) atomically before the driver starts, and refuses to start when it cannot. The
  driver then writes `"playing"` with `loops_done` after each loop (at most once a second) and,
  after the last play of `RECORDING_LOOP=0`, `"ended"` with `loops_done` 1 and `ended_at`; the
  node stays up publishing nothing. Rendered as the Metrolla key `recording_state_file` (only when
  set); `check --json` reports `recording.state_file`. Proved by `tests/unit/test_recording.py`
  (`test_state_file_*`, `test_write_state_*`, `test_run_writes_the_first_state_and_tells_the_driver`,
  `test_run_refuses_an_unwritable_state_directory`, `test_check_writes_no_state`),
  `tests/unit/test_recording_state.py` (the C++ writer compiled and driven: keys, loop count, rate
  limit, a single play, "ended" once, atomic 0644, an unwritable directory), the goldens
  `recording-parity-state-file`, `refused-recording-state-file` and
  `refused-recording-state-file-live`, and the smoke tier (below).
- Driver (`src/driver/recording_state.hpp`, new; `driver_lidar.cc`, `driver_lidar.h`,
  `yaml_tools.hpp`): the end of the last play is the SDK's `INNO_MESSAGE_CODE_READ_FILE_END` message
  (`stage_client_read.cpp`, after `PcapInput::read_data` returns -3), a loop is a cloud whose recorded
  start time goes back. Only a pcap source uses it. Proved by
  `tests/unit/test_recording_state.py::test_the_sdk_signals_the_end_of_the_last_play_with_read_file_end`
  and `::test_the_driver_calls_it_only_for_a_pcap_source`, and
  `tests/unit/test_vendor_contract.py::test_recording_render_keys_are_read_with_their_types`.
- A test pinning the contract defaults the parity inventory marks "image-baked, equal today"
  (`reflectance_mode`, `multiple_return`, `coordinate_mode`, `aggregate_num`, `enable_falcon_ring`,
  `packet_mode`, `continue_live`, `log_level`) to the legacy `config.yaml` and `two-config.yaml`, in a
  live and a recording render: `tests/unit/test_legacy_parity.py`. All equal; nothing changed.
- Smoke tier (`docker/smoke/smoke.sh`, section 5): the looping replay writes a state file ("playing",
  `loops_done` >= 1 after 150 clouds of a 100-frame file); a new `RECORDING_LOOP=0` run checks
  "playing" (0 loops) at the start, "ended" with one play, `started_at` and `ended_at`, the container
  still running (no restart) 10 s later, the driver's "recording ended" line, no temporary file
  left, and a clean SIGTERM. Not run before the pull request (no Docker on the build machine): CI's `smoke` job.

### Changed
- CI: the amd64-only tag publish jobs (`build-and-push-deb`, `build-and-push-unified`) and both
  `r2-sync` jobs run on `vars.METROLLA_RUNNER_RELEASE` (the NAS release runners), falling back to hosted
  `ubuntu-24.04` when it is unset. The multi-arch `build-and-push` (arm64 under QEMU) is hard-coded to
  hosted, so no runner variable can move QEMU onto the NAS. Pull-request builds stay hosted. The R2
  sidecar gets a per-run name and a free local port and is removed by an `always()` step;
  `free-disk-space` in the variable-driven publish jobs runs on hosted runners only. Proved by
  `.github/workflows/docker-build-push.yml`, `docker-deb-build-push.yml` and
  `docker-unified-build-push.yml` (actionlint clean); the publish path first runs at the
  `v1.0.4-metrolla.4` tag.
- The "is not a variable this image knows" refusals list `MIN_RANGE`, `MAX_RANGE` and
  `RECORDING_STATE_FILE` among the accepted names: the goldens `refused-typos-and-legacy-names` and
  `refused-recording-values` changed in that list only (`tests/regression/test_goldens.py`).

## [v1.0.4-metrolla.3] (2026-12-03)

### Added
- Contract mode: recording playback from a classic pcap file. `RECORDING_FILE` (a file under
  `/var/lib/metrolla/recordings/`), `RECORDING_FORMAT=pcap` (required with it; `pcapng` refused by
  name: convert with `editcap -F pcap`), `RECORDING_LOOP=1|0` (default 1, loop) render
  `pcap_file` and `file_rewind` (`RECORDING_METADATA`: the angle table, below). `SENSOR_IP` is
  optional then and no sensor is contacted (the SDK opens no HTTP, TCP or UDP socket for a pcap
  source). The file is checked before the driver starts: pcapng, big-endian and modified pcap,
  link types other than Ethernet and Linux cooked, records over 65536 bytes, packets cut short,
  and a file with no IPv4/UDP packet to `DATA_PORT` in its first 64 MiB (the ports it holds are
  named) are refused with one line naming `RECORDING_FILE`. `check --json` reports `recording`.
  `RECORDING_` joins the strict "did you mean" prefixes. Legacy mode is unchanged.
- Contract mode: `RECORDING_STAMPS=now|recorded` (default `now`, refused without `RECORDING_FILE`).
  `now` stamps each cloud with the host clock keeping the recorded spacing, re-anchored at each loop
  so stamps never go back; `recorded` keeps the packets' own time. Driver (ROS 2 adapter): the
  Metrolla config key `stamp_host_time` (default false; absent from vendor files), rendered only in
  recording mode.
- `docker/smoke/fake_seyond.py --format pcap|pcapng --port P`; the smoke tier replays the synthetic
  Robin-W as a pcap through the contract with `--network none`, checks host-time stamps across a
  loop (150 clouds of a 100-frame file) and the recorded stamps with `RECORDING_STAMPS=recorded`.
- Contract mode: `RECORDING_METADATA` = the sensor's angle table (it was refused): a file under
  `/var/lib/metrolla/recordings/` with `RECORDING_FILE`'s path rules, rendered as `hv_table_file`,
  refused without `RECORDING_FILE`. It is checked at start (magic 0x176A, packet size equal to the
  file's, angle-table type 100/101/103/104/105, at least that model's table size, at most 2,000,000
  bytes, CRC32C). The start-up scan types the data packets to `DATA_PORT`: a recording of compact
  (sphere) data, which every real Robin-W sends, is refused without the table ("...needs the
  sensor's angle table: RECORDING_METADATA=<file saved with sensor-tool get-hv-table>"), and a table
  of another model than the data is refused; xyz and plain sphere recordings need none.
  `check --json` reports `recording.data_type`, `packet_types` and `hv_table`.
- sensor-tool `get-hv-table --ip A --out FILE [--model M]` (Seyond only, not interface version 1):
  one HTTP GET of `/command/?get_anglehv_table` on TCP 8010, the reply checked as above and written
  atomically (0644); one JSON object (`ok`, `bytes`, `sha256`, `model`, `fw`, `table`). No
  `--driver-stopped` needed.
- `fake_seyond.py --data compact --hv-table FILE`: Robin-W compact packets (type 13) and their angle
  table; the smoke tier replays them with `RECORDING_METADATA` under `--network none`.

### Fixed
- Driver: compact data without an angle table in pcap or file playback logged "Get Generic Compact
  Table failed" for every packet (~1,900 lines/s on a real Robin-W capture). A file source no longer
  asks for the table (it cannot answer); the error is logged once, then at most once per 10 s with
  a count. A table read from `hv_table_file` is also handed to the SDK in pcap mode, so its deliver
  stage stops allocating 2 MB per compact packet to ask for one.
- Driver (ROS 2 adapter, `stamp_host_time`): at a re-anchor (a loop) the stamp is now
  max(host clock, last stamp + 1 ms): a real recording's loop gave one stamp 0.7 ms back.
- The recording render's header said the clouds carry the recorded time also with
  `RECORDING_STAMPS=now`; it now says which.

## [v1.0.4-metrolla.2] (2026-12-02)

### Added
- sensor-tool `set-time --source host|ntp|ptp [--ntp-server B]` (Seyond only): sets the clock
  source by the `[time]` keys `ptp_en`, `ntp_en`, `gps_pps_en` and the quoted `ntp_server`, reads
  it back, and for NTP waits for the lock (`get_time_sync_type` 11).
- `get-net` reports the clock source (`time`) and warns when it is the host: that source loses the
  sensor's time at every restart.

### Changed
- `set-ptp` also makes PTP the clock source on a sensor whose `[time]` has the source keys.

## [v1.0.0] (2025-02-19)

### Added
- Initial release.


## [v1.0.1] (2025-03-31)

### Added
- Support ROS2-Iron.

### Changed
- Updated package.xml.
- Changed the data type of intensity: from uint16_t to float.
- Update the build script, added some message displays.
- Used static linking for seyond_sdk.
- Updated log message to display the code location.

### Fixed
- Fixed the issue of the bloom-generate build.
- Fixed the submodule link error.


## [v1.0.2] (2025-08-13)

### Changed
- Updated the submodule seyond_sdk to v3.103.1.
- Deleted the unused cmake config.
- Added the submodule instructions to the README.md.

### Fixed
- Fixed replay_rosbag parameter error.
- Fixed the packet loss rate display error.
- Fixed launch file comment error.


## [v1.0.3] (2026-03-09)

### Added
- Support falcon ring_id calculation.
- Support IMU message publishing.

### Changed
- Use first packet timestamp as the frame timestamp.
- Updated Copyright info in source files.
- Updated the submodule seyond_sdk to v3.103.4.
- Synced the LICENSE file with seyond_sdk.

### Fixed
- Updated the package dependencies.

- Fixed documentation errors.


## [v1.0.4pre] (2026-06-19)

### Added
- Support inno_pc file replay.
- Added async publish thread to decouple pointcloud publishing from data callback.
- Added fusion_time_window and fusion_buffer_size config for multi-lidar fusion.
- Added coordinate transform support for IMU data.

### Changed
- Rewrote multi-lidar fusion with custom time-window sync, removed message_filters dependency.
- Removed name_value_pairs parameter.
- Changed min_range default from 0.4 to 0.1.
- Added default values for LidarConfig and CommonConfig structs.
- Removed fatal error auto-reconnect logic.

### Fixed
- Fixed ros2_driver_adapter.hpp frame_count_ and packets_width_ not initialized error.
- Fixed deb packaging products for Humble and later versions.
- Fixed ret double assignment in lidar_live_process.
- Fixed YAML loader not returning error on exceptions.
- Added pcap file path and lidar_ip length validation.

## [v1.0.8-dual] (unreleased)

### Changed
- Updated the submodule seyond_sdk from v3.103.4 to release-3.103.13.
- Synced the fork with upstream Seyond-Inc/seyond_ros_driver main (4 commits),
  bringing v1.0.4pre. The significant item for the Customer B deliver-stage drops is
  "Added async publish thread to decouple pointcloud publishing from data callback" --
  the blocking data-callback publish is the mechanism behind the measured 465-725 ms
  stalls that overflow the SDK deliver queue.

### Fixed (from upstream seyond_sdk 3.103.4 -> 3.103.13)
- Memory corruption in `InnoLidarClient`: `inputParam_` was left uncopied on the
  client-param path; UDP port/IP negotiation reworked with a retry round and
  explicit validation (`get_set_udp_ports_ip`) instead of the old inline item list.
- `stage_client_deliver`: new `disable_do_crc` config key, allowing the per-packet
  CRC to be skipped in the deliver stage.
- `stage_client_read.cpp` substantially reworked (-81 lines) on the read path.
- `robin_nps_adjustment.h` updated (Robin-family NPS adjustment).
- UDP listener now logs the kernel's effective SO_RCVBUF at bind time
  (observability only - it reports the buffer, it does not enlarge it).
- `resource_stats` accounting updated.

### Added (upstream, not used by this fleet)
- Support for hd1-w and E2; HB fault table; HD IMU recording in get_pcd.

## [unreleased] sensor-tool

### Added
- `sensor-tool` in the main image (`/usr/local/bin/sensor-tool`, from `docker/sensor_tool.py`):
  reads and sets the sensor's own settings for metrolla-edge's `sensor.program`, interface
  version 1 (`probe`, `get-net`, `set-net`, `set-dest`, `set-ptp`; one JSON object per run).
  `set-net` sends `set_network` (known only from the vendor's closed tool), `set-ptp` sets
  `[time] ptp_automotive 0` and `time_stamping` by model, `set-dest` is always `unsupported`
  (a Seyond keeps no destination), L2 and peer-to-peer PTP are `unsupported`. Tested against a
  fake sensor only. The driver and both entrypoints are unchanged.
