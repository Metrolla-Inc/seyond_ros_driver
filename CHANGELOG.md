# CHANGELOG 

## [Unreleased] (next tag: v1.0.4-metrolla.3)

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
