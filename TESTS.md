# TESTS.md — seyond_ros_driver suite inventory

This repo wraps the Seyond (Innovusion) lidar ROS 2 driver into the edge
images run by the openBalena fleets. The regression-gate suite here is
**pure-Python contract tests**: it parses `launch/start_with_config.py`,
`CMakeLists.txt`, and the YAML configs — it never imports ROS and never
builds the driver, so it runs anywhere with `pytest + pyyaml` in under a
second.

The suite pins the four v1.0.5-dual field bugs (fixed 2026-08-15 in commits
`4a4e5f2` / `e7f10f0`, tagged **v1.0.7-dual**, currently on branch
`feat/dualdriver`). **Those fixes are NOT on `main` yet**, so on `main` the
fix-presence tests are **strict xfail** — they will automatically flip to
required-PASS the moment `feat/dualdriver` merges (a strict xfail that
starts passing errors the run, forcing the marker's removal).

1. **Always-true launch condition** — `if os.environ.get('DUAL_LIDAR') is
   True or 1 or "1":` parses as `(x is True) or 1 or "1"` and is constant
   true, so every dual image loaded `two-config.yaml` regardless of the env
   flag ⇒ crash-loop on every dual unit (seen at plant1
   precise-doorway).
2. **two-config.yaml never CMake-installed** — the launcher asked for
   `share/seyond/two-config.yaml` but the image never shipped it (the crash
   the always-true bug exposed).
3. **Lidar-2 topic typo** — `/iv_point2` vs downstream-expected
   `/iv_points2`: lidar-2 data silently vanishes when the second unit
   attaches.
4. **`continue_live: false`** — one connection attempt, then a zombie: both
   the start-retry loop and the fatal-error reconnect in `driver_lidar.cc`
   are gated on `continue_live`.

CI: `.github/workflows/regression-gate.yml` — `unit (launch/config contract tests)`
(Python 3.12, pytest + pyyaml, shellcheck, hadolint), `regression` (goldens and past bugs),
`smoke` (builds the image from source with the SDK submodule and runs `docker/smoke/smoke.sh`)
and `manifest-lint` (YAML configs parse with required lidar keys + `package.xml` parses).

## Suite inventory

| Suite | Layer | What it tests | Run command | Runtime | Requirements |
|---|---|---|---|---|---|
| `tests/test_dual_lidar_env.py` (9 tests) | unit, ROS-free | Bug 1: source-level pin that the always-true `is True or 1` pattern (and the `environ.get(...) is True` bug class) is absent; DUAL_LIDAR truth table (unset/`"0"`/`""`/`"false"` ⇒ single config, `"1"`/`"true"` ⇒ dual) against the `_env_flag` helper lifted out of the launch file via AST; missing-two-config fallback guard (no crash-loop) | `python3 -m pytest tests/test_dual_lidar_env.py -v` | < 1 s | Python 3.12, pytest |
| `tests/test_cmake_install.py` (3 tests) | unit, ROS-free | Bug 2: `config/two-config.yaml` present in an `install(FILES … DESTINATION share/…)` block; controls: `config.yaml` and `start_with_config.py` are installed | `python3 -m pytest tests/test_cmake_install.py -v` | < 1 s | Python 3.12, pytest |
| `tests/test_two_config_topics.py` (3 tests) | unit, ROS-free | Bug 3: `two-config.yaml` exists; lidar-2 `frame_topic` is exactly `/iv_points2` (and explicitly not the `/iv_point2` typo); control: lidar-1 stays `/iv_points` | `python3 -m pytest tests/test_two_config_topics.py -v` | < 1 s | Python 3.12, pytest, pyyaml |
| `tests/test_continue_live.py` (6 tests) | unit, ROS-free | Bug 4: `continue_live: true` in `config.yaml` and `two-config.yaml`; source pin of the start-retry gate in `driver_lidar.cc`; the fatal-error reconnect is gone since the 2026-08-31 vendor sync (upstream `18c5c93`; the old assertion failed on main from then on and was wrong, not the code) and UDP data recovers in the SDK's read loop ("recover from network timeout"); shipped configs use UDP data | `python3 -m pytest tests/test_continue_live.py -v` | < 1 s | Python 3.12, pytest, pyyaml, SDK submodule |
| `tests/legacy/` (15 tests) | unit + regression | Legacy mode = the released image: `entrypoint.sh` and `entrypoint-unified.sh` are the v1.0.8-packets files plus the opt-in block only; every fleet environment/command of `cases/*.env` (customer-b-retail, yard-site, flood2, airport, plant1 x2, dual flags, metrolla-edge's reference template, the switch at 0/empty, the `RECORDING_*` variables without the switch) gives the golden recorded from the released entrypoint (exec'd argv and environment, output, the YAML `start_with_config.py` loads) | `python3 -m pytest tests/legacy -v` | < 1 s | Python, pytest |
| `tests/unit/` (environment contract, vendor contract, synthetic sensor) | unit | `docker/seyond_env.py`: every accepted value and refusal, `run`/`check`/`selfcheck`; every rendered key is read by `yaml_tools.hpp` with that type, defaults equal the vendor `config.yaml` except the relative topics, node name/paths/Dockerfile layout; `fake_seyond.py` packets against the SDK's packed structs and CRC32C | `python3 -m pytest tests/unit -v` | < 1 s | Python, pytest, pyyaml, SDK submodule |
| `tests/unit/test_hv_table.py` | unit | The angle table: `check_hv_table`'s rules (every refusal: short, magic, size field, type, too small for its model, too big, CRC32C; every table type of its size passes; the same function and constants in `sensor_tool.py`); the scan's typing of the packets to `DATA_PORT` (xyz, sphere, compact sphere, messages only, other ports, later fragments); `RECORDING_METADATA` in the contract (path rules, missing, directory, link out, unreadable, without `RECORDING_FILE`, empty; compact without a table refused; a table of another model refused; rendered as `hv_table_file`; `check --json`'s `data_type`, `packet_types`, `hv_table`; `run` never starts compact data without its table); `sensor-tool get-hv-table` against the fake (saved atomically 0644, HTTP only, no table = no-answer, a bad reply fails and keeps the old file, argument checks before anything is asked, the reader's allowed names). `test_vendor_contract.py` pins `hv_table_file` read raw by the constructor, the converter reading the table at payload + 10, the packet classes and table sizes against the SDK header and `CHECK_` macros, the pcap-mode skip and the 10 s rate limit of the table failure, `inno_lidar_set_anglehv_table` after open, and the stamp re-anchor `max(host, last + 1 ms)` | `python3 -m pytest tests/unit/test_hv_table.py -v` | ~1 s | Python, pytest, pyyaml, SDK submodule |
| `tests/unit/test_ranges.py` | unit | `MIN_RANGE` / `MAX_RANGE` (v1.0.4-metrolla.4): unset renders as before (0.1, 2000.0, no header line); accepted values and their exact YAML text (a plain decimal float, never an exponent); every refusal (`nan`, `inf`, exponents, signs, units, too many decimals, too large, negative, empty, `MIN_RANGE` >= `MAX_RANGE` against the other's value or default); live and recording alike; `check --json` (`min_range`, `max_range`, `sources`); the strict prefixes `MIN_`/`MAX_` and "did you mean"; the driver reads both as doubles and drops points outside them | `python3 -m pytest tests/unit/test_ranges.py -v` | < 1 s | Python, pytest, pyyaml |
| `tests/unit/test_legacy_parity.py` | unit | A recording replays as live does: each contract default the 2.3.3 parity inventory calls "image-baked, equal today" (`reflectance_mode`, `multiple_return`, `coordinate_mode`, `aggregate_num`, `enable_falcon_ring`, `packet_mode`, `continue_live`, `log_level`) equals the legacy `config.yaml` and both `two-config.yaml` lidars, with the same type, in a live and a recording render; the range defaults are `config.yaml`'s | `python3 -m pytest tests/unit/test_legacy_parity.py -v` | < 1 s | Python, pytest, pyyaml |
| `tests/unit/test_recording_state.py` | unit | The driver's playback-state writer (`src/driver/recording_state.hpp`), compiled with g++ (`-std=c++17 -Wall -Wextra -Werror`, no ROS, no SDK) and driven by `tests/unit/cpp/recording_state_test.cc` with explicit clock values (no sleep): the Hesai keys (`state`, `loops_done`, `started_at`, `ended_at`), nothing written before a loop, a rewind counted (not a step back under 1 ms), at most one write a second, a single play ends with `loops_done` 1, "ended" once and never changed, no file without a path, atomic and 0644, an unwritable directory reported once; and as text: the SDK's `READ_FILE_END` after the last play and its message callback, the driver's calls only for a pcap source, the YAML key | `python3 -m pytest tests/unit/test_recording_state.py -v` | ~1 s | Python, pytest, g++, SDK submodule |
| `tests/unit/test_recording.py` | unit | Recording playback (`RECORDING_FILE`, `RECORDING_FORMAT`, `RECORDING_LOOP`, `RECORDING_STAMPS`, `RECORDING_STATE_FILE`; `RECORDING_METADATA` in `test_hv_table.py`): the state file's rule pinned to the Hesai image's, its path rules, refused without a recording or empty, rendered only when set, the atomic write and a failed one, `run` writing the first state and `METROLLA_RECORDING_STARTED_AT`, `run` refusing an unwritable state directory, `check` writing nothing; every accepted value and refusal and their combinations, `SENSOR_IP` optional only with a recording, the render (`pcap_file`, `file_rewind`, same topic/frame/namespace as live), `check --json`'s `recording`, `run` never starting the driver on a bad file; the start-up check against pcaps built in the test (µs/ns little-endian read; big-endian, pcapng, modified, unknown magic, short header, link types, VLAN, Linux cooked, fragments, records over 65536 bytes, packets cut short, wrong port with the ports named, the 64 MiB bound, links, directories, unreadable files). `test_vendor_contract.py` pins the SDK and driver lines it relies on (pcap before live, no `LidarClientCommunication` for a pcap source, the reader's header/record/port handling, 1.0x pacing by packet time, rewind) | `python3 -m pytest tests/unit/test_recording.py -v` | ~3 s | Python, pytest, pyyaml, SDK submodule |
| `tests/unit/test_time_source.py` | unit | The clouds' time source (`TIME_MODE` -> `time_source`, v1.0.4-metrolla.6) and the sensor's PTP lines: `src/driver/time_source.hpp` compiled with g++ (`-std=c++17 -Wall -Wextra -Werror`, no ROS, no SDK) and driven by `tests/unit/cpp/time_source_test.cc` with explicit clock values (no sleep): "synced" for all 16 `InnoTimeSyncType` values at a 2026 and a 1970 time (only 4, 7, 11 after 2000-01-01), `auto` on an unsynced (host clock) and a synced sensor (exactly the sensor's time), the switch both ways never going back (last + 1 ms), `host` and `sensor` never switching, the parser; the repeat limiter over 150 s of the real E1X's one-a-second "Waiting for ptp4l..." (3 logged: 0 s, 60 s with 59 held back, 120 s), another kind at once, the kinds cap; the line kind of the E1X's real lines (sensor time and numbers folded); as text: the SDK's header field and enum values (and the dissector's mask), every frame start recording the host time and sync type, only a live source using it, the default `auto` in the YAML reader, the ROS parameter path and the struct, the per-direction change log, the message callback limiting only remote `[FROM_PTP4L]` warnings; the contract's `TIME_MODE` mapping and refusals | `python3 -m pytest tests/unit/test_time_source.py -v` | ~1 s | Python, pytest, pyyaml, g++, SDK submodule |
| `tests/unit/test_sensor_tool.py` (109 tests) | unit | `docker/sensor_tool.py` (AGENTS.md, "sensor-tool") against `fake_seyond_sensor.py`, a fake of the sensor's two channels on 127.0.61.x: each rule of the interface (a read cannot send a write; every write, and every read on TCP 8002, needs `--driver-stopped`; read first, change only what differs, read back, idempotent; never two control connections; what cannot be set is `unsupported`), every outcome of every command (`set-time`: host, NTP with the quoted server and the lock, PTP, the refused server, the argument checks; `set-dest`: only the destination lines of PCS_ENV change, idempotent, a restart alone when the file is already right, a file not kept, damaged, unreadable or without a reply, a sensor that comes back wrong gets its file back, one still answering before it goes down is not judged, one that stays away, no file commands, a file not understood; `set_network` in both forms, taken at once, at a restart, never, or with the sensor gone; another sensor at the new address), the answer checked as metrolla-hostd checks it, the shared interface text by its hash, and the SDK lines and vendor-binary strings the tool cites. Loopback sockets and waits of 0.05 s: the one exception to "no network, no sleep" below | `python3 -m pytest tests/unit/test_sensor_tool.py -v` | ~18 s | Python, pytest, SDK submodule |
| `tests/unit/test_smoke_node.py` | unit | Graph observer accepts only the exact node name, waits for delayed discovery, bounds missing/wrong-node failures and reports the last graph; graph errors propagate | `python3 -m pytest tests/unit/test_smoke_node.py -v` | < 1 s | Python, pytest; mocked ROS and clock |
| `tests/unit/test_no_name_list.py` (repository) | unit | No customer-name list is tracked (`.ci/name-denylist.txt`, `.ci/name-allowlist.txt`, any `*denylist*` file) and `.dockerignore` keeps `.ci/` out of the images. Customer-name checks run on the maintainers' machines before a push; no list is kept in this repository. | `python3 -m pytest tests/unit/test_no_name_list.py -v` | < 1 s | Python, git |
| `tests/regression/` (goldens + past bugs) | regression | `check` output and refusal messages for `cases/*.env` against `golden/*.golden` (`REGEN=1` to regenerate), recording cases reading `recordings/` (fake_seyond output, pinned by a unit test) as `/var/lib/metrolla/recordings/`; since v1.0.4-metrolla.4 also `robin-w-ranges`, `recording-parity-state-file` (the 2.3.3 host's recording render), `refused-ranges`, `refused-ranges-order`, `refused-recording-state-file`, `refused-recording-state-file-live`; since v1.0.4-metrolla.6 `robin-w-host-time` (was `refused-host-time`: `TIME_MODE=host` is now accepted), `robin-e1x-sensor-time`, and every live render's `time_source` key; past bugs in contract mode: continue_live/UDP for every accepted environment and recording, DUAL_LIDAR true refused, the node gets the written file, images without the contract refuse the switch, legacy mode ignores `RECORDING_*`, `MIN_RANGE`, `MAX_RANGE` and `RECORDING_STATE_FILE`, the driver never starts on a recording the SDK cannot read, a recording renders live's ranges (bug 6) | `python3 -m pytest tests/regression -v` | < 1 s | Python, pytest, pyyaml |
| `docker/smoke/smoke.sh IMAGE [OLD_IMAGE]` | smoke | Builds on the image: image facts; legacy fleet environments in the image (and against `seyond_drivers:v1.0.8-packets` when the run can pull it); contract `check`/refusals equal the goldens; a contract run as uid 97000, read-only root, tmpfs `/tmp`, cap-drop ALL with no sensor (keeps retrying, in the ROS graph, clean SIGTERM); recording playback through the contract: a synthetic Robin-W pcap (`fake_seyond.py --format pcap`) at `/var/lib/metrolla/recordings`, `RECORDING_FILE` without `SENSOR_IP`, `--network none`: 3 PointCloud2 on `/west/iv_points`, every point 10 m, stamps on the synthetic frames, no socket on 8010/8002, clean SIGTERM; the playback state file in a writable `/run/metrolla/recording-state` (looping: "playing" with `loops_done` >= 1; `RECORDING_LOOP=0`: "playing" with 0 at the start, then "ended" with 1, `started_at`/`ended_at`, the container still running with no restart 10 s later, the driver's "recording ended" line, no temporary file, clean SIGTERM); a pcapng recording refused with exit 1; synthetic Robin-W compact data with its angle table (`fake_seyond.py --data compact --hv-table`, `RECORDING_METADATA`): 30 PointCloud2, every point 10 m +-0.1 (the SDK's own position corrections) within the table's 55 x 12.5 degrees, `hv_table_file` rendered, no "Compact Table failed" line; the same data without the table refused with one line; `sensor-tool` run from the image with the host's options (a usage error, and `set-dest`: one JSON object each, nothing contacted) | CI job `smoke` | ~30-60 min cold | Docker |

The no-sensor graph check uses `check_node.py` with one persistent DDS participant, polling for
exactly `/east/seyond` for up to 60 s. On timeout it reports the last observed nodes and fails.
A 65 s process limit (with a 5 s kill grace) also bounds a stuck observer. The initial 15 s
wait still checks driver liveness; it cannot warm up discovery for a newly created observer.

No Seyond recording exists in Metrolla's repos, so the packets are synthetic, written from the
SDK's packet definitions. On 2026-11-21 they were also checked locally (not in CI): every packet
passed the SDK's `InnoDataPacketUtils::check_data_packet`, and `seyond_node` built with colcon in a
conda RoboStack Jazzy environment (not Ubuntu's packages, not the image) replayed them from a
contract-rendered config: 2,000 points per cloud at 10.000 m on `/west/iv_points`, frame
`seyond_west`. Since recording playback (v1.0.4-metrolla.3) the smoke tier writes the same packets as
a classic pcap (`fake_seyond.py --format pcap`, Ethernet/IPv4/UDP to 8010) and replays them through
the contract (`RECORDING_FILE`, no `SENSOR_IP`, `--network none`, the observer in the driver's
network namespace); it also checks that no socket is open on 8010 or 8002 and that a pcapng is
refused with exit 1. Compact data (v1.0.4-metrolla.3, angle table): `fake_seyond.py --data compact`
writes Robin-W compact packets (type 13) and `--hv-table` the angle table they need (type 100,
50,512 bytes, its header byte for byte a real Robin-W's). On 2 Dec 2026 both were checked locally
(not in CI) with the SDK's own code (a small C++ program built from the SDK sources): every packet
passed `check_data_packet`, the table its CRC, and `inno_lidar_convert_to_xyz_pointcloud2` gave
2,000 points per frame at 9.93-9.98 m within -54.8..54.8 x -12.9..12.5 degrees. The same program
converted a real Robin-W lab capture's unfragmented compact packets with that sensor's own table
(points 0.1-3.6 m, -59.6..59.7 degrees across, -64..7 up), and seyond_env's start-up check detects
that capture as compact and passes its table; neither file is in the repository. No real Seyond
pcap is replayed by any tier: that is for Lane 4 on bench3 with a lab capture and table. Not exercised: a real sensor, the live TCP/UDP session with a sensor (so the live time source runs in no tier: its logic is unit-tested in `time_source.hpp`, its wiring read as text, and the smoke job builds it), PTP time,
the -hb and -unified images (built by their workflows only), arm64 (built, never run).

Run everything CI runs, locally:

```bash
python3 -m pytest tests/ -v -ra
```

History: before `feat/dualdriver` merged, **5 passed, 2 skipped, 12 xfailed**; after (main
since 2026-08-31) 19 tests, of which `test_fatal_error_reconnect_gated_on_continue_live` failed
until C9 replaced it. Expected with C9 (`feat/driver-contract`): **159 passed** (no skip, no
xfail), `tests/regression` and `tests/legacy` included. With sensor-tool (`feat/sensor-tool`):
**222 passed**. With recording playback (`feat/recording-playback`): **374 passed** (with `RECORDING_STAMPS`); **443 passed** with the angle table (`RECORDING_METADATA`, `get-hv-table`). With recording parity and the state file (`feat/recording-parity`, v1.0.4-metrolla.4): **589 passed** (unit job 450 + 79 sensor-tool; regression job 75, `tests/legacy` counted in both) (`tests/unit/test_recording_state.py` needs g++, as the CI runner has). With the time source and the PTP line limit (`fix/time-mode-auto-ptp-log`, v1.0.4-metrolla.6): **627 passed** (unit job 487 + 79 sensor-tool; regression job 76, `tests/legacy` counted in both; `tests/unit/test_time_source.py` needs g++ too). With set-dest (`feat/a-93-seyond-set-dest`): **657 passed** (109 of them sensor-tool). sensor-tool's set-dest has never been run against a real sensor; its fake's `sources` keys,
quoted `ntp_server`, `get_time_sync_type` and the `network_reply="seyond"` replies are as a Robin-W
and a Falcon K answered by hand on 2 Dec 2026, and the other `get_network` forms are choices of the
test.

## Outcome semantics

| Outcome | Meaning | Effect |
|---|---|---|
| **PASS** | All assertions held. | Gate open. |
| **FAIL** | An assertion did not hold — a real regression (e.g. the always-true bug class reappearing, the topic typo coming back, `continue_live` flipped off). | **Blocks release.** The failure message names the field incident the assertion guards. |
| **SKIP** | A declared precondition was not met, with an explicit reason (here: `two-config.yaml` absent pre-v1.0.7-dual). | Always reported, **never silent**. |
| **ABORT** | Could-not-verify: the environment failed (interpreter, checkout, pip install) before assertions ran. | **Blocks like FAIL**, but is an *environment* failure — fix the environment, do not "fix" the code. |

Strict-xfail note: xfails in this suite are **conditional and strict** — the
condition is computed from the tree itself (fix present or not), so an
XFAIL here always means "known-missing fix, tracked to v1.0.7-dual", never
"mystery failure we silenced". The FAIL/ABORT split exists because of the
standing verify-don't-guess rule: a suite that could not run is unverified,
and unverified must never be reported as healthy.

## Where these tests run, and where the results go

**Stored** in this repo, beside the code they test — `tests/`. There is no central test tree: packages that are vendored into the `datablade` monorepo carry their tests with them, and the standalone repo stays the source of truth.

**Run** in these environments:

| Environment | What runs | When |
|---|---|---|
| Developer machine | Any suite in the inventory above | On demand — commands in this file and in `AGENTS.md` |
| CI — GitHub `ubuntu-latest` hosted runner | `unit (launch/config contract tests)`, `manifest-lint` | Every push and pull request to `main` and `feat/**` |

**Results** are stored by GitHub Actions — there is no separate test-results database:

| Output | Where | Retention |
|---|---|---|
| Full logs, per-test output, job timings | The Actions run page for this repo | 90 days (org default) |
| Job summaries | `$GITHUB_STEP_SUMMARY` on the run page | With the run |
| Test code and this inventory | This repo, in git | Permanent |

Results expire with the log retention and nothing aggregates history yet — flake rate, duration drift, or how long an xfail has been open. That is Phase 6 of the program, not built yet.

Org-wide map of every gated repo and environment: [`infra/REGRESSION-GATES.md`](https://github.com/Metrolla-Inc/infra/blob/master/REGRESSION-GATES.md).

## Adding a test

1. Put the file in `tests/`, named `test_*.py`.
2. Assert a value — never "it did not raise". If the behaviour you are pinning
   is a silent fallback, assert the fallback counter directly.
3. Add a row to the inventory above: what it asserts, its outcome rules, its
   runtime dependencies. **`manifest-lint` fails the build if you skip this.**
4. Run it: `python3 -m pytest tests/ -q`

Rules that apply to every test here:

- **No wall-clock or absolute monotonic timestamps** — `time.monotonic()` is
  seconds since boot, so a literal that works locally fails on a fresh runner.
  Always compute relative to a value captured inside the test.
- **No `sleep`, no network, no DDS, no database** in a unit test. Anything that
  needs those belongs in the replay smoke.
- **No dependence on ambient state** (a sourced workspace, a running node, a
  leftover file, another test). Tests must pass in any order.
- **Never `except: pass`** — swallowing the failure is how the original bug
  survived.
- **Frame-counted thresholds are rate-dependent**: a window in frames halves at
  10 Hz versus 5 Hz. Parametrise by rate.
- **A pass with zero rows processed is a failure** — assert the count.
- **Verify the test fails** when you break the behaviour deliberately, once,
  before opening the PR.

Pinning a bug you are not fixing yet — use a **strict xfail**, never a skip or a
deletion: `@pytest.mark.xfail(strict=True, reason="…")`. It reports every run and **turns red when the bug is fixed**,
which forces the test to be promoted. Record the reason in the inventory.

Changing a topic, message type or QoS? Update this repo's declaration under
`infra/contracts/decls/` in the same PR — the chain check validates it.

Full guidelines: [`infra/REGRESSION-GATES.md` §6](https://github.com/Metrolla-Inc/infra/blob/master/REGRESSION-GATES.md#6-writing-a-new-test--guidelines).
