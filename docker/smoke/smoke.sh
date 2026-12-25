#!/usr/bin/env bash
# Smoke tier of the Seyond driver image (TESTS.md). Needs Docker and python3.
# Usage: docker/smoke/smoke.sh IMAGE [OLD_IMAGE]
#
#   1. Image facts: entrypoint, command and user are what the fleets run today.
#   2. Legacy mode: for each fleet environment of tests/legacy/cases, the entrypoint hands the
#      command its environment unchanged and start_with_config.py picks the golden's YAML; with
#      OLD_IMAGE (the released image, e.g. seyond_drivers:v1.0.8-packets) both are compared with it.
#   3. Contract check and refusals: stdout/stderr byte-identical to tests/regression/golden (with
#      tests/regression/recordings mounted at /var/lib/metrolla/recordings for the recording cases).
#   4. Contract run as the product does it (uid 97000, read-only root, tmpfs /tmp, cap-drop ALL,
#      no-new-privileges, host network and IPC), no sensor: the node starts, keeps retrying
#      (continue_live) and stops cleanly.
#   5. Recording playback through the contract: fake_seyond.py's packets as a classic pcap file
#      (UDP/IPv4/Ethernet to port 8010) mounted at /var/lib/metrolla/recordings, the image run with
#      RECORDING_FILE and no SENSOR_IP, same restrictions but --network none (nothing to contact);
#      PointCloud2 checked on the live topic (host-time stamps across a loop; RECORDING_STAMPS=recorded
#      gives the recorded times), no socket on the sensor's ports. The playback state file
#      (RECORDING_STATE_FILE, a writable directory at /run/metrolla/recording-state): "playing" with
#      loops counted while it loops; with RECORDING_LOOP=0 "playing" then "ended" (one play), and the
#      container is still running afterwards. A pcapng is refused. Then compact
#      (sphere) data, as a real Robin-W sends, with its angle table (RECORDING_METADATA): clouds in the
#      table's field of view and no "Compact Table failed" line; without the table it is refused.
#   6. sensor-tool: in the image, run with the host's options; a usage error, and a
#      set-dest without --driver-stopped (refused), each print one JSON object. Nothing is contacted.
set -euo pipefail

IMAGE=${1:?usage: smoke.sh IMAGE [OLD_IMAGE]}
OLD_IMAGE=${2:-}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
WORK=$(mktemp -d)
chmod 0755 "$WORK"
NAME=seyond-smoke-$$
FAILED=0

fail() { echo "SMOKE FAIL: $*" >&2; FAILED=1; }
ok() { echo "ok: $*"; }
# expect MESSAGE COMMAND...: ok when the command succeeds, a failure otherwise.
expect() { local msg=$1; shift; if "$@"; then ok "$msg"; else fail "$msg"; fi; }
cleanup() {
    docker rm -f "$NAME" "$NAME-replay" "$NAME-replay2" "$NAME-once" "$NAME-compact" >/dev/null 2>&1 || true
    rm -rf "$WORK"
}
trap cleanup EXIT

env_args() {  # KEY=VALUE lines of a case file -> ENV_ARGS (skips comments and argv:)
    local line
    ENV_ARGS=()
    while IFS= read -r line; do
        [[ -z "$line" || "$line" == \#* || "$line" == argv:* ]] && continue
        ENV_ARGS+=(-e "$line")
    done < "$1"
}

# ---------------------------------------------------------------------------------------------
echo "== 1. image facts"
facts=$(docker image inspect "$IMAGE" --format '{{json .Config.Entrypoint}} {{json .Config.Cmd}} user={{.Config.User}}')
echo "$facts"
expect "entrypoint, command and user unchanged" \
    test "$facts" = '["entrypoint.sh"] ["ros2","launch","seyond","start_with_config.py"] user='

# ---------------------------------------------------------------------------------------------
echo "== 2. legacy mode, fleet environments"
# shellcheck disable=SC2016  # expanded by the shell inside the container
DUMP='echo "@@@ argv: $0 $*"; env | sort | grep -E "^(PATH|LD_LIBRARY_PATH|AMENT_PREFIX_PATH|ROS_DISTRO|ROS_VERSION|DUAL_LIDAR|ROS_LOCALHOST_ONLY|ROS_LOG_DIR|FASTRTPS_DEFAULT_PROFILES_FILE|USE_MACADDRESS_NS|TZ|METROLLA_DRIVER_CONTRACT)="'
legacy_dump() {  # IMAGE CASE
    env_args "$2"
    docker run --rm "${ENV_ARGS[@]}" "$1" bash -c "$DUMP" probe 2>&1
    if python3 -c 'import json,sys; sys.exit(0 if json.load(open(sys.argv[1]))["launch_config"] else 1)' \
        "$REPO/tests/legacy/golden/$(basename "$2" .env).json"; then
        docker run --rm "${ENV_ARGS[@]}" "$1" ros2 launch seyond start_with_config.py --show-args 2>&1 \
            | grep -A2 "'config_path'" || true
    fi
}
for case in "$REPO"/tests/legacy/cases/*.env; do
    stem=$(basename "$case" .env)
    legacy_dump "$IMAGE" "$case" > "$WORK/$stem.new"
    # The entrypoint prints nothing and passes the case's variables through unchanged.
    python3 - "$WORK/$stem.new" "$REPO/tests/legacy/golden/$stem.json" "$stem" <<'PY' || FAILED=1
import json, sys
out = open(sys.argv[1]).read()
golden = json.load(open(sys.argv[2]))
stem = sys.argv[3]
problems = []
head, _, rest = out.partition("@@@ argv: ")
if head != golden["stdout"] + golden["stderr"]:
    problems.append(f"entrypoint output {head!r}")
env = dict(line.split("=", 1) for line in rest.splitlines()[1:] if "=" in line and not line.startswith(" "))
for key, value in golden["exec"]["env"].items():
    if key != "PATH" and key in env and env[key] != value:
        problems.append(f"{key}={env[key]!r}, golden {value!r}")
    if key != "PATH" and key not in env and key in ("DUAL_LIDAR", "ROS_LOCALHOST_ONLY", "ROS_LOG_DIR"):
        problems.append(f"{key} missing in the command's environment")
if golden["launch_config"] and golden["launch_config"] not in out:
    problems.append(f"start_with_config.py does not default to {golden['launch_config']}")
for p in problems:
    print(f"SMOKE FAIL: legacy {stem}: {p}", file=sys.stderr)
if not problems:
    print(f"ok: legacy {stem}: entrypoint and launch configuration as the golden")
sys.exit(1 if problems else 0)
PY
    if [[ -n "$OLD_IMAGE" ]]; then
        legacy_dump "$OLD_IMAGE" "$case" > "$WORK/$stem.old"
        if [[ "$stem" == *contract* ]]; then
            ok "legacy $stem: compared with the golden only (the old image predates the switch)"
        elif diff -u "$WORK/$stem.old" "$WORK/$stem.new"; then
            ok "legacy $stem identical to $OLD_IMAGE"
        else
            fail "legacy $stem differs from $OLD_IMAGE (diff above)"
        fi
    fi
done

# ---------------------------------------------------------------------------------------------
echo "== 3. contract: check and refusals in the image equal the host-side goldens"
for case in "$REPO"/tests/regression/cases/*.env; do
    stem=$(basename "$case" .env)
    env_args "$case"
    set +e
    docker run --rm -v "$REPO/tests/regression/recordings:/var/lib/metrolla/recordings:ro" "${ENV_ARGS[@]}" \
        "$IMAGE" check > "$WORK/$stem.out" 2> "$WORK/$stem.err"
    code=$?
    set -e
    {
        printf 'exit %s\n--- stdout\n' "$code"
        cat "$WORK/$stem.out"
        printf -- '--- stderr\n'
        cat "$WORK/$stem.err"
    } > "$WORK/$stem.golden"
    expect "contract $stem (exit $code)" diff -u "$REPO/tests/regression/golden/$stem.golden" "$WORK/$stem.golden"
done
set +e
docker run --rm -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=robin-w -e SENSOR_IP=172.168.1.10 "$IMAGE" bash \
    > /dev/null 2> "$WORK/cmd.err"
code=$?
docker run --rm --read-only --user 97000:97000 -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=robin-w \
    -e SENSOR_IP=172.168.1.10 "$IMAGE" > /dev/null 2> "$WORK/ro.err"
code_ro=$?
set -e
expect "unknown command refused" grep -q "unknown command" "$WORK/cmd.err"
expect "unknown command exits 1 ($code)" test "$code" = 1
expect "read-only root without a writable /tmp refused: $(cat "$WORK/ro.err")" grep -q "cannot write" "$WORK/ro.err"
expect "read-only root without a writable /tmp exits 1 ($code_ro)" test "$code_ro" = 1

# ---------------------------------------------------------------------------------------------
echo "== 4. contract run, no sensor"
RESTRICT=(--network host --ipc host --user 97000:97000 --read-only --tmpfs /tmp
          --cap-drop ALL --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1
          -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/ros/log)
CONTRACT_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=seyond-robin-w -e SENSOR_IP=192.0.2.10
              -e SENSOR_ID=east -e DATA_PORT=18010 -e FRAME_ID=seyond_east)
docker run -d --name "$NAME" "${RESTRICT[@]}" "${CONTRACT_ENV[@]}" "$IMAGE" > /dev/null
sleep 15
expect "driver still running after 15 s without a sensor" \
    test "$(docker inspect -f '{{.State.Running}}' "$NAME")" = true
uid=$(docker exec "$NAME" stat -c %u /proc/1)
expect "driver runs as uid $uid (97000)" test "$uid" = 97000
comm=$(docker exec "$NAME" cat /proc/1/comm)
expect "PID 1 is the driver ($comm)" test "$comm" = seyond_node
docker run --rm "${CONTRACT_ENV[@]}" "$IMAGE" check | sed '$d' > "$WORK/expected.yaml"
docker exec "$NAME" cat /tmp/seyond/config.yaml > "$WORK/actual.yaml"
expect "/tmp/seyond/config.yaml in the container equals check's render" \
    diff -u "$WORK/expected.yaml" "$WORK/actual.yaml"
# The observer needs its own DDS discovery time; sleeping before creating it does not help.
# Keep one participant alive while polling, and retain the exact node-name assertion.
if docker run --rm "${RESTRICT[@]}" -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" -c \
    'source /opt/ros/jazzy/setup.bash && timeout --kill-after=5s 65s python3 /smoke/check_node.py /east/seyond --timeout 60' \
    > "$WORK/nodes.txt" 2>&1; then
    cat "$WORK/nodes.txt"
    expect "node /east/seyond in the ROS graph" grep -qx /east/seyond "$WORK/nodes.txt"
else
    cat "$WORK/nodes.txt"
    fail "node /east/seyond in the ROS graph: discovery check failed (60 s deadline; 65 s process limit)"
fi
docker stop -t 10 "$NAME" > /dev/null
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME")
docker logs "$NAME" > "$WORK/driver.log" 2>&1
grep -E "seyond-driver:|inno_lidar_start|continue_live" "$WORK/driver.log" | head -8
expect "the contract's start line is logged" grep -q "seyond-driver: Seyond Robin-W at 192.0.2.10" "$WORK/driver.log"
expect "stopped by SIGTERM, not SIGKILL (exit $code)" test "$code" != 137

# ---------------------------------------------------------------------------------------------
echo "== 5. recording playback (RECORDING_FILE): a synthetic Robin-W pcap, no network"
mkdir -m 0755 "$WORK/rec"
python3 "$HERE/fake_seyond.py" "$WORK/rec/robin-w.pcap" --format pcap --port 8010 --frames 100
python3 "$HERE/fake_seyond.py" "$WORK/rec/robin-w.pcapng" --format pcapng --port 8010 --frames 2
chmod 0644 "$WORK/rec/robin-w.pcap" "$WORK/rec/robin-w.pcapng"
# The playback state directory: the product mounts a writable directory there (the root is read-only).
mkdir "$WORK/state"
chmod 0777 "$WORK/state"
STATE_MOUNT=(-v "$WORK/state:/run/metrolla/recording-state")
# state_field FILE KEY: one key of a state file ("" when the file is missing or not JSON).
state_field() {
    python3 -c 'import json, sys
try:
    print(json.load(open(sys.argv[1]))[sys.argv[2]])
except Exception:
    print("")' "$1" "$2"
}
has_times() { [[ -n "$(state_field "$1" started_at)" && -n "$(state_field "$1" ended_at)" ]]; }
# The product's restrictions, but no network at all: the driver must not need a sensor.
NONET=(--network none --ipc host --user 97000:97000 --read-only --tmpfs /tmp --cap-drop ALL
       --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -e ROS_HOME=/tmp/ros
       -e ROS_LOG_DIR=/tmp/ros/log -v "$WORK/rec:/var/lib/metrolla/recordings:ro")
REPLAY_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=robin-w -e SENSOR_ID=west -e FRAME_ID=seyond_west
            -e RECORDING_FILE=/var/lib/metrolla/recordings/robin-w.pcap -e RECORDING_FORMAT=pcap)
LOOP_STATE=(-e RECORDING_STATE_FILE=/run/metrolla/recording-state/loop.json)
docker run -d --name "$NAME-replay" "${NONET[@]}" "${STATE_MOUNT[@]}" "${REPLAY_ENV[@]}" "${LOOP_STATE[@]}" "$IMAGE" > /dev/null
set +e
# The observer joins the driver's network namespace (loopback only).
docker run --rm --network "container:$NAME-replay" --ipc host --user 97000:97000 --read-only --tmpfs /tmp \
    --cap-drop ALL --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -e ROS_HOME=/tmp/ros \
    -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" -c \
    'source /opt/ros/jazzy/setup.bash && python3 /smoke/check_cloud.py /west/iv_points seyond_west --clouds 150 --timeout 60 --stamps now' \
    > "$WORK/check.json"
code=$?
set -e
cat "$WORK/check.json"
expect "150 PointCloud2 on /west/iv_points from the recording, --network none, host-time stamps that never go back across a loop (exit $code)" test "$code" = 0
# 150 clouds of a 100-frame file: at least one loop, written within a second of it.
sleep 2
cat "$WORK/state/loop.json" || true
expect "RECORDING_LOOP=1: the state file says playing" test "$(state_field "$WORK/state/loop.json" state)" = playing
expect "RECORDING_LOOP=1: loops counted ($(state_field "$WORK/state/loop.json" loops_done) >= 1)" \
    test "$(state_field "$WORK/state/loop.json" loops_done)" -ge 1 2>/dev/null
# RECORDING_STAMPS=recorded: the packets' own time, as the vendor driver stamps them.
docker run -d --name "$NAME-replay2" "${NONET[@]}" "${REPLAY_ENV[@]}" -e RECORDING_STAMPS=recorded "$IMAGE" > /dev/null
set +e
docker run --rm --network "container:$NAME-replay2" --ipc host --user 97000:97000 --read-only --tmpfs /tmp \
    --cap-drop ALL --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -e ROS_HOME=/tmp/ros \
    -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" -c \
    'source /opt/ros/jazzy/setup.bash && python3 /smoke/check_cloud.py /west/iv_points seyond_west --clouds 3 --timeout 60 --stamps recorded' \
    > "$WORK/check-recorded.json"
code=$?
set -e
cat "$WORK/check-recorded.json"
expect "RECORDING_STAMPS=recorded: 3 clouds stamped with the synthetic frame times (exit $code)" test "$code" = 0
docker rm -f "$NAME-replay2" > /dev/null
comm=$(docker exec "$NAME-replay" cat /proc/1/comm)
expect "PID 1 is the driver ($comm)" test "$comm" = seyond_node
docker run --rm -v "$WORK/rec:/var/lib/metrolla/recordings:ro" "${REPLAY_ENV[@]}" "${LOOP_STATE[@]}" "$IMAGE" check \
    | sed '$d' > "$WORK/replay-expected.yaml"
docker exec "$NAME-replay" cat /tmp/seyond/config.yaml > "$WORK/replay-actual.yaml"
expect "/tmp/seyond/config.yaml in the container equals check's render" \
    diff -u "$WORK/replay-expected.yaml" "$WORK/replay-actual.yaml"
expect "the render plays the file in a loop" \
    grep -qx '      pcap_file: "/var/lib/metrolla/recordings/robin-w.pcap"' "$WORK/replay-actual.yaml"
# No socket on the sensor's ports (TCP 8010 HTTP and data, TCP 8002 commands, UDP 8010 data):
# hex ports 1F4A and 1F42 in the namespace's socket tables.
docker exec "$NAME-replay" cat /proc/net/tcp /proc/net/tcp6 /proc/net/udp /proc/net/udp6 > "$WORK/sockets.txt"
expect "no socket on port 8010 or 8002 in the driver's namespace" \
    bash -c "! awk '{print \$2, \$3}' '$WORK/sockets.txt' | grep -Eq ':(1F4A|1F42)( |\$)'"
docker logs "$NAME-replay" > "$WORK/replay.log" 2>&1
grep -E "seyond-driver:|filename|rewind|get first frame|play rate|live lidar|cannot get" "$WORK/replay.log" | head -8 || true
expect "the start line names the recording and no sensor" \
    grep -q "seyond-driver: Seyond Robin-W recording /var/lib/metrolla/recordings/robin-w.pcap (pcap, loop), data port 8010, no sensor contacted" "$WORK/replay.log"
expect "the driver never opened a live sensor" bash -c "! grep -Eq 'uses live lidar|cannot get remote|inno_lidar_start failed' '$WORK/replay.log'"
docker stop -t 10 "$NAME-replay" > /dev/null
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME-replay")
expect "recording playback stopped by SIGTERM, not SIGKILL (exit $code)" test "$code" != 137
docker rm -f "$NAME-replay" > /dev/null

# RECORDING_LOOP=0: one play of the 100-frame file (10 s), then "ended", and the container stays up.
docker run -d --name "$NAME-once" "${NONET[@]}" "${STATE_MOUNT[@]}" "${REPLAY_ENV[@]}" -e RECORDING_LOOP=0 \
    -e RECORDING_STATE_FILE=/run/metrolla/recording-state/once.json "$IMAGE" > /dev/null
for _ in $(seq 1 20); do
    [[ -s "$WORK/state/once.json" ]] && break
    sleep 0.5
done
cat "$WORK/state/once.json" || true
expect "RECORDING_LOOP=0: the state file says playing at the start" \
    test "$(state_field "$WORK/state/once.json" state)" = playing
expect "RECORDING_LOOP=0: no loop done at the start" test "$(state_field "$WORK/state/once.json" loops_done)" = 0
for _ in $(seq 1 60); do
    [[ "$(state_field "$WORK/state/once.json" state)" == ended ]] && break
    sleep 1
done
cat "$WORK/state/once.json" || true
expect "RECORDING_LOOP=0: the state file says ended after the play" \
    test "$(state_field "$WORK/state/once.json" state)" = ended
expect "RECORDING_LOOP=0: one play counted" test "$(state_field "$WORK/state/once.json" loops_done)" = 1
expect "RECORDING_LOOP=0: started_at and ended_at are written" has_times "$WORK/state/once.json"
sleep 10
expect "RECORDING_LOOP=0: the container is still running 10 s after the end" \
    test "$(docker inspect -f '{{.State.Running}} {{.RestartCount}}' "$NAME-once")" = "true 0"
expect "RECORDING_LOOP=0: still ended" test "$(state_field "$WORK/state/once.json" state)" = ended
docker logs "$NAME-once" > "$WORK/once.log" 2>&1
expect "RECORDING_LOOP=0: the driver logged the end" grep -q "recording ended (played 1 time(s))" "$WORK/once.log"
expect "RECORDING_LOOP=0: no temporary file left in the state directory" \
    test "$(find "$WORK/state" -name '.*.tmp' | wc -l)" = 0
docker stop -t 10 "$NAME-once" > /dev/null
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME-once")
expect "RECORDING_LOOP=0: stopped by SIGTERM, not SIGKILL (exit $code)" test "$code" != 137
docker rm -f "$NAME-once" > /dev/null
set +e
docker run --rm "${NONET[@]}" -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=robin-w \
    -e RECORDING_FILE=/var/lib/metrolla/recordings/robin-w.pcapng -e RECORDING_FORMAT=pcap "$IMAGE" \
    > /dev/null 2> "$WORK/pcapng.err"
code=$?
set -e
cat "$WORK/pcapng.err"
expect "a pcapng recording is refused, exit 1 ($code)" test "$code" = 1
expect "the refusal is one line naming RECORDING_FILE and editcap" \
    bash -c "test \$(wc -l < '$WORK/pcapng.err') = 1 && grep -q \"refusing to start: RECORDING_FILE='/var/lib/metrolla/recordings/robin-w.pcapng' is a pcapng file.*editcap -F pcap\" '$WORK/pcapng.err'"

echo "== 5b. compact (sphere) recording with the sensor's angle table (RECORDING_METADATA), no network"
python3 "$HERE/fake_seyond.py" "$WORK/rec/robin-w-compact.pcap" --format pcap --port 8010 --frames 100 \
    --data compact --hv-table "$WORK/rec/robin-w.hvtable"
chmod 0644 "$WORK/rec/robin-w-compact.pcap" "$WORK/rec/robin-w.hvtable"
COMPACT_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=robin-w -e SENSOR_ID=west -e FRAME_ID=seyond_west
             -e RECORDING_FILE=/var/lib/metrolla/recordings/robin-w-compact.pcap -e RECORDING_FORMAT=pcap)
TABLE_ENV=(-e RECORDING_METADATA=/var/lib/metrolla/recordings/robin-w.hvtable)
docker run -d --name "$NAME-compact" "${NONET[@]}" "${COMPACT_ENV[@]}" "${TABLE_ENV[@]}" "$IMAGE" > /dev/null
set +e
# Compact points are converted with the table: 10 m (+- the SDK's own Robin-W position corrections,
# int8 millimetres per axis) and inside the synthetic table's 55 x 12.5 degrees.
docker run --rm --network "container:$NAME-compact" --ipc host --user 97000:97000 --read-only --tmpfs /tmp \
    --cap-drop ALL --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -e ROS_HOME=/tmp/ros \
    -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" -c \
    'source /opt/ros/jazzy/setup.bash && python3 /smoke/check_cloud.py /west/iv_points seyond_west --clouds 30 --timeout 60 --stamps now --min-points 1500 --tolerance 0.1 --fov 56 14' \
    > "$WORK/check-compact.json"
code=$?
set -e
cat "$WORK/check-compact.json"
expect "30 PointCloud2 from compact data converted with RECORDING_METADATA's table, --network none (exit $code)" test "$code" = 0
docker exec "$NAME-compact" cat /tmp/seyond/config.yaml > "$WORK/compact-actual.yaml"
expect "the render reads the table: hv_table_file" \
    grep -qx '      hv_table_file: "/var/lib/metrolla/recordings/robin-w.hvtable"' "$WORK/compact-actual.yaml"
docker logs "$NAME-compact" > "$WORK/compact.log" 2>&1
grep -E "seyond-driver:|Compact Table|hv_table|get first frame" "$WORK/compact.log" | head -8 || true
expect "no 'Get Generic Compact Table failed' line" bash -c "! grep -q 'Compact Table failed' '$WORK/compact.log'"
docker stop -t 10 "$NAME-compact" > /dev/null
code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME-compact")
expect "compact playback stopped by SIGTERM, not SIGKILL (exit $code)" test "$code" != 137
docker rm -f "$NAME-compact" > /dev/null
set +e
docker run --rm "${NONET[@]}" "${COMPACT_ENV[@]}" "$IMAGE" > /dev/null 2> "$WORK/compact.err"
code=$?
set -e
cat "$WORK/compact.err"
expect "compact data without RECORDING_METADATA is refused, exit 1 ($code)" test "$code" = 1
expect "the refusal is one line naming the angle table and sensor-tool get-hv-table" \
    bash -c "test \$(wc -l < '$WORK/compact.err') = 1 && grep -q \"refusing to start: RECORDING_FILE='/var/lib/metrolla/recordings/robin-w-compact.pcap' is compact (sphere) data.*RECORDING_METADATA=<file saved with sensor-tool get-hv-table>\" '$WORK/compact.err'"

# ---------------------------------------------------------------------------------------------
echo "== 6. sensor-tool is in the image and answers as the host runs it"
# The host's own options (metrolla-edge, sensor.program). Neither run contacts anything: a usage
# error, and a write without --driver-stopped, which is refused. Each must print its one JSON object.
TOOL_RUN=(docker run --rm --network host --read-only --cap-drop ALL --security-opt no-new-privileges:true
          --user 65534:65534 --pids-limit 64 --memory 256m --tmpfs /tmp:size=8m --entrypoint sensor-tool "$IMAGE")
tool_answer() {  # EXIT COMMAND OUTCOME ARGS...: the tool exits EXIT and says OUTCOME
    local want=$1 command=$2 outcome=$3 out code=0
    shift 3
    out=$("${TOOL_RUN[@]}" "$command" "$@") || code=$?
    echo "$out"
    [[ $code == "$want" ]] || return 1
    python3 -c '
import json, sys
answer = json.loads(sys.argv[1])
want = (1, "seyond", sys.argv[2], sys.argv[3], int(sys.argv[4]))
assert (answer["sensor_tool"], answer["vendor"], answer["command"], answer["outcome"], answer["exit_code"]) == want, answer
assert answer["sessions"] == {"command": 0, "http": 0, "max_concurrent": 0}, answer
' "$out" "$command" "$outcome" "$want"
}
expect "sensor-tool: a usage error is one JSON object, exit 1" tool_answer 1 probe refused
expect "sensor-tool: set-dest without --driver-stopped is refused, exit 1, nothing contacted" \
    tool_answer 1 set-dest refused --ip 192.0.2.10 --dest-ip 192.0.2.1 --data-port 8010

if [[ $FAILED != 0 ]]; then
    echo "== contract driver log"; cat "$WORK/driver.log"
    if [[ -f "$WORK/replay.log" ]]; then echo "== recording playback log"; cat "$WORK/replay.log"; fi
    if [[ -f "$WORK/once.log" ]]; then echo "== single play log"; cat "$WORK/once.log"; fi
    if [[ -f "$WORK/compact.log" ]]; then echo "== compact playback log"; head -200 "$WORK/compact.log"; fi
    echo "SMOKE FAILED"
    exit 1
fi
echo "SMOKE PASSED"
