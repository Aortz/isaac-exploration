#!/usr/bin/env bash
# Phase 0 spike runner: for each autopilot, a physics-only baseline (--cams 0) and the 4-fisheye case with
# ROS 2 publishing, each flown arm -> takeoff -> hover -> land by commander.py. Results in build/spike/:
#   spike_<env>_<autopilot>_c<cams>.json (RTF, ms per update, GPU, hover stability), commander_*.json,
#   interop.txt (Jazzy -> Humble), isaac_*.log, sitl_*.log.
#
# Usage: runtime_host/spike/run_spike.sh [env=sg_tampines_osm] [autopilots="px4 ardupilot"] [duration_s=120]
#   CASES="px4_c4 ardupilot_c0"  run only these cases (default: all)
#   CONFIG=build/omega/<id>/<id>.yaml  fly a translated omega (runtime_host/omega/translate.py, path from the
#                                 repo root); results get an _omega suffix
#   GUI=1                         show the Isaac window on $DISPLAY (run `xhost +local:` first); not gate numbers
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
ENV_NAME="${1:-sg_tampines_osm}"
AUTOPILOTS="${2:-px4 ardupilot}"
DURATION="${3:-120}"
IMAGE=nvcr.io/nvidia/isaac-sim:6.0.1
OUT="$ROOT/build/spike"
COMPOSE=(docker compose -f "$HERE/compose.yml")
GUI_ARG=""
export INTEROP_CAM=cam0_front SUFFIX=""
if [ -n "${CONFIG:-}" ]; then
  SUFFIX=_omega
  INTEROP_CAM="$(cd "$ROOT" && python3 -c "import sys,yaml;print(next(iter(yaml.safe_load(open(sys.argv[1]))['rig']['cameras'])))" "$CONFIG")"
fi
if [ "${GUI:-0}" = 1 ]; then COMPOSE+=(-f "$HERE/compose.gui.yml"); GUI_ARG="--gui"; fi

# The Isaac image runs as uid 1234; it writes build/ (environments, reports) and installs pymavlink.
CACHE="$ROOT/build/isaac_cache"
mkdir -p "$OUT" "$ROOT/build/envs" "$ROOT/third_party/isaac_pydeps" "$CACHE"/{cache,computecache,data}
chmod a+rwX "$ROOT/build" "$OUT" "$ROOT/build/envs" "$ROOT/third_party/isaac_pydeps" "$CACHE" "$CACHE"/*

isaac() {   # one-off Isaac Python command with the repo at /work
  docker run --rm --gpus all -u 1234:1234 -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -v "$ROOT:/work" -w /work \
    -v "$CACHE/cache:/isaac-sim/.cache" -v "$CACHE/computecache:/isaac-sim/.nv/ComputeCache" \
    -v "$CACHE/data:/isaac-sim/.local/share/ov/data" \
    --entrypoint /isaac-sim/python.sh "$IMAGE" "$@"
}

if [ ! -d "$ROOT/third_party/isaac_pydeps/pymavlink" ]; then
  echo "== pymavlink into third_party/isaac_pydeps"
  isaac -m pip install --quiet --target /work/third_party/isaac_pydeps pymavlink
fi

USD="$(cd "$ROOT" && python3 -c "import yaml;print(yaml.safe_load(open('config/flight.yaml'))['environments']['$ENV_NAME']['usd'])")"
if [ ! -f "$ROOT/$USD" ]; then
  echo "== building $ENV_NAME (envbuild; needs internet for OSM and the NVIDIA asset library)"
  chmod -R a+rwX "$ROOT/build/envs" 2>/dev/null || true   # dirs a previous container run made are uid 1234
  for attempt in 1 2 3; do   # the OSM source talks to the public Overpass API, which returns 502s under load
    isaac envbuild/build_env.py --recipe "envbuild/recipes/$ENV_NAME.yaml" --no-probe 2>&1 | tee "$OUT/envbuild_$ENV_NAME.log" || true
    [ -f "$ROOT/$USD" ] && break
    echo "envbuild attempt $attempt produced no $USD; retrying in 60 s"
    sleep 60
  done
  [ -f "$ROOT/$USD" ] || { echo "envbuild failed: no $USD (see $OUT/envbuild_$ENV_NAME.log)"; exit 1; }
fi

run_case() {   # autopilot cams
  local ap="$1" cams="$2" tag="${1}_c${2}" ros=""
  if [ -n "${CASES:-}" ] && [[ " $CASES " != *" $tag "* ]]; then return 0; fi
  tag="$tag$SUFFIX"
  [ "$cams" -gt 0 ] && ros="--ros2"
  echo "== case $tag"
  rm -f "$OUT/isaac_ready"
  export SPIKE_ARGS="--env $ENV_NAME --autopilot $ap --cams $cams --duration-s $DURATION $ros $GUI_ARG ${CONFIG:+--config $CONFIG}"
  "${COMPOSE[@]}" --profile "$ap" up -d
  local url
  if [ "$ap" = px4 ]; then url=udpin:0.0.0.0:14540; else url=tcp:192.168.250.20:5760; fi
  # Wait for the stage + warm-up (healthy), then fly while live_loop.py measures.
  until [ -f "$OUT/isaac_ready" ]; do
    if [ -z "$("${COMPOSE[@]}" ps -q isaac-sim)" ]; then echo "isaac-sim exited during warm-up"; break; fi
    sleep 5
  done
  "${COMPOSE[@]}" exec -T isaac-sim /isaac-sim/python.sh runtime_host/spike/commander.py \
      --autopilot "$ap" --url "$url" ${CONFIG:+--config "$CONFIG"} > "$OUT/commander_$tag.log" 2>&1 &
  local cmd_pid=$!
  if [ -n "$ros" ]; then "${COMPOSE[@]}" --profile ros run --rm ros-listener > /dev/null 2>&1 || true; fi
  "${COMPOSE[@]}" wait isaac-sim || true
  kill "$cmd_pid" 2>/dev/null || true
  grep -h COMMANDER_RESULT "$OUT/commander_$tag.log" | sed 's/^COMMANDER_RESULT //' > "$OUT/commander_$tag.json" || true
  "${COMPOSE[@]}" logs isaac-sim > "$OUT/isaac_$tag.log" 2>&1
  "${COMPOSE[@]}" --profile "$ap" logs "${ap}-drone-1" > "$OUT/sitl_$tag.log" 2>&1 || true
  "${COMPOSE[@]}" --profile "$ap" --profile ros down --remove-orphans > /dev/null 2>&1
}

for ap in $AUTOPILOTS; do
  run_case "$ap" 0
  run_case "$ap" 4
done
echo "== results"
for f in "$OUT"/spike_*.json; do echo "--- $f"; cat "$f"; done
for f in "$OUT"/commander_*.json; do echo "--- $f"; cat "$f"; done
