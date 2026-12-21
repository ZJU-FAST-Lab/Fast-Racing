#!/bin/bash
# Headless Fast-Racing demo: AirSim track binary without rendering + planner + controller + monitor.
#
# Environment:
#   TRACK       zhangjiajie (default) | urbancity | moderncity
#   DATA_DIR    where the track zip and settings.json are downloaded / unpacked (default /data)
#   OUT_DIR     where logs and results go (default: a new temporary directory)
#   SIM_ARGS    extra arguments for the Unreal binary (default: -nullrhi, i.e. no GPU rendering)
#   CLOCK_SPEED AirSim ClockSpeed (default 1.0); AUTHORS_MONITOR=1 also starts the authors' monitor binary
#   PAPER_TIME  paper racing time of this track for the pass criterion (default: Table II track(a))
set -u
TRACK=${TRACK:-zhangjiajie}
DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
SIM_ARGS=${SIM_ARGS:--nullrhi}
PAPER_TIME=${PAPER_TIME:-35.49}
REL=https://github.com/ZJU-FAST-Lab/Fast-Racing/releases/download/v1.0
case $TRACK in
  zhangjiajie) ZIP=Zhangjiajie ;;
  urbancity) ZIP=Urbancity ;;
  moderncity) ZIP=Moderncity ;;
  *) echo "[demo] unknown TRACK=$TRACK"; exit 2 ;;
esac
mkdir -p "$DATA_DIR" "$OUT_DIR"
echo "[demo] track=$TRACK data=$DATA_DIR out=$OUT_DIR sim_args=$SIM_ARGS"

if [ ! -d "$DATA_DIR/$ZIP" ]; then
  if [ ! -f "$DATA_DIR/$ZIP.zip" ]; then
    echo "[demo] downloading $ZIP.zip from the v1.0 release"
    curl -fL --retry 5 -C - -o "$DATA_DIR/$ZIP.zip.part" "$REL/$ZIP.zip" && mv "$DATA_DIR/$ZIP.zip.part" "$DATA_DIR/$ZIP.zip" || exit 2
  fi
  mkdir -p "$DATA_DIR/$ZIP.tmp" && # the release zips also contain a 1.6 GB core dump, not needed
  unzip -q "$DATA_DIR/$ZIP.zip" -x '*/Binaries/Linux/core' -d "$DATA_DIR/$ZIP.tmp" \
    && mv "$DATA_DIR/$ZIP.tmp/$ZIP" "$DATA_DIR/$ZIP" && rmdir "$DATA_DIR/$ZIP.tmp" || exit 2
fi
[ -f "$DATA_DIR/settings.json" ] || curl -fsL -o "$DATA_DIR/settings.json" "$REL/settings.json" || exit 2
mkdir -p "$HOME/Documents/AirSim"
# Release settings.json, with two headless changes: the ROS depth camera is dropped (nothing renders with
# -nullrhi and the planner does not use it) and AirSim's ClockSpeed is set (default 1.0, see the log).
python3 - "$DATA_DIR/settings.json" "$HOME/Documents/AirSim/settings.json" "${CLOCK_SPEED:-1.0}" "${KEEP_CAMERA:-0}" <<'PY'
import json, sys
s = json.load(open(sys.argv[1]))
s["ClockSpeed"] = float(sys.argv[3])
if sys.argv[4] != "1":
    for v in s.get("Vehicles", {}).values():
        v.pop("Cameras", None)
    s.pop("SubWindows", None)
json.dump(s, open(sys.argv[2], "w"), indent=1)
print("[demo] AirSim settings: ClockSpeed=%s, cameras=%s" % (s["ClockSpeed"], "kept" if sys.argv[4] == "1" else "removed"))
PY

SIM_SH=$DATA_DIR/$ZIP/$TRACK.sh
[ -f "$SIM_SH" ] || { echo "[demo] no $SIM_SH"; exit 2; }

source /catkin_ws/devel/setup.bash
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 5
  for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done
}
trap cleanup EXIT

roscore > "$OUT_DIR/roscore.log" 2>&1 & PIDS+=($!)
echo "[demo] starting $SIM_SH $SIM_ARGS"
"$SIM_SH" $SIM_ARGS > "$OUT_DIR/airsim.log" 2>&1 & PIDS+=($!)
for _ in $(seq 1 300); do
  (echo > /dev/tcp/127.0.0.1/41451) 2>/dev/null && break
  sleep 1
done
(echo > /dev/tcp/127.0.0.1/41451) 2>/dev/null || { echo "[demo] AirSim RPC port did not open"; tail -20 "$OUT_DIR/airsim.log"; echo "[demo] RESULT: FAIL"; exit 1; }
echo "[demo] AirSim RPC server is up"
sleep 5
# the authors' racing monitor (closed PyInstaller binary shipped in the track zip, started by run.sh);
# opt-in, since it competes for the 3 CPUs and printed no race result in our runs
if [ "${AUTHORS_MONITOR:-0}" = 1 ] && [ -x "$DATA_DIR/$ZIP/monitor" ]; then
  (cd "$DATA_DIR/$ZIP" && exec ./monitor) > "$OUT_DIR/authors_monitor.log" 2>&1 & PIDS+=($!)
fi
roslaunch --wait "$(dirname "$0")/launch/racing_headless.launch" track:="$TRACK" > "$OUT_DIR/ros.log" 2>&1 & PIDS+=($!)

RACE_TIMEOUT=${RACE_TIMEOUT:-$(python3 -c "print(120 / float('${CLOCK_SPEED:-1.0}'))")}
OUT_DIR=$OUT_DIR RACE_TIMEOUT=$RACE_TIMEOUT python3 "$(dirname "$0")/monitor.py" 2>&1 | tee "$OUT_DIR/monitor.log"
echo "[demo] authors' monitor output (last lines):"; tail -n 15 "$OUT_DIR/authors_monitor.log" 2>/dev/null
grep -E "Optimization time usage|Final cost|Maximum Vel|Maximum Acc|Total Duation|Number of polyhedra" "$OUT_DIR/ros.log" | sort -u
[ -f "$OUT_DIR/summary.json" ] || { echo "[demo] no summary"; echo "[demo] RESULT: FAIL"; exit 1; }

python3 - "$OUT_DIR/summary.json" "$PAPER_TIME" <<'PY'
import json, sys
s = json.load(open(sys.argv[1]))
paper = float(sys.argv[2])
ok = (s["reached_finish"] and not s["collision"] and s["gates_passed"] == s["gates"]
      and s["race_time_s"] <= 1.2 * paper)
print("[demo] criterion: finish reached, no collision, all %d gates passed, race time <= 1.2 x %.2f s"
      % (s["gates"], paper))
print("[demo] race_time=%.2f s gates=%d/%d collision=%s score=%.2f"
      % (s["race_time_s"], s["gates_passed"], s["gates"], s["collision"], s["score"]))
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
PY
