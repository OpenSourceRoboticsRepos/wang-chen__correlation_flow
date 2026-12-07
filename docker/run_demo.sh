#!/bin/bash
# Headless demo for correlation_flow (replication helper). See the Dockerfile header.
set -u
source /opt/ros/kinetic/setup.bash
source /catkin_ws/devel/setup.bash
PKG=/catkin_ws/src/correlation_flow
OUT=${OUT:-/tmp/cf_demo}; mkdir -p "$OUT"
export ROS_MASTER_URI=http://localhost:$((11300 + ${ROS_DOMAIN_ID:-383}))
PORT=$((11300 + ${ROS_DOMAIN_ID:-383}))
echo "[demo] host: $(nproc) visible cpus, load: $(cut -d' ' -f1-3 /proc/loadavg)"

echo "[demo] === 1/3 Table I re-analysis from the authors' bundled outputs (script/results) ==="
python /opt/demo/reanalyze_results.py $PKG/script/results | tee "$OUT/table1.txt"
R1=${PIPESTATUS[0]}

roscore -p $PORT > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 50); do rostopic list >/dev/null 2>&1 && break; sleep 0.2; done

run_case() {  # $1 name, $2 launch file, $3 mode
  roslaunch --wait "$2" > "$OUT/node_$1.log" 2>&1 &
  local L=$!
  python /opt/demo/synthetic_flow_test.py "$3" $PKG/script/panda3.jpg $4 ${5:-} 2>&1 | tee "$OUT/test_$1.txt"
  local rc=${PIPESTATUS[0]}
  kill -INT $L; wait $L 2>/dev/null
  python - "$OUT/node_$1.log" "$1" <<'PY'
import re, sys, numpy as np
t = [float(m.group(1)) for m in re.finditer(r'callback: T: ([0-9.eE+-]+)', open(sys.argv[1]).read())]
if t:
    t = np.array(t[1:]) * 1000
    print('[demo] %s runtime per frame (320x240): mean %.2f ms, median %.2f ms, p95 %.2f ms (%d frames) -> %.0f Hz'
          % (sys.argv[2], t.mean(), np.median(t), np.percentile(t, 95), len(t), 1000 / t.mean()))
PY
  return $rc
}

echo "[demo] === 2/3 launch/correlation_flow.launch (rs_switch=false) on synthetic translation sequence ==="
run_case trans $PKG/launch/correlation_flow.launch trans 0.1; R2=$?
echo "[demo] === 2b (informational, not gating) same translation run on panda3.jpg upscaled 3x (smooth, low texture) ==="
run_case trans_lowtex $PKG/launch/correlation_flow.launch trans 0.1 upscale; R2b=$?
echo "[demo] === 3/3 rs_switch=true on synthetic rotation / zoom sequence ==="
run_case rs /opt/demo/correlation_flow_rs.launch rs 1.0; R3=$?
kill -INT $CORE; wait $CORE 2>/dev/null
echo "[demo] load after run: $(cut -d' ' -f1-3 /proc/loadavg)"
echo "[demo] table1_reanalysis=$R1 synthetic_translation=$R2 synthetic_rotation_scale=$R3 (0 = ok); informational low-texture translation=$R2b"
if [ $R1 -eq 0 ] && [ $R2 -eq 0 ] && [ $R3 -eq 0 ]; then echo "[demo] RESULT: PASS"; exit 0
else echo "[demo] RESULT: FAIL"; exit 1; fi
