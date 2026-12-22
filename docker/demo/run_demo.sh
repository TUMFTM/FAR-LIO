#!/usr/bin/env bash
# Replays a KITTI bag through the FAR-LIO nodes with the released configuration and scores the result.
set -uom pipefail
SEQ=${SEQ:-04}
RUNS=${RUNS:-1}
RATE=${RATE:-1.0}
DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
CONFIG=${CONFIG:-/dev_ws/config/far-lio.yml}
ODOM_EXE=${ODOM_EXE:-tam_cuda_gicp_ext}
NS=(-r __ns:=/core/state)

BAG=${BAG:-$(find "$DATA_DIR" -type f -name metadata.yaml -path "*seq_${SEQ}*" -printf '%h\n' | head -n 1)}
if [ -z "$BAG" ]; then
  echo "[demo] no bag for sequence $SEQ under $DATA_DIR"
  echo "[demo] RESULT: FAIL"
  exit 1
fi
echo "[demo] bag $BAG, rate $RATE, $RUNS run(s), odometry $ODOM_EXE, results in $OUT_DIR"

for run in $(seq 1 "$RUNS"); do
  dir="$OUT_DIR/seq${SEQ}_run${run}"
  mkdir -p "$dir"
  rm -rf "$dir/bag"
  "/dev_ws/install/tam_odometry/lib/tam_odometry/$ODOM_EXE" --ros-args "${NS[@]}" \
    -r __node:=LidarOdometry --params-file "$CONFIG" > "$dir/odometry.log" 2>&1 &
  odom=$!
  /dev_ws/install/tam_state_estimation_node/lib/tam_state_estimation_node/tam_state_estimation_node_ekf_3d_nh \
    --ros-args "${NS[@]}" -r __node:=StateEstimation --params-file "$CONFIG" > "$dir/ekf.log" 2>&1 &
  ekf=$!
  ros2 bag record -o "$dir/bag" --topics /core/state/odometry /core/state/lidar_odometry \
    /debug/core/state/LidarOdometry /debug/core/state/LidarOdometry/def > "$dir/record.log" 2>&1 &
  rec=$!
  ros2 bag play "$BAG" --read-ahead-queue-size 100 --delay 5 --clock 1000.0 --rate "$RATE" \
    --qos-profile-overrides-path /dev_ws/config/qos_overrides.yaml > "$dir/play.log" 2>&1
  sleep 2
  for p in "$odom" "$ekf"; do
    kill -0 "$p" 2>/dev/null || echo "[demo] run $run: node $p ended before the bag, see its log"
  done
  kill -INT "$rec" "$odom" "$ekf" 2>/dev/null
  wait "$rec" "$odom" "$ekf"
done

python3 /opt/demo/evaluate.py --bag "$BAG" --seq "$SEQ" "$OUT_DIR"/seq"${SEQ}"_run*
