#!/bin/bash
# Headless demo of CameraLidarCalibrator (Nowicki, RA-L 2020) inside osrr/lrmput__cameralidarcalibrator:demo.
#
#   /docker/run_demo.sh [all|real|sim]      (default: all)
#
# real : the README's real-data example (launch/run_rosbag_velo.launch): Velodyne VLP-16 + left
#        camera of the stereo rig, from the authors' stereo_velo.bag, using the stored chessboard
#        detections (stereo_left.txt) and manual LiDAR chessboard markings (laser_detection.txt).
#        DEMO_REDETECT=1 additionally re-runs the OpenCV chessboard detection on all bag images
#        (read_chessboards_from_file=false) for the left camera.
# sim  : launch/run_sim.launch equivalent (synthetic chessboard motion + VLP-16 model with known
#        ground truth), artificial time shift DEMO_SIM_SHIFT [0.05 s], LiDAR noise DEMO_SIM_SIGMA [0.01 m].
#
# Pass criteria: real -> optimisation finished, |dt| < 20 ms, |t| < 1 m;
#                sim  -> metric error < 3 cm, rotation error < 1 deg, |time error| < 10 ms.
# Prints "[demo] RESULT: PASS|FAIL". Logs in DEMO_LOG_DIR [/tmp/clc_demo].
set -u
MODE="${1:-all}"
LOG_DIR="${DEMO_LOG_DIR:-/tmp/clc_demo}"
PKG=/catkin_ws/src/camera_lidar_calibrator
mkdir -p "$LOG_DIR"

source /opt/ros/melodic/setup.bash
source /catkin_ws/devel/setup.bash
DOMAIN="${ROS_DOMAIN_ID:-284}"
PORT=$((11300 + DOMAIN))
export ROS_MASTER_URI="http://localhost:${PORT}"
export ROS_HOME="$LOG_DIR/ros_home"
unset DISPLAY   # nothing may open a window
cd "$PKG"
# The package writes its debug files into $PKG/log; redirect them to the log dir.
rm -rf "$PKG/log" && mkdir -p "$LOG_DIR/pkg_log" && ln -s "$LOG_DIR/pkg_log" "$PKG/log"

roscore -p "$PORT" > "$LOG_DIR/roscore.log" 2>&1 &
ROSCORE_PID=$!
for i in $(seq 1 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done
cleanup() { kill $ROSCORE_PID 2>/dev/null; wait $ROSCORE_PID 2>/dev/null; }
trap cleanup EXIT

STATUS=0
DATA="$PKG/exemplaryData/stereo_velo"

run_real() {  # $1=name $2=camera_topic $3=chessboard file $4=read_chessboards_from_file $5..=fx fy cx cy d0 d1 d2 d3
    local name=$1 topic=$2 cbfile=$3 readcb=$4; shift 4
    echo "[demo] === real data: $name ==="
    rosparam delete /camera_lidar_calibrator_node >/dev/null 2>&1
    local t0=$(date +%s)
    rosrun camera_lidar_calibrator camera_lidar_calibrator_node __name:=camera_lidar_calibrator_node \
        _sensor_type:=VLP16 \
        _bag_path:=exemplaryData/stereo_velo/stereo_velo.bag \
        _read_countours_path:=exemplaryData/stereo_velo/laser_detection.txt \
        _camera_topic:=$topic _read_chessboards_path:=exemplaryData/stereo_velo/$cbfile \
        _fx:=$1 _fy:=$2 _cx:=$3 _cy:=$4 _d0:=$5 _d1:=$6 _d2:=$7 _d3:=$8 \
        _read_countours_from_file:=true _read_chessboards_from_file:=$readcb \
        _cloud_every_n:=1 _image_every_n:=1 _time_shift_fixed:=false _artifical_time_shift:=0.0 \
        _intelligent_edge_selection:=false _max_edge_number:=10000000 _increase_point_number:=0 \
        > "$LOG_DIR/real_$name.log" 2>&1
    local rc=$?
    local t1=$(date +%s)
    grep -E "Image buf size|Image cloud size|readChessboardDetections.size|Number of lidar points|Number of different chessboards|Starting optimization" "$LOG_DIR/real_$name.log"
    grep -A6 -- "--- Calibration result ---" "$LOG_DIR/real_$name.log"
    echo "[demo] $name: exit code $rc, $((t1 - t0)) s, contours used: $(grep -c '^contour.size() = 4' "$LOG_DIR/real_$name.log")"
    if [[ -f "$LOG_DIR/pkg_log/result0.txt" ]]; then
        mv "$LOG_DIR/pkg_log/result0.txt" "$LOG_DIR/result_$name.txt"
        cp "$LOG_DIR/pkg_log/chessboards.txt" "$LOG_DIR/chessboards_$name.txt" 2>/dev/null
    else
        echo "[demo] $name: no result0.txt written"; return 1
    fi
    return $rc
}

if [[ "$MODE" == all || "$MODE" == real ]]; then
    ls -la "$DATA"
    # Left camera intrinsics from launch/run_rosbag_velo.launch
    LEFT_INTR="594.33352642 593.65115891 355.23489022 271.72366991 -0.24238145 0.10238686 -0.00017 -0.00004358"
    run_real left /stereo/left/image_raw/compressed stereo_left.txt true $LEFT_INTR || STATUS=1
    if [[ "${DEMO_REDETECT:-0}" == 1 ]]; then
        run_real left_redetect /stereo/left/image_raw/compressed stereo_left.txt false $LEFT_INTR || STATUS=1
    fi
    python /docker/check_real.py "$LOG_DIR" || STATUS=1
fi

if [[ "$MODE" == all || "$MODE" == sim ]]; then
    echo "[demo] === simulation ==="
    SHIFT="${DEMO_SIM_SHIFT:-0.05}"
    SIGMA="${DEMO_SIM_SIGMA:-0.01}"
    SIMDIR="$LOG_DIR/sim_work"
    # The simulation writes to "log/<package path>/sim" relative to the working directory.
    mkdir -p "$SIMDIR/log$PKG/sim"
    t0=$(date +%s)
    ( cd "$SIMDIR" && rosrun camera_lidar_calibrator camera_lidar_calibrator_sim __name:=camera_lidar_calibrator_sim \
        _artifical_time_shift:=$SHIFT _lidar_gauss_sigma:=$SIGMA _intelligent_edge_selection:=false \
        _max_edge_number:=20000 _random_seed:=${DEMO_SIM_SEED:-0} _time_shift_fixed:=false \
        _camera_chessboard_framerate:=10 ) > "$LOG_DIR/sim.log" 2>&1
    rc=$?
    t1=$(date +%s)
    grep -A4 "Real TlaserInCam" "$LOG_DIR/sim.log"
    grep -E "Total points|chessboards.size|lidarPoints.size" "$LOG_DIR/sim.log"
    grep -A6 -- "--- Calibration result ---" "$LOG_DIR/sim.log"
    echo "[demo] sim: exit code $rc, $((t1 - t0)) s (artificial time shift $SHIFT s, sigma $SIGMA m)"
    python - "$LOG_DIR/sim.log" <<'EOF' || STATUS=1
import re, sys
s = open(sys.argv[1]).read()
def get(k):
    m = re.search(k + r": ([-0-9.eE+naif]+)", s)
    return float(m.group(1)) if m else float('nan')
m, r, t = get("Metric error"), get("Orient error"), get("Time error")
ok = m < 3.0 and r < 1.0 and abs(t) < 10.0
print("[demo] sim errors: metric %.3f cm, rotation %.3f deg, time %.3f ms -> %s" % (m, r, t, "OK" if ok else "BAD"))
sys.exit(0 if ok else 1)
EOF
fi

if [[ $STATUS == 0 ]]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $STATUS
