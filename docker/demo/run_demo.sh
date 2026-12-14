#!/usr/bin/env bash
#### Headless demo of tams_tactile_sensor_array without the sensor hardware.
#### 1. ROS-free reader (tactile_sensor_array_standalone.py) on a pty: bit-exact decoding.
#### 2. roscore + fake_sensor_board.py (emulated main controller on a pty, synthetic
####    force on /wireless_ft/wrench_3) + driver node (upstream params.yaml, serial mode)
####    + visualize_markers.py + tactile_visualizer.py (under Xvfb) + rosbag record;
####    check_driver.py checks every decoded message and the MarkerArray.
#### 3. Paper's evaluation scripts on the recorded bag: most_used_taxel.py,
####    extract_csv.py (then force/load correlation), force_value_plot.py (Agg backend).
#### Prints `[demo] RESULT: PASS|FAIL`.
#### Env: DEMO_FRAMES [200] DEMO_RATE [50] DEMO_TIMEOUT [120] DEMO_OUT [mktemp -d]
set -u
# shellcheck disable=SC1091
source /ws/devel/setup.bash
DEMO_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PKG_DIR="$(rospack find tams_tactile_sensor_array)"
export DEMO_OUT="${DEMO_OUT:-$(mktemp -d)}"
export DEMO_FRAMES="${DEMO_FRAMES:-200}"
export PYTHONPATH="${DEMO_DIR}:${PYTHONPATH:-}"
export MPLBACKEND=Agg
export PYTHONUNBUFFERED=1
mkdir -p "${DEMO_OUT}"
cd "${DEMO_OUT}" || exit 1
echo "[demo] output dir: ${DEMO_OUT}  ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset}"
status=0
pids=()
cleanup() {  # newest first, so the driver stops before the emulated board closes the pty
    local i
    for ((i=${#pids[@]}-1; i>=0; i--)); do kill -INT "${pids[i]}" 2>/dev/null; sleep 1; done
    for p in "${pids[@]}"; do kill -9 "$p" 2>/dev/null; done
}
trap cleanup EXIT

echo "[demo] step 1: standalone reader"
timeout 60 python3 "${DEMO_DIR}/check_standalone.py" "${PKG_DIR}/src/tams_tactile_sensor_array/tactile_sensor_array_standalone.py" || status=1

echo "[demo] step 2: ROS driver on emulated serial port"
roscore -p "${ROS_MASTER_PORT:-11311}" > "${DEMO_OUT}/roscore.log" 2>&1 & pids+=($!)
until rostopic list > /dev/null 2>&1; do sleep 0.5; done
Xvfb :77 -screen 0 1024x768x24 > /dev/null 2>&1 & pids+=($!)
python3 "${DEMO_DIR}/fake_sensor_board.py" & pids+=($!)
until [ -e "${DEMO_OUT}/ttyTACTILE" ]; do sleep 0.2; done
rosbag record -O "${DEMO_OUT}/calib.bag" /tactile_sensor_data/1 /wireless_ft/wrench_3 __name:=demo_bag > "${DEMO_OUT}/rosbag.log" 2>&1 & pids+=($!)
DISPLAY=:77 roslaunch "${DEMO_DIR}/demo.launch" port:="${DEMO_OUT}/ttyTACTILE" > "${DEMO_OUT}/driver.log" 2>&1 & pids+=($!)
python3 "${DEMO_DIR}/check_driver.py" || status=1
for n in /TactileSensor /tactile_markers /tactile_visualizer_1; do
    if rosnode ping -c 1 "$n" > /dev/null 2>&1; then echo "[check] node $n alive"; else echo "[check] node $n not running: FAIL"; status=1; fi
done
grep -m1 'Skipping' "${DEMO_OUT}/driver.log" | sed 's/^/[driver] /'
if grep -q 'Traceback' "${DEMO_OUT}/driver.log"; then echo "[demo] traceback in driver.log:"; cat "${DEMO_OUT}/driver.log"; status=1; fi
rosnode kill /demo_bag > /dev/null 2>&1; sleep 2
cleanup; pids=()

echo "[demo] step 3: evaluation scripts on the recorded bag"
rosbag info "${DEMO_OUT}/calib.bag" | grep -E 'messages|/tactile|/wireless' | sed 's/^/[bag] /'
taxel="$(python3 "${PKG_DIR}/scripts/evaluation/most_used_taxel.py" "${DEMO_OUT}/calib.bag" | tail -1)"
echo "[check] most_used_taxel.py -> ${taxel} (expected 14)"
[ "${taxel}" = "14" ] || status=1
python3 "${PKG_DIR}/scripts/evaluation/extract_csv.py" "${DEMO_OUT}/calib.bag" 14 || status=1
python3 "${DEMO_DIR}/correlate_csv.py" "${DEMO_OUT}/calib_taxel14.csv" || status=1
head -3 "${DEMO_OUT}/calib_taxel14.csv" | sed 's/^/[csv] /'
if python3 "${PKG_DIR}/scripts/evaluation/force_value_plot.py" "${DEMO_OUT}/calib.bag" 14; then
    echo "[check] force_value_plot.py ran (Agg backend): PASS"
else
    echo "[check] force_value_plot.py: FAIL"; status=1
fi

if [ "${status}" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "${status}"
