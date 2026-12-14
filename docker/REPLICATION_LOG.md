---
venue: IROS
year: 2021
repo: TAMS-Group__tams_tactile_sensor_array
url: https://github.com/TAMS-Group/tams_tactile_sensor_array
commit: 47c2ac7
paper: A Low-Cost Modular System of Customizable, Versatile, and Flexible Tactile Sensor Arrays
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/ (run_demo.sh, tactile_protocol.py, fake_sensor_board.py, demo.launch, check_driver.py, check_standalone.py, correlate_csv.py)
base_image: ros:noetic-ros-base-focal
gpu_required: no
data: synthetic
demo: emulated sensor main controller on a pty streams 10-bit packed frames; ROS driver + standalone reader decode them, marker/OpenCV visualizers consume them, paper's evaluation scripts run on a recorded rosbag
run_command: docker build -t osrr/tams-group__tams_tactile_sensor_array:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=60 osrr/tams-group__tams_tactile_sensor_array:demo
result: partial
result_detail: "emulated serial stream: 3 sensors x 200 frames decoded bit-exact by the ROS driver, 40/40 by the standalone reader, 200 MarkerArrays (3x36 cubes); evaluation scripts on the bag: most-used taxel 14 as expected, extract_csv force/load r = 1.000; no real sensor hardware"
fixes: none to upstream code; python-is-python3 for the #!/usr/bin/env python visualizer scripts; demo params override params.yaml to serial mode on a pty; Xvfb for tactile_visualizer.py cv2.imshow; MPLBACKEND=Agg for force_value_plot.py
image_size: 3.04 GB
build_minutes: 5
work_minutes: 40
date: 2026-12-13
---

## Summary

The repository is the host-side ROS 1 driver of the TAMS modular tactile sensor arrays (IROS 2021). It reads
frames from the sensor main controller over USB serial or Bluetooth and publishes them as
`TactileSensorArrayData`; it also has two visualizers and three rosbag evaluation scripts from the paper's
force-calibration experiment. The hardware and firmware are not in the repository, so the replication drives the
unchanged driver with an emulated main controller on a pseudo-terminal that speaks the wire format the driver
decodes. Everything in the software path runs and decodes bit-exactly; result is `partial` because no physical
sensor (and therefore none of the paper's measured sensor characteristics) could be checked.

## Repository

- No README, no citation file, no Docker files. Last commit 47c2ac7 (2024-04-25, "add visualization to launch").
- Paper identification: not named in the repository. The package maintainer (package.xml) is Niklas Fiedler,
  TAMS / University of Hamburg. dblp (conf/iros/FiedlerRJH021) lists Niklas Fiedler, Philipp Ruppel, Yannick
  Jonetzko, Norman Hendrich, Jianwei Zhang, "A Low-Cost Modular System of Customizable, Versatile, and Flexible
  Tactile Sensor Arrays", IROS 2021, pp. 1771-1777, DOI 10.1109/IROS51168.2021.9635851. The DOI comes from dblp,
  not from the repository.
- Contents: `src/tams_tactile_sensor_array/tactile_sensor_array.py` (ROS node),
  `tactile_sensor_array_standalone.py` (same reader without ROS), `msg/TactileSensorArrayData.msg`,
  `config/params*.yaml`, two launch files, `scripts/tactile_visualizer.py` (OpenCV imshow),
  `scripts/visualize_markers.py` (RViz MarkerArray for a Robotiq 3-finger gripper),
  `scripts/evaluation/{most_used_taxel,extract_csv,force_value_plot}.py`.
- Wire format (from the decoder): `[sensor id byte][w*h 10-bit values, MSB first, padded to ceil(1.25*w*h)
  bytes][0x00]`; the reader first skips to a 0x00 byte; unknown ids are skipped to the next 0x00.
- Not neural-network work; no GPU needed.

## Steps

1. Read all source files (no docs). Chose ROS Noetic (Python 3 shebangs, `bytes.fromhex`, 2021-2024 commits).
2. `Dockerfile` on `ros:noetic-ros-base-focal`: apt python3-serial, python3-bluez, python3-bitstring,
   matplotlib, cv_bridge, visualization_msgs, geometry_msgs, Xvfb, python-is-python3; `catkin_make -j3`
   (at most 3 build jobs); non-root user `demo`. Build: 311 s (mostly apt downloads), no errors.
3. Wrote the emulator (`docker/demo/tactile_protocol.py`, `fake_sensor_board.py`): Gaussian pressure blob per
   sensor (hotspot taxel 14/21/8), force 0.5-9.5 N sine, 200 rounds at 50 Hz for sensors 1-3, one frame with
   unconfigured id 7 first, and a matching `geometry_msgs/WrenchStamped` on `/wireless_ft/wrench_3` (the topic
   the evaluation scripts expect). `demo.launch` loads upstream `config/params.yaml` and overrides
   `use_bluetooth=false` and `serial_port` to the pty.
4. First run (all containers `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=60`): ROS part and
   evaluation passed, but
   - standalone check hung and was killed by `timeout`: pyserial flushes the input buffer when it opens the
     port, so frames written beforehand were lost. Fix: writer thread waits 1 s.
   - driver.log had `SerialException: device reports readiness to read but returned no data` because the
     emulator closed the pty when done. Fix: emulator keeps the pty open until shutdown.
5. Added PYTHONUNBUFFERED (to see the driver's "Skipping" line) and liveness checks of the three nodes;
   teardown now stops processes newest first. pyflakes and shellcheck clean on `docker/demo`.
6. Runs 2-4: PASS. The driver still prints the same SerialException traceback once during teardown, after all
   checks: on SIGINT the blocking `serial.read(1)` in its `while True` loop (no `rospy.is_shutdown()`
   check) is interrupted and pyserial reports it as a disconnect. This is upstream behaviour at shutdown only.

## Result

```
[demo] output dir: /out  ROS_DOMAIN_ID=60
[demo] step 1: standalone reader
[check] standalone reader: 40/40 frames bit-exact: PASS
[demo] step 2: ROS driver on emulated serial port
[INFO] [1797201909.171514]: [board] pty /out/ttyTACTILE -> /dev/pts/0
[INFO] [1797201914.988084]: [board] wrote 200 frames per sensor
[check] sensor 1: 200 msgs, 200 bit-exact, 25 distinct frames, 200 with correct header/size
[check] sensor 2: 200 msgs, 200 bit-exact, 25 distinct frames, 200 with correct header/size
[check] sensor 3: 200 msgs, 200 bit-exact, 25 distinct frames, 200 with correct header/size
[check] markers: 200 MarkerArray msgs, 200 with 3 x 36 cubes
[check] driver ROS pipeline: PASS
[check] node /TactileSensor alive
[check] node /tactile_markers alive
[check] node /tactile_visualizer_1 alive
[driver] Skipping sensor_number "7"
[demo] step 3: evaluation scripts on the recorded bag
[bag] messages:    400
[bag] topics:      /tactile_sensor_data/1   200 msgs    : tams_tactile_sensor_array/TactileSensorArrayData
[bag]              /wireless_ft/wrench_3    200 msgs    : geometry_msgs/WrenchStamped
[check] most_used_taxel.py -> 14 (expected 14)
[check] /out/calib_taxel14.csv: 200 rows, force 0.51..9.49 N, load 47..855, pearson r = 1.0000: PASS
[csv] time,force,value
[csv] 1797201910989485484,5.0,451.0
[csv] 1797201911008127878,5.56399955103937,500.9172312140367
[check] force_value_plot.py ran (Agg backend): PASS
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TAMS-Group__tams_tactile_sensor_array.git
cd TAMS-Group__tams_tactile_sensor_array
docker build -t osrr/tams-group__tams_tactile_sensor_array:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/tams-group__tams_tactile_sensor_array:demo
# keep the bag / CSV / logs:
mkdir -p out && chmod 777 out
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_OUT=/out -v $PWD/out:/out osrr/tams-group__tams_tactile_sensor_array:demo
```

With a real sensor on serial: `docker run --rm -it --device /dev/ttyUSB0 <image> bash -c 'source
/ws/devel/setup.bash && roslaunch tams_tactile_sensor_array tactile_sensor_diana.launch visualization:=false'`
(not tested here).

## Limitations / notes

- No hardware: sensor PCBs, firmware and the paper's measurements (sensitivity, hysteresis, force calibration,
  grasping experiments) cannot be reproduced. The emulated frame format is inferred from the driver's decoder,
  not from the firmware (not published in this repo), so the demo checks the software path only.
- The synthetic force/taxel relation is linear by construction, so r = 1.000 only shows that the evaluation
  scripts align and export the data correctly; it is not a sensor result.
- Bluetooth path (pybluez RFCOMM) not exercised; `python3-bluez` is installed and imported.
- `tactile_visualizer.py` runs under Xvfb (checked alive; its image publishing code after `return` is dead
  code upstream). `force_value_plot.py` only calls `plt.show()`, so with the Agg backend it just runs to
  completion.
- ROS 1 does not use ROS_DOMAIN_ID; isolation comes from the container's own network namespace (roscore inside).
- Containers run with `--cpus=3`, `catkin_make -j3`, CPU only (`NVIDIA_VISIBLE_DEVICES=void`).
