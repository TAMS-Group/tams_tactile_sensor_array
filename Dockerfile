# tams_tactile_sensor_array (Fiedler et al., "A Low-Cost Modular System of Customizable,
# Versatile, and Flexible Tactile Sensor Arrays", IROS 2021): ROS 1 Noetic driver for the
# tactile sensor arrays, plus the paper's evaluation scripts.
#
# The real sensors are read over USB serial or Bluetooth. Without hardware, the default
# command runs a headless demo (docker/demo/run_demo.sh): an emulated main controller on a
# pseudo-terminal streams synthetic frames in the driver's wire format, the driver node
# decodes and publishes them, visualize_markers.py / tactile_visualizer.py consume them,
# and the evaluation scripts (most_used_taxel.py, extract_csv.py, force_value_plot.py)
# run on a recorded rosbag. It ends with `[demo] RESULT: PASS|FAIL`.
#
# Build and run (CPU only):
#   docker build -t osrr/tams-group__tams_tactile_sensor_array:demo .
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/tams-group__tams_tactile_sensor_array:demo
#
# With real hardware (serial):
#   docker run --rm -it --device /dev/ttyUSB0 osrr/tams-group__tams_tactile_sensor_array:demo \
#     bash -c 'source /ws/devel/setup.bash && roslaunch tams_tactile_sensor_array tactile_sensor_diana.launch visualization:=false'
# (Bluetooth needs --net=host and access to the host's BlueZ stack.)
FROM ros:noetic-ros-base-focal

ARG MAKE_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-serial python3-bluez python3-bitstring python3-numpy python3-matplotlib \
        python3-yaml python-is-python3 \
        ros-noetic-cv-bridge ros-noetic-visualization-msgs ros-noetic-geometry-msgs \
        xvfb \
    && rm -rf /var/lib/apt/lists/*

COPY . /ws/src/tams_tactile_sensor_array
RUN . /opt/ros/noetic/setup.sh \
    && cd /ws && catkin_make -j"${MAKE_JOBS}" \
    && useradd -m -s /bin/bash demo && chown -R demo:demo /ws

USER demo
WORKDIR /ws
CMD ["/ws/src/tams_tactile_sensor_array/docker/demo/run_demo.sh"]
