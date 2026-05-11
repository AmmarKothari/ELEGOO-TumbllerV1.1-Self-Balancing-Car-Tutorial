SHELL := /bin/bash

.PHONY: build flash monitor docker-build docker-run run slam sim drive record replay foxglove clean help

SERIAL_PORT ?= /dev/ttyUSB0
BAUD ?= 115200
BAG_DIR ?= ~/tumbller_bags
OBSTACLE ?= 0.0

help:
	@echo "Tumbller V1.1 ROS2 Platform"
	@echo ""
	@echo "  make build              - Build ROS2 workspace (colcon)"
	@echo "  make flash              - Flash firmware via PlatformIO (USB)"
	@echo "  make monitor            - Open serial monitor at $(BAUD) baud"
	@echo "  make docker-build       - Build Docker image"
	@echo "  make docker-run         - Run full stack in Docker"
	@echo "  make run                - Launch full ROS2 stack (needs hardware)"
	@echo "  make slam               - Launch SLAM mapping (needs hardware)"
	@echo "  make sim                - Launch full sim stack (no hardware needed)"
	@echo "  make sim OBSTACLE=1.5   - Sim with a wall 1.5 m ahead"
	@echo "  make drive              - Keyboard teleop (run alongside sim or run)"
	@echo "  make record             - Launch with rosbag2 recording"
	@echo "  make replay BAG=<path>  - Replay a recorded bag"
	@echo "  make foxglove           - Open Foxglove Studio connection info"
	@echo "  make clean              - Clean build artifacts"

build:
	cd ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

flash:
	cd firmware && pio run -e nano328old -t upload --upload-port $(SERIAL_PORT)

monitor:
	cd firmware && pio device monitor --port $(SERIAL_PORT) --baud $(BAUD) --filter hexlify

docker-build:
	docker build -t tumbller-ros2:kilted -f docker/Dockerfile.kilted .

docker-run:
	docker-compose -f docker/docker-compose.yml up

run:
	. ros2_ws/install/setup.bash && \
	ros2 launch tumbller_bringup tumbller.launch.py port:=$(SERIAL_PORT) baud_rate:=$(BAUD)

slam:
	. ros2_ws/install/setup.bash && \
	ros2 launch tumbller_bringup slam.launch.py port:=$(SERIAL_PORT) baud_rate:=$(BAUD)

sim:
	. ros2_ws/install/setup.bash && \
	ros2 launch tumbller_bringup sim.launch.py obstacle_range_m:=$(OBSTACLE)

drive:
	. ros2_ws/install/setup.bash && \
	ros2 run teleop_twist_keyboard teleop_twist_keyboard \
	    --ros-args --remap cmd_vel:=/tumbller/cmd_vel

record:
	. ros2_ws/install/setup.bash && \
	ros2 launch tumbller_bringup data_collection.launch.py \
	    port:=$(SERIAL_PORT) baud_rate:=$(BAUD) output_dir:=$(BAG_DIR)

replay:
	@test -n "$(BAG)" || (echo "Usage: make replay BAG=<path-to-bag>" && exit 1)
	. ros2_ws/install/setup.bash && ros2 bag play $(BAG) --loop

foxglove:
	@echo "Foxglove Studio: connect to ws://localhost:8765"
	@echo "Download from: https://foxglove.dev/download"

clean:
	rm -rf ros2_ws/build ros2_ws/install ros2_ws/log
	cd firmware && pio run -t clean
