SHELL := /bin/bash

.PHONY: build flash monitor docker-build docker-run run slam sim drive record replay foxglove clean help map-save nav2 record-ekf replay-ekf

SERIAL_PORT ?= /dev/ttyUSB0
BAUD ?= 115200
BAG_DIR ?= ~/tumbller_bags
MAP_PATH ?= /tmp/tumbller_map
EKF_BAG ?= ~/tumbller_bags/ekf_test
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
	@echo "  make map-save           - Save current map to $(MAP_PATH).pgm/.yaml"
	@echo "  make nav2               - Launch Nav2 lifecycle stack with saved map"
	@echo "  make record-ekf         - Record bag for EKF validation (odom+IMU only)"
	@echo "  make replay-ekf BAG=<p> - Replay EKF validation bag with clock publishing"
	@echo "  make foxglove           - Open Foxglove Studio connection info"
	@echo "  make clean              - Clean build artifacts"

build:
	cd ros2_ws && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

flash:
	cd firmware && pio run -e nano328old && bash ../scripts/flash.sh $(SERIAL_PORT)

monitor:
	python3 scripts/serial_monitor.py $(SERIAL_PORT) $(BAUD)

docker-build:
	docker build -t tumbller-ros2:kilted -f docker/Dockerfile.kilted .

docker-run:
	docker-compose -f docker/docker-compose.yml up

run:
	docker run --rm \
	    --network host \
	    --device=$(SERIAL_PORT) \
	    -e ROS_DOMAIN_ID=42 \
	    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
	    tumbller-ros2:kilted \
	    bash -c "source /opt/ros/kilted/setup.bash && source /ros2_ws/install/setup.bash && \
	        ros2 launch tumbller_bringup tumbller.launch.py port:=$(SERIAL_PORT) baud_rate:=$(BAUD)"

slam:
	docker run --rm \
	    --network host \
	    --device=$(SERIAL_PORT) \
	    -e ROS_DOMAIN_ID=42 \
	    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
	    tumbller-ros2:kilted \
	    bash -c "source /opt/ros/kilted/setup.bash && source /ros2_ws/install/setup.bash && \
	        ros2 launch tumbller_bringup slam.launch.py port:=$(SERIAL_PORT) baud_rate:=$(BAUD)"

sim:
	docker compose -f docker/docker-compose.yml up sim

drive:
	docker run --rm -it \
	    --network host \
	    -e ROS_DOMAIN_ID=42 \
	    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
	    tumbller-ros2:kilted \
	    bash -c "source /opt/ros/kilted/setup.bash && source /ros2_ws/install/setup.bash && \
	        ros2 run teleop_twist_keyboard teleop_twist_keyboard \
	        --ros-args --remap cmd_vel:=/tumbller/cmd_vel_raw -p stamped:=true"

record:
	. ros2_ws/install/setup.bash && \
	ros2 launch tumbller_bringup data_collection.launch.py \
	    port:=$(SERIAL_PORT) baud_rate:=$(BAUD) output_dir:=$(BAG_DIR)

replay:
	@test -n "$(BAG)" || (echo "Usage: make replay BAG=<path-to-bag>" && exit 1)
	. ros2_ws/install/setup.bash && ros2 bag play $(BAG) --loop

map-save:
	. ros2_ws/install/setup.bash && \
	ros2 run nav2_map_server map_saver_cli -f $(MAP_PATH)

nav2:
	. ros2_ws/install/setup.bash && \
	ros2 launch tumbller_bringup nav2.launch.py map:=$(MAP_PATH).yaml

record-ekf:
	@echo "Recording EKF validation bag (odom + IMU only — no /tf to avoid TF conflicts on replay)"
	. ros2_ws/install/setup.bash && \
	ros2 bag record -o $(EKF_BAG) /tumbller/odom /tumbller/imu/data

replay-ekf:
	@test -n "$(BAG)" || (echo "Usage: make replay-ekf BAG=<path-to-bag>" && exit 1)
	@echo "Replaying EKF validation bag with clock publishing."
	@echo "In a separate terminal, start the EKF node with use_sim_time:=true:"
	@echo "  ros2 run robot_localization ekf_node --ros-args"
	@echo "    --params-file ros2_ws/src/tumbller_bringup/config/ekf.yaml"
	@echo "    -p use_sim_time:=true"
	@echo "Then verify EKF output:"
	@echo "  ros2 topic info /tf --verbose   # should show 1 publisher (EKF only)"
	@echo "  ros2 topic echo /odometry/filtered --once"
	. ros2_ws/install/setup.bash && \
	ros2 bag play $(BAG) --clock --topics /tumbller/odom /tumbller/imu/data

foxglove:
	@echo "Foxglove Studio: connect to ws://localhost:8765"
	@echo "Download from: https://foxglove.dev/download"

clean:
	rm -rf ros2_ws/build ros2_ws/install ros2_ws/log
	cd firmware && pio run -t clean
