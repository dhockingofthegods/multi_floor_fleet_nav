IMAGE_NAME := hospital-amr-fleet:jazzy
WS_DIR := $(CURDIR)
LIDAR_MODE ?= 2d
LAUNCH_CROWD ?= true
RMW_IMPLEMENTATION ?= rmw_fastrtps_cpp

DOCKER_RUN_FLAGS := --rm \
	--device nvidia.com/gpu=all \
	--network host \
	--shm-size=2g \
	-e RMW_IMPLEMENTATION=$(RMW_IMPLEMENTATION) \
	-v $(WS_DIR):/ws \
	-v $(WS_DIR)/.gz_fuel_cache:/root/.gz/fuel

DOCKER_GUI_FLAGS := \
	-e DISPLAY=$(DISPLAY) \
	-e QT_X11_NO_MITSHM=1 \
	-e __NV_PRIME_RENDER_OFFLOAD=1 \
	-e __GLX_VENDOR_LIBRARY_NAME=nvidia \
	-v /tmp/.X11-unix:/tmp/.X11-unix:rw \
	$(if $(XAUTHORITY),-e XAUTHORITY=/tmp/.Xauthority -v $(XAUTHORITY):/tmp/.Xauthority:ro,)

.PHONY: docker-build docker-build-vn shell build smoke-test foxglove smoke-gui hospital hospital-foxglove hospital-gui setup-rmf-hotel rmf-hotel rmf-hotel-foxglove rmf-hotel-gui rmf-nav rmf-nav-gui rmf-nav-rviz benchmark-stage1 rmf-multifloor-demo stage3-safety-test stage3-fleet-test fleet-demo-gui rmf-hunav rmf-hunav-gui stage4-hunav-test fms-sim fms-gui fms-qt stage5-fms-test clean

docker-build:
	DOCKER_BUILDKIT=1 docker build --network=host -t $(IMAGE_NAME) -f docker/Dockerfile docker/

docker-build-vn:
	DOCKER_BUILDKIT=1 docker build --network=host \
		--build-arg UBUNTU_MIRROR=http://vn.archive.ubuntu.com/ubuntu/ \
		--build-arg ROS2_MIRROR=http://repo.huaweicloud.com/ros2/ubuntu \
		-t $(IMAGE_NAME) -f docker/Dockerfile docker/

shell:
	docker run -it $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) bash

build:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "colcon build --symlink-install"

smoke-test:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_description sim_smoke_test.launch.py headless:=true launch_foxglove:=false lidar_mode:=$(LIDAR_MODE)"

foxglove:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_description sim_smoke_test.launch.py headless:=true launch_foxglove:=true lidar_mode:=$(LIDAR_MODE)"

smoke-gui:
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_description sim_smoke_test.launch.py headless:=false launch_foxglove:=true lidar_mode:=$(LIDAR_MODE)"

hospital:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world hospital_world.launch.py headless:=true launch_foxglove:=false lidar_mode:=$(LIDAR_MODE)"

hospital-foxglove:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world hospital_world.launch.py headless:=true launch_foxglove:=true lidar_mode:=$(LIDAR_MODE)"

hospital-gui:
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world hospital_world.launch.py headless:=false launch_foxglove:=true lidar_mode:=$(LIDAR_MODE)"

setup-rmf-hotel:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "/ws/src/amr_sim_world/scripts/setup_rmf_hotel.sh"

rmf-hotel:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world rmf_hotel.launch.py headless:=true launch_foxglove:=false lidar_mode:=$(LIDAR_MODE)"

rmf-hotel-foxglove:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world rmf_hotel.launch.py headless:=true launch_foxglove:=true lidar_mode:=$(LIDAR_MODE)"

rmf-hotel-gui:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world rmf_hotel.launch.py headless:=false launch_foxglove:=true lidar_mode:=$(LIDAR_MODE)"

rmf-nav:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_navigation rmf_hotel_nav.launch.py headless:=true launch_foxglove:=true lidar_mode:=$(LIDAR_MODE) mode:=ours"

rmf-nav-gui:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_navigation rmf_hotel_nav.launch.py headless:=false launch_foxglove:=true lidar_mode:=$(LIDAR_MODE) mode:=ours init_x:=22.50 init_y:=-29.80 init_yaw:=-1.5708"

rmf-nav-rviz:
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "rviz2 -d /ws/src/amr_navigation/config/amr_nav.rviz --ros-args -p use_sim_time:=true"

benchmark-stage1:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 run amr_benchmarks run_stage1_benchmark.py --out-dir /ws/src/amr_benchmarks/results"

rmf-multifloor-demo:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_navigation rmf_hotel_nav.launch.py headless:=false launch_foxglove:=true launch_relocalization:=true lidar_mode:=$(LIDAR_MODE) mode:=ours"

stage3-safety-test:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_navigation rmf_hotel_nav.launch.py headless:=true launch_foxglove:=false mode:=ours launch_relocalization:=false launch_safety:=true init_x:=23.80 init_y:=-29.00 init_yaw:=-1.5708 >/tmp/s6.log 2>&1 & SIM_PID=\$$!; trap 'kill \$$SIM_PID 2>/dev/null || true' EXIT; ros2 run amr_benchmarks run_stage3_safety_test.py --out-json /ws/src/amr_benchmarks/results/stage3_s6_fault_mrm.json"

stage3-fleet-test:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_fleet_coordinator fleet_corridor_demo.launch.py headless:=true >/tmp/s7.log 2>&1 & SIM_PID=\$$!; trap 'kill \$$SIM_PID 2>/dev/null || true' EXIT; ros2 run amr_benchmarks run_stage3_fleet_test.py --out-json /ws/src/amr_benchmarks/results/stage3_s7_fleet_deadlock.json"

fleet-demo-gui:
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_fleet_coordinator fleet_corridor_demo.launch.py headless:=false"

rmf-hunav:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_hunav_bridge rmf_hunav_demo.launch.py headless:=true launch_foxglove:=true lidar_mode:=$(LIDAR_MODE) mode:=ours"

rmf-hunav-gui:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_hunav_bridge rmf_hunav_demo.launch.py headless:=false launch_foxglove:=true lidar_mode:=$(LIDAR_MODE) mode:=ours"

stage4-hunav-test:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_hunav_bridge rmf_hunav_demo.launch.py headless:=true launch_foxglove:=false lidar_mode:=$(LIDAR_MODE) mode:=ours >/tmp/s8_hunav.log 2>&1 & SIM_PID=\$$!; trap 'kill \$$SIM_PID 2>/dev/null || true' EXIT; ros2 run amr_benchmarks run_stage4_hunav_test.py --out-json /ws/src/amr_benchmarks/results/stage4_hunav_demo.json"

fms-sim:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_fleet_coordinator rmf_multifloor_fms.launch.py headless:=true launch_qt:=false launch_foxglove:=true launch_crowd:=$(LAUNCH_CROWD) lidar_mode:=$(LIDAR_MODE)"

fms-gui:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_fleet_coordinator rmf_multifloor_fms.launch.py headless:=false launch_qt:=true launch_foxglove:=true launch_crowd:=$(LAUNCH_CROWD) lidar_mode:=$(LIDAR_MODE)"

fms-qt:
	@[ -n "$(XAUTHORITY)" ] || xhost +local:docker >/dev/null 2>&1 || true
	docker run $(DOCKER_RUN_FLAGS) $(DOCKER_GUI_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 run amr_fms_qt fms_qt_app"

stage5-fms-test:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_fleet_coordinator rmf_multifloor_fms.launch.py headless:=true launch_qt:=false launch_foxglove:=false lidar_mode:=$(LIDAR_MODE) >/tmp/s9_fms.log 2>&1 & SIM_PID=\$$!; trap 'kill \$$SIM_PID 2>/dev/null || true' EXIT; ros2 run amr_benchmarks run_stage5_fms_test.py --out-json /ws/src/amr_benchmarks/results/stage5_fms_multifloor.json; RC=\$$?; if [ \$$RC -ne 0 ]; then echo '--- /tmp/s9_fms.log (errors/agents) ---'; grep -E 'ERROR|WARN|fms_agent|fleet_dispatcher|FAILED|VerifyFloor|Barometer' /tmp/s9_fms.log | tail -n 80; fi; exit \$$RC"

clean:
	rm -rf build install log
