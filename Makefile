IMAGE_NAME := hospital-amr-fleet:jazzy
WS_DIR := $(CURDIR)

DOCKER_RUN_FLAGS := --rm \
	--device nvidia.com/gpu=all \
	--network host \
	--ipc host \
	--shm-size=2g \
	-v $(WS_DIR):/ws \
	-v $(WS_DIR)/.gz_fuel_cache:/root/.gz/fuel

.PHONY: docker-build docker-build-vn shell build smoke-test foxglove hospital hospital-foxglove setup-rmf-hotel rmf-hotel rmf-hotel-foxglove clean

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
		bash -c "ros2 launch amr_description sim_smoke_test.launch.py headless:=true launch_foxglove:=false"

foxglove:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_description sim_smoke_test.launch.py headless:=true launch_foxglove:=true"

hospital:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world hospital_world.launch.py headless:=true launch_foxglove:=false"

hospital-foxglove:
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world hospital_world.launch.py headless:=true launch_foxglove:=true"

setup-rmf-hotel:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "/ws/src/amr_sim_world/scripts/setup_rmf_hotel.sh"

rmf-hotel:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world rmf_hotel.launch.py headless:=true launch_foxglove:=false"

rmf-hotel-foxglove:
	mkdir -p $(WS_DIR)/.gz_fuel_cache
	docker run $(DOCKER_RUN_FLAGS) $(IMAGE_NAME) \
		bash -c "ros2 launch amr_sim_world rmf_hotel.launch.py headless:=true launch_foxglove:=true"

clean:
	rm -rf build install log
