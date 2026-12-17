FROM ros:jazzy-ros-base AS deps
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip ros-jazzy-behaviortree-cpp \
        ros-jazzy-launch-testing-ament-cmake ros-jazzy-ament-cmake-gtest \
    && rm -rf /var/lib/apt/lists/*

# Keep the native SDK in sync with external/robocon_field/uv.lock.
ARG MUJOCO_VERSION=3.17.0
RUN python3 -m pip install --only-binary=:all: --no-deps --no-cache-dir \
        --target=/tmp/mj "mujoco==${MUJOCO_VERSION}" \
    && cp -r /tmp/mj/mujoco/include/mujoco /usr/local/include/ \
    && cp /tmp/mj/mujoco/libmujoco.so.* /usr/local/lib/ \
    && ln -s "libmujoco.so.${MUJOCO_VERSION}" /usr/local/lib/libmujoco.so \
    && ldconfig && rm -rf /tmp/mj

FROM deps AS workspace
RUN apt-get update && apt-get install -y --no-install-recommends python3-aiohttp \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY external/robocon_field/haru/2027_operation_of_handling/scene.xml external/robocon_field/haru/2027_operation_of_handling/
COPY ros2/ ros2/
RUN source /opt/ros/jazzy/setup.bash && colcon build --base-paths ros2 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
        --event-handlers console_direct+
COPY docker/entrypoint.sh /haru-entrypoint.sh
ENTRYPOINT ["/bin/bash", "/haru-entrypoint.sh"]
CMD ["ros2", "run", "haru27_sim", "sim_node"]
