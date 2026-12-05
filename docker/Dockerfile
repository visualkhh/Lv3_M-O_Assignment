FROM ros:lyrical

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=lyrical \
    ROS_DOMAIN_ID=42 \
    PYTHONUNBUFFERED=1

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pytest \
      python3-setuptools \
      python3-colcon-common-extensions \
      ros-lyrical-std-msgs \
      ros-lyrical-std-srvs \
      ros-lyrical-geometry-msgs \
      ros-lyrical-sensor-msgs \
      ros-lyrical-nav-msgs \
      ros-lyrical-control-msgs \
      ros-lyrical-trajectory-msgs \
      ros-lyrical-action-msgs \
      ros-lyrical-tf2-ros \
      ros-lyrical-robot-state-publisher \
      python3-numpy \
      python3-pil \
      ros-lyrical-rosidl-default-generators \
      ros-lyrical-rosidl-default-runtime \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# 소스와 스모크 테스트를 이미지에 넣고 빌드까지 수행한다.
# (개발 시에는 compose의 dev 프로필로 호스트 소스를 마운트해 쓴다.)
COPY ros2_ws /workspace/ros2_ws
COPY docker/smoke_test.sh /workspace/docker/smoke_test.sh
COPY docker/sim_smoke.sh /workspace/docker/sim_smoke.sh
RUN chmod +x /workspace/docker/smoke_test.sh /workspace/docker/sim_smoke.sh

RUN source /opt/ros/lyrical/setup.bash \
    && cd /workspace/ros2_ws \
    && colcon build --symlink-install --event-handlers console_direct+

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash", "/workspace/docker/smoke_test.sh"]
