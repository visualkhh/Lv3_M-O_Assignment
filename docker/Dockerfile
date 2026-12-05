FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DOMAIN_ID=42 \
    PYTHONUNBUFFERED=1

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pytest \
      python3-colcon-common-extensions \
      ros-humble-std-msgs \
      ros-humble-std-srvs \
      ros-humble-geometry-msgs \
      ros-humble-sensor-msgs \
      ros-humble-rosidl-default-generators \
      ros-humble-rosidl-default-runtime \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# 소스와 스모크 테스트를 이미지에 넣고 빌드까지 수행한다.
# (개발 시에는 compose의 dev 프로필로 호스트 소스를 마운트해 쓴다.)
COPY ros2_ws /workspace/ros2_ws
COPY docker/smoke_test.sh /workspace/docker/smoke_test.sh
RUN chmod +x /workspace/docker/smoke_test.sh

RUN source /opt/ros/humble/setup.bash \
    && cd /workspace/ros2_ws \
    && colcon build --symlink-install --event-handlers console_direct+

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash", "/workspace/docker/smoke_test.sh"]
