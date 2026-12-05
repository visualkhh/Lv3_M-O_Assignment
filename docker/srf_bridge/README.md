# srf ↔ ROS 2 검증 하네스

> `srf-recycling-ws`와 `srf` 저장소는 **수정하지 않는다.**
> 이 디렉터리는 두 저장소를 읽기 전용으로 마운트해 ROS 2 브리지를 빌드하고,
> TCP(PeerNetwork)로 붙어 토픽을 검증하는 하네스다.

## 무엇을 검증하나

- srf 엔진은 ROS 2 네이티브가 아니다. `srf/bridges/ros2`의 `Ros2Bridge`가
  TCP 피어로 붙어 SRF 토픽 ↔ ROS 2 토픽을 변환한다.
- 기본 브리지 토픽: `tf`, `tf_static`, `scan`, `odom`, `imu`, `joint_states`,
  `map`, `cmd_vel`.
- 이 하네스는 추가로 `recycle/status`, `recycling/truth`, `objects/tracked`를
  `std_msgs/String`으로 노출하고, `recycle/stop`을 `std_srvs/Trigger`로 잇는다.
- 기본 브리지는 `recycle` **액션**을 지원하지 않는다. 미션 시작은 웹 Viz
  `분리수거` 패널 또는 srf 자체 클라이언트로 한다.

## 빌드 (Docker, ROS 2 Lyrical)

srf 소스는 읽기 전용, 빌드는 named volume에 한다.

```bash
docker volume create srf_bridge_build
docker run --rm \
  -v /Users/hyunhakim/workspace/visualkhh/source/ros2/srf:/srf:ro \
  -v "$PWD/docker/srf_bridge:/src:ro" \
  -v srf_bridge_build:/build \
  ros:lyrical bash -lc '
    apt-get update &&
    apt-get install -y --no-install-recommends build-essential cmake zlib1g-dev ros-lyrical-nav2-msgs &&
    source /opt/ros/lyrical/setup.bash &&
    cmake -S /src -B /build -DBUILD_TESTING=OFF &&
    cmake --build /build -j4
  '
```

## 실행 + ROS 2 확인

호스트에서 srf 시뮬레이터가 `:9000`에 떠 있어야 한다.
Docker Desktop에서는 `host.docker.internal`로 호스트에 붙는다.

```bash
# 터미널 A: 브리지
docker run --rm -it -v srf_bridge_build:/build --network host \
  ros:lyrical bash -lc '
    source /opt/ros/lyrical/setup.bash &&
    /build/srf_extra_bridge --robot host.docker.internal:9000 --namespace /srf
  '

# 터미널 B: ROS 2 토픽
docker run --rm -it --network host ros:lyrical bash -lc '
  source /opt/ros/lyrical/setup.bash &&
  ros2 topic list | grep ^/srf &&
  ros2 topic echo /srf/scan --once &&
  ros2 topic echo /srf/recycle/status --once
'
```

`--network host`가 동작하지 않는 Docker Desktop 버전이면 브리지 실행에서
`--robot host.docker.internal:9000`을 쓰고, ROS 2 확인 컨테이너는 같은
`ROS_DOMAIN_ID`를 맞춘 뒤 `--network host` 없이 실행한다.

## 미션 확인

웹 Viz(기본 `http://localhost:8080/`)의 **분리수거** 탭에서 캔/종이/페트를
시작하고, ROS 2에서 아래를 본다.

```bash
ros2 topic echo /srf/recycle/status --qos-durability transient_local
ros2 topic echo /srf/recycling/truth
ros2 service call /srf/recycle/stop std_srvs/srv/Trigger "{}"
```

- `/srf/recycle/status`: `state`, `phase`, `placed` 진행.
- `/srf/recycling/truth`: 시뮬레이터 진실값 `summary.correct/wrong/remaining`.
- `recycle` 액션 자체는 기본 브리지에 없다. 필요하면 `srf::ros2::Ros2Bridge`의
  action table을 확장한 별도 하네스가 필요하다.
