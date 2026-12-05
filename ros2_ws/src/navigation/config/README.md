# Nav2 파라미터 자리

랩에서 제공하는 Nav2 파라미터를 복사한 뒤, 우리 로봇 기준으로 조정한다.
여기에는 아직 기본값을 넣지 않았다. 잘못된 기본값으로 주행하는 것보다
**명시적으로 실패하는 편이 안전**하기 때문이다.

## 필요한 파일

- `nav2_params.yaml` — Nav2 bringup용 파라미터
- `slam_params.yaml` — SLAM Toolbox용 (지도 생성 시)
- `nav2.rviz` — RViz 설정 (선택)

## 확인 항목

- [ ] 로봇 footprint / 반지름
- [ ] 최대 속도·가속도
- [ ] 라이다/카메라 토픽과 TF
- [ ] costmap 해상도·inflation 반경
- [ ] planner / controller 플러그인
- [ ] 장애물 정지 거리
- [ ] 도착 판정 tolerance

## 실행

```bash
ros2 launch navigation navigation.launch.py \
  params_file:=$(pwd)/ros2_ws/src/navigation/config/nav2_params.yaml \
  map:=$(pwd)/ros2_ws/src/navigation/maps/common_map_v1.yaml
```

## 지도 생성

```bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/path/to/slam_params.yaml
# 주행 후
ros2 run nav2_map_server map_saver_cli -f common_map_v1
```
