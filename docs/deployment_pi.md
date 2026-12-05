# Pi 4 배포 구조 — 모델은 PC에, 로봇은 클라이언트만

> 결론: **detector_server와 VLA 서버는 Pi 4에서 돌리지 않는다.**
> Pi는 ROS 2 미션·센서·팔 제어·HTTP 클라이언트만 돌리고,
> r4 검출기와 VLA/VLM은 같은 LAN의 **PC(또는 GPU PC)**에서 돌린다.

## 역할 분담

| 위치 | 실행 | 비고 |
|---|---|---|
| **Raspberry Pi 4** | ROS 2: `mission_manager`, `dummy_robot`(실기에서는 실제 로봇 드라이버), `perception/detector_client`, `vla_bridge/vla_client`, `approach_controller`, `manipulation`, 카메라/라이다/팔 드라이버 | 모델 추론 없음 |
| **PC / GPU PC** | `ai/detector/server.py` (r4), `ai/vla/server.py` (VLA v2 + VLM v3) | HTTP로 Pi에 응답 |
| **공유** | 같은 LAN, 포트 8770(detector)·8765(VLA) | Pi에서 PC IP로 접속 |

- `detector_server`는 **사용한다. 단 PC에서.** Pi에는 없다.
- Pi의 `detector_client`가 손목 카메라 color를 JPEG로 압축해 PC `/detect`로 보내고,
  bbox 결과를 받는다. depth는 Pi에 있으므로 bbox 중심 거리 계산은 Pi에서 한다.
- VLA는 pick 시점에 한 번만 호출한다. Pi가 color/depth/state를 PC `/act`로 보내고
  8×9 행동 청크를 받아 7축으로 검증·변환한다.

## Pi에서 실행할 것

```bash
# ROS 2 Lyrical 환경
source /opt/ros/lyrical/setup.bash
source ~/Lv2_M-O_Assignment/ros2_ws/install/setup.bash

# PC 주소를 넣는다
export PROJECT3_DETECTOR_URL=http://<PC-IP>:8770/detect
export PROJECT3_VLA_URL=http://<PC-IP>:8765/act

ros2 run perception detector_client --ros-args \
  -p detector_url:="$PROJECT3_DETECTOR_URL"
ros2 run vla_bridge vla_client --ros-args \
  -p vla_url:="$PROJECT3_VLA_URL"
```

- `perception`에는 `python3-numpy`, `python3-pil`만 필요하다.
- Pi에서 `onnxruntime`/`torch`를 설치하지 않는다.
- 카메라 영상은 `detector_client`의 `image_encoding:=jpeg`(기본)로 전송한다.

## PC에서 실행할 것

```bash
# 검출기 (r4, 25MB ONNX)
ai/.venv/bin/python ai/detector/server.py \
  --onnx ai/assets/detector/r4 --host 0.0.0.0 --port 8770

# VLA (v2 head + v3 VLM, torch/transformers 필요)
<vla-venv>/bin/python ai/vla/server.py \
  --onnx ai/assets/vla/v2/vla_head.onnx \
  --vlm ai/assets/vlm/v3 \
  --device auto --host 0.0.0.0 --port 8765
```

- `ai/assets`는 gitignore다. `scripts/fetch_ai_assets.sh`로 복사한다.
- VLA venv는 `ai/vla/requirements.txt`로 만든다. (torch/transformers가 커서 Pi에는 두지 않는다.)
- `vla_client`의 `instruction` 파라미터를 비워 두면 `/project3/instruction` 토픽의
  품목별 지시를 쓴다. 전체 미션에서는 비워 둔다.
- PC 방화벽에서 Pi가 8770/8765에 접근할 수 있게 한다.
- Docker 테스트에서는 `host.docker.internal`을 쓰지만, 실기에서는 **PC LAN IP**를 쓴다.

## 웹 뷰어 (시뮬레이션)

미션과 별도로 뷰어 컨테이너를 띄우면 맥 브라우저에서 상태를 볼 수 있다.

```bash
scripts/watch_mission.sh
# http://localhost:8097
```

- 더미 모드 카메라는 URDF 관절 길이로 계산한 **운동학 렌더**다.
  로봇/팔이 움직이면 시야도 같이 움직이지만, 물리 엔진은 아니다.
- 실제 AI 모드 카메라는 r4 테스트 프레임 리플레이다.
- 더미 모드 place는 수거함을 카메라로 확인한 뒤 검증한다. 실제 AI 경로의 수거함
  검출은 아직 없어 map 좌표 fallback이며, 물품이 통에 들어갔는지까지는 확인하지 않는다.
- 실기 Pi에서는 아직 검증하지 않았다.

## 검증 상태

- 2026-12-05: Docker ROS 2 미션에서 r4 검출 서버 + VLA 서버를 PC(맥)에서 띄우고
  can → paper → pet 3품목 전체 공정 + 시작 위치 복귀 완주.
  `rounds=3 state=DONE returned_home` 확인.
  - 검출기 `/detect` 1400+회, VLA `/act` 6회(pick/place × 3, 456–574ms, 8×9 chunk).
  - 시뮬레이션 카메라는 r4 test 프레임 리플레이 + 거리 기반 합성 depth다.
- 실제 Pi 4·실물 팔·실제 네트워크에서의 지연/대역폭은 아직 미검증.

## Pi에서 detector를 꼭 돌려야 한다면

r4 ONNX는 25MB라 Pi 4 CPU에서도 가능성은 있다. 다만 ROS 2 Lyrical의 Python 버전과
`onnxruntime` wheel 호환이 문제가 될 수 있고, 팔·카메라·주행과 CPU를 나눠 써야 한다.
권장하지 않는다. PC sidecar가 안정적이다.
