# Lv2_M-O_Assignment — 물류/공정 자동화 시나리오

[PA] Physical AI 1기 **프로젝트(3) 물류/공정 자동화 시나리오 구현** 저장소.

- 발제문: https://app.notion.com/p/teamsparta/3-4252dc3ef51480a1b27bf5191d5eae3e
- 팀 페이지: https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47
- 팀: **B팀_M-O** — 김현하(팀장), 김민식, 온창범

> **현재 상태: scaffold v0**
> 노션 발제문 기준으로 저장소 구조와 실행 골격만 잡은 상태입니다.
> 팀 미션·공통 맵·장비·허용 오차는 아직 확정되지 않아 `TODO`로 표시했습니다.
> 확정 전 평가를 시작하지 마세요. → [docs/decisions.md](docs/decisions.md)

## 1. 프로젝트 한눈에

실제 물류/제조 현장의 문제 하나를 골라, 단일 로봇으로 아래 공정을 **한 회차 안에** 연결한다.

```
작업 지시 + 손목 카메라
  → VLM 대상 선택 (정상/모호/부재)
  → RGB-D 3D 위치 + TF 변환
  → LiDAR 벽 감지 + 손목 카메라 visual servo 접근
  → IK 가능 거리에서 정지 → 세로 정렬 → 상단/목(top_neck) 그립
  → pick 후 검수
  → 수거함 접근 → place
  → 새 관측으로 배치·그리퍼 분리 확인
  → 회차 기록·지표·bag 재현
```

### 필수 범위

- VLM: 정상 선택, 모호·부재 시 **보류 + 후속 동작 차단**
- 3D 비전: 손목 카메라 기준 3D 위치 → 촬영 시각 TF로 로봇 좌표 변환
- 접근 제어: **Nav2 미사용** — LiDAR 벽 감지 + 손목 카메라 트래킹 + IK 거리 확인
- VLA: 접근·집기·놓기 중 **최소 1개**. 원출력 → 어댑터 변환 → 범위 검사 → 실물 실행/거부
- 그립: 세로 정렬 후 상단/목(top_neck)을 잡아 손목 카메라 가림 방지
- 검수: pick 후 손목 카메라로 라벨·자세·파지 확인
- 통합: 선택→위치→접근→집기→검수→place→재관측이 같은 회차 ID로 이어짐
- 지표: 자율 성공률, 사이클 타임, 처리량, 배치 오차
- 재현: ROS 2 bag의 저장된 출력으로 후속 판정 재계산

> ⚠️ 발제문에는 **SLAM·Nav2·장애물 대응**이 필수 범위(12점)로 적혀 있다.
> 현재 팀 전략은 접근 제어에 Nav2를 쓰지 않으므로, 첫 평가 전 튜터와 범위를 확인한다.
> → [docs/decisions.md](docs/decisions.md) 13번

### 예시 맵

- 2.4 × 2.0 m 폐배형 분리수거 미로 (예시 도면)
- 수거 1~3: 캔 / 종이팩 / 페트병
- 오른쪽 수거함: 캔 / 페트병 / 종이팩
- 상세: [docs/map/example_layout.md](docs/map/example_layout.md), [config/recycling_mission.yaml](config/recycling_mission.yaml)

### 일정

- 프로젝트 기간: **2026-12-02 ~ 2026-12-14** (9일, 하루 8시간)
- 코드 고정: **2026-12-13(일) 23:59까지 main에 반영된 커밋**
- 최종 시연·제출: **2026-12-14(월)**
- 마감 후 코드로 만든 실행 결과는 채점 제외

## 2. 저장소 구조

```
.
├── README.md
├── contributions.md              # 개인별 Issue·PR·리뷰·시험 링크
├── docker/                       # ROS 2 Lyrical 컨테이너 + compose 스모크 테스트
├── ai/                           # srf에서 가져온 AI 자산 (검출기 r4, VLA/VLM)
│   ├── detector/                 # r4 ONNX 추론 + HTTP 서버
│   ├── vla/                      # VLA 서버·학습 코드
│   └── assets/                   # 모델 (gitignore, scripts/fetch_ai_assets.sh)
├── config/
│   ├── mission.yaml              # 미션·임계값·재시도 설정
│   ├── recycling_mission.yaml    # 예시 맵 좌표·품목·수거함·접근 설정
│   └── vla_limits.yaml           # VLA 허용 범위·단위·좌표계
├── docs/
│   ├── mission.md                # 미션 명세서 v1-draft
│   ├── hardware.md               # Waffle MPX 실물 구성·프레임·인터페이스
│   ├── deployment_pi.md          # Pi 4 = 클라이언트, 모델 = PC
│   ├── architecture.md           # 시스템·상태·좌표계·토픽 설계
│   ├── test-plan.md              # 단위/전체 공정/재현 시험 계획
│   ├── checklist.md              # 평가표 ↔ 증빙 매핑
│   ├── decisions.md              # 미확정 결정 로그
│   ├── map/                      # 예시 맵·실물 배치 사진
│   └── tests/
│       └── rounds_template.csv   # 회차 기록 템플릿
├── scripts/
│   ├── calc_metrics.py           # 성공률·사이클 타임·처리량 계산
│   ├── test_calc_metrics.py
│   ├── fetch_ai_assets.sh        # srf AI 자산 복사
│   └── run_real_ai_sim.sh        # PC AI 서버 + Docker ROS 2 미션
├── ros2_ws/
│   └── src/
│       ├── project3_interfaces/  # 공용 msg
│       ├── mission_manager/      # 공정 상태머신
│       ├── perception/           # VLM 선택 + 3D 위치
│       ├── navigation/           # 지도·Nav2 설정 자리
│       ├── manipulation/         # 팔 접근·집기·놓기
│       ├── vla_bridge/           # VLA 출력 검사·변환·거부
│       └── project3_sim/         # 더미 로봇·시나리오 (Docker 테스트)
├── bags/                         # ros2 bag (용량 크면 외부 링크)
└── results/                      # 영상·로그·측정 원본 링크
```

> 발제문 규칙: 기존 저장소를 함께 쓰는 팀은 `project3/` 하위로 옮긴다.
> 이 저장소는 프로젝트 전용 신규 저장소라 루트를 사용한다.

## 3. 빠른 시작

### Docker로 바로 확인 (ROS 미설치 가능)

```bash
docker compose -f docker/compose.yaml up --build \
  --abort-on-container-exit --exit-code-from ros2
```

- ROS 2 Lyrical(우분투 26.04) 컨테이너에서 7개 패키지를 빌드한다.
- 상태머신 `start` → `state=SELECT`, VLA 검사 통과, VLM 안전 보류를 실제로 실행해 확인한다.
- 자세한 내용: [docker/README.md](docker/README.md)

### 더미 로봇 통합 시험

```bash
# 정상 완주 (더미)
docker compose -f docker/compose.yaml --profile sim run --rm sim

# 실제 AI (r4 + VLA): PC에서 AI 서버를 띄우고 실행
scripts/run_real_ai_sim.sh
```

### 실시간으로 보기 (맥 브라우저)

```bash
scripts/watch_mission.sh
# 브라우저: http://localhost:8097
```

- 손목 카메라, 2D 미로 맵/LiDAR/로봇 궤적, 미션 상태, VLA 명령,
  매니퓰레이터 관절각을 한 화면에서 본다.
- 뷰어는 미션 컨테이너와 분리돼 있어 미션이 끝나도 마지막 화면이 남는다.
- 포트가 겹치면 `VIEWER_PORT=8098 scripts/watch_mission.sh`처럼 바꾼다.
- **카메라 정직성:** 더미 모드는 URDF 관절 길이로 계산한 **운동학 렌더**이고,
  실제 AI 모드는 r4 테스트 프레임 리플레이다. Gazebo 같은 물리·광선 렌더링은 아니다.
- **place 확인:** 더미 모드는 place 접근에서 수거함을 카메라로 찾아 중심에 맞춘 뒤
  `place_confirmed=true`를 내고 검증을 통과한다. 실제 AI 경로는 아직 수거함 검출기가
  없어 map 좌표 fallback이다. 또한 확인 범위는 "올바른 수거함을 봤다"까지이며,
  물품이 통 안에 실제로 들어갔는지 depth/segmentation으로 확인하지는 않는다.

실제 AI 실행 구조는 [docs/deployment_pi.md](docs/deployment_pi.md):
**Pi 4는 모델을 돌리지 않고**, detector/VLA 서버는 PC에서 돌린다. Pi는 HTTP 클라이언트만 쓴다.

### srf engine → ROS 2 네이티브 전환

`srf_ros2_ws/`는 별도 C++ 엔진(`srf-recycling-ws/engine`)을 **srf 런타임 없이 ROS 2 네이티브로
재작성한 워크스페이스**다. 브리지/호환 레이어를 쓰지 않고 `rclcpp`, `tf2_ros`, Nav2, MoveIt 2,
`ros2_control` 인터페이스를 직접 쓴다.

```bash
cd srf_ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch recycling_bringup recycling.launch.py
ros2 run recycling_bringup recycle_goal.py all

# 하드웨어 없이 테스트 더블로 실행
ros2 launch recycling_sim sim.launch.py
ros2 run recycling_bringup recycle_goal.py can
```

- VLA `/act`는 필수(`require_vla=true`), 검출기는 `/detect` 필수.
- AI 서버는 별도 HTTP 프로세스다. 시뮬레이터는 `sim.launch.py`가 테스트 더블
  (`sim_detector`·`sim_vla`)을 같이 띄운다. 실기는 원본
  `srf-recycling-ws/tools/detect_server.py`·`tools/vla_server.py`를 쓰고,
  `recycling_bringup`에는 `detect_url`·`vla_url`만 넘긴다.
  시뮬레이터에서 실제 서버를 붙이려면 `start_sim_ai:=false`로 두면 된다.
- 분석·대응표: [srf_ros2_ws/ANALYSIS.md](srf_ros2_ws/ANALYSIS.md)
- 하드웨어/Nav2/MoveIt는 표준 ROS 2 스택을 전제로 한다. 실제 로봇 조합은 아직 미검증.

### ROS 2 워크스페이스 빌드 (Ubuntu 26.04 + ROS 2 Lyrical)

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

순수 Python 부분은 ROS 없이 시험할 수 있다.

```bash
python3 -m pytest \
  ros2_ws/src/mission_manager/test \
  ros2_ws/src/vla_bridge/test \
  scripts/test_calc_metrics.py
```

```bash
# 회차 CSV로 지표 계산
python3 scripts/calc_metrics.py docs/tests/rounds_example.csv
```

## 4. 패키지 역할

| 패키지 | 역할 | 상태 |
|---|---|---|
| `project3_interfaces` | `Selection`, `MissionStatus`, `VlaCommand` 메시지 | 골격 |
| `mission_manager` | 선택→위치→이동→조작→검증 상태머신 | 상태머신 + ROS 노드 골격 |
| `perception` | VLM 선택/보류, 3D 위치·TF 변환 | 안전 보류 스텁 |
| `perception` | 손목 카메라, VLM 선택, 3D 위치, r4 검출 클라이언트 | 검출 클라이언트 추가 |
| `navigation` | 공통 맵, Nav2 파라미터, launch 자리 | 발제문 증빙용 (현재 접근 미사용) |
| `manipulation` | 접근·집기·놓기, 배치 오차 측정 | 안전 실패 스텁 |
| `vla_bridge` | VLA 원출력 검사·단위 변환·범위 거부 | 검사기 구현 + 노드 |
| `project3_sim` | 더미 로봇, LiDAR raycast, 운동학 손목 카메라, 웹 뷰어, 접근 제어, 조작·검수 시나리오 | 구현 |

### AI 자산 (srf에서 복사)

- 검출기 r4: `ai/assets/detector/r4`, 스모크 `ai/detector/smoke_test.py`
- VLA v2 head + VLM v3: `ai/assets/vla/v2`, `ai/assets/vlm/v3`
- 대용량 자산은 gitignore. `scripts/fetch_ai_assets.sh`로 복사.
- ROS 2 검출 클라이언트:
  ```bash
  ros2 run perception detector_client --ros-args \
    -p detector_url:=http://127.0.0.1:8768/detect
  ```
- **실제 AI 전체 미션 검증 완료:** r4 검출 서버 + VLA 서버를 PC(맥)에서 띄우고
  Docker ROS 2 미션에서 can → paper → pet 3품목을 모두 처리한 뒤 시작 위치로 복귀.
  `rounds=3 state=DONE returned_home`. VLA `/act` pick/place 각 3회(총 6회, 456–574ms).
  시뮬레이션은 r4 test 프레임 리플레이 + 거리 기반 합성 depth를 쓴다.
- **Pi 4 배포:** 모델은 PC에서, Pi는 클라이언트만. [docs/deployment_pi.md](docs/deployment_pi.md)

스텁은 **모델/장비가 연결되지 않았을 때 기본적으로 보류 또는 실패**를 내도록 만들었다. 안전하게 파이프라인을 먼저 세우고, 이후 실제 모델을 붙인다.

## 5. 평가 요약 (팀 80 + 개인 20)

| 영역 | 배점 | 핵심 증빙 |
|---|---:|---|
| 맵·미션 설계 | 10 | 도면 버전, 회차별 시작 배치, 판정 조건, 오차 측정법 |
| 대상 판단 | 6 | 정상/모호/부재 유형별 3장면 이상, 최초 판단·차단 기록 |
| 3D 비전 | 6 | 원본 영상, 카메라/로봇 좌표, TF, 실측 오차 |
| 집기·놓기 | 8 | 파지·배치 영상, 그리퍼 분리 확인, 배치 오차 |
| SLAM | 4 | 지도 파일, 실측 거리 vs 지도 거리 |
| Nav 목표 주행 | 4 | 목표·계획 경로·실제 궤적·도착 로그 |
| 장애물 대응 | 4 | 정지·재계획·우회·재개 (별도 시험) |
| VLA 행동 실행 | 15 | 원출력·변환값·거부 사유·실물 실행 결과 |
| 공정 통합 | 8 | 같은 회차의 4단계 연결 로그 |
| 공정 지표 | 8 | 전체 시도 원본 + 계산식 |
| ROS 2 bag 재현 | 7 | bag·재생 명령·재계산 결과 대조 |
| 개인 (구현/시험/리뷰/설명) | 20 | PR, 회차 ID, 리뷰, 시스템 설명 링크 |

세부 기준은 [docs/checklist.md](docs/checklist.md) 참고.

## 6. 협업 규칙

- 모든 작업은 GitHub Issue → PR → 리뷰 → merge 순서.
- 같은 Issue의 **구현자와 검토자는 다르게** 지정한다.
- PR에는 변경 목적, 시험 회차 ID, 영상·로그 링크를 남긴다.
- 개인 기여는 [contributions.md](contributions.md)에 Issue·PR·리뷰·시험 링크로 기록한다.
- `main` 직접 push 금지. 평가 전 `v1` 기준을 고정한다.

## 7. 아직 확정되지 않은 것

- 공통 맵 추첨 결과·도면 버전
- 로봇/팔/카메라 모델, ROS 2 배포판
- 미션 물품·수거함·작업 지시 문구
- VLA 모델·출력 형식·허용 범위
- 배치 허용 오차·재시도 횟수·수동 개입 기준

→ [docs/decisions.md](docs/decisions.md)에서 담당·기한과 함께 확정한다.

## 8. 보안

비밀번호, API 키, 접속 토큰, 불필요한 개인정보를 코드·영상·로그·스크린샷에 남기지 않는다.
