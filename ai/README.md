# ai — 분리수거 AI 자산

`srf-recycling-ws`(별도 프로젝트)의 **AI 자산만** 복사해 우리 구조에 맞춘 디렉터리다.
srf 저장소는 수정하지 않는다.

```
ai/
├── assets/                 # gitignore — scripts/fetch_ai_assets.sh 로 복사
│   ├── detector/r4/        # 검출기 ONNX (25MB)
│   ├── vla/v2/             # VLA head ONNX (2.1MB)
│   └── vlm/v3/             # SmolVLM2 특징 추출기 (978MB)
├── datasets/
│   ├── README.md
│   └── detector_r4 -> srf 데이터셋 symlink (gitignore)
├── detector/
│   ├── detector.py         # r4 ONNX 추론 (CenterNet 식)
│   ├── server.py           # HTTP /detect (:8768)
│   ├── smoke_test.py       # 샘플 4장 검출 테스트
│   ├── samples/            # r4 test에서 물체 보이는 프레임
│   ├── devices.py
│   └── requirements.txt
└── vla/
    ├── server.py           # HTTP /act (:8765)
    ├── data.py, features.py, train.py, evaluate.py, export_onnx.py
    ├── smol.py, devices.py, report.py
    ├── README.md
    └── requirements.txt
```

## 빠른 확인

```bash
# 자산이 없으면 srf에서 복사 (srf는 읽기만)
scripts/fetch_ai_assets.sh

# 검출기 스모크 (r4)
python3 -m venv ai/.venv
ai/.venv/bin/pip install -r ai/detector/requirements.txt
ai/.venv/bin/python ai/detector/smoke_test.py
```

## ROS 2 연결

```bash
# 검출기 서버 (별도 프로세스)
ai/.venv/bin/python ai/detector/server.py \
  --onnx ai/assets/detector/r4 --host 0.0.0.0 --port 8768

# ROS 2 클라이언트
ros2 run perception detector_client --ros-args \
  -p detector_url:=http://127.0.0.1:8768/detect
```

검출기 클라이언트는 손목 카메라 color/depth를 받아 `/project3/target_detection`을
발행한다. bbox 중심·폭과 깊이 거리, `grasp_part=top_neck`을 포함한다.

## 현재 검증 상태

| 자산 | 상태 |
|---|---|
| r4 검출기 | **검증됨** — r4 test 샘플 4장에서 pet/paper/obstacle/bin/tag 검출 |
| r4 HTTP 서버 | **검증됨** — `/detect` 40+회, 12~22ms |
| VLA v2 head | `/act` 8×9 청크 반환 확인 (588ms, PC CPU) |
| VLM v3 | 978MB 복사 완료, VLA 특징 추출기로 사용 |
| r4 데이터셋 | symlink로 연결 (2.2GB, gitignore) |
| ROS 2 실제 AI 미션 | **pet 1개 완주 `DONE/VERIFIED`** (Docker ROS 2 + PC AI 서버) |

> **Pi 4 배포:** 모델은 Pi에서 돌리지 않는다. detector/VLA 서버는 PC에서 돌리고
> Pi는 HTTP 클라이언트만 쓴다. [../docs/deployment_pi.md](../docs/deployment_pi.md)

## 하지 않는 것

- srf 리사이클러 미션 코드(`engine/nodes/recycler`)는 가져오지 않는다.
- srf 시뮬레이터/웹/서버 코드는 가져오지 않는다.
- 우리 ROS 2 미션은 `Lv2_M-O_Assignment/ros2_ws`에서 계속 관리한다.
