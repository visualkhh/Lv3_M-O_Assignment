# ai/detector — r4 검출기

`srf-recycling-ws`의 **검출기 모델(r4)과 추론 코드만** 우리 구조로 가져왔다.
srf 저장소는 수정하지 않는다.

## 자산

| 경로 | 내용 |
|---|---|
| `ai/assets/detector/r4/detector.onnx` | ONNX 모델 (추론용) |
| `ai/assets/detector/r4/detector.onnx.data` | 가중치 |
| `ai/assets/detector/r4/detector.pt` | PyTorch 체크포인트 (재학습·참고) |
| `ai/assets/detector/r4/classes.json` | 17개 클래스, 입력 384×288 |
| `ai/detector/samples/` | r4 test에서 물체가 보이는 프레임 4장 + labels.jsonl |

대용량 자산은 git에 넣지 않는다. `scripts/fetch_ai_assets.sh`로 srf에서 복사한다.

## 설치

```bash
python3 -m venv ai/.venv
ai/.venv/bin/pip install -r ai/detector/requirements.txt
```

## 스모크 테스트

```bash
ai/.venv/bin/python ai/detector/smoke_test.py
```

기대: 샘플마다 `pet`/`paper`/`obstacle`/`bin`/`tag` 중 하나 이상 검출.

## HTTP 서버

```bash
ai/.venv/bin/python ai/detector/server.py \
  --onnx ai/assets/detector/r4 \
  --host 0.0.0.0 --port 8768
```

- `GET /health` → 모델/장치
- `POST /detect` → `{"image_b64","encoding","width","height"}` →
  `{"ok":true,"objects":[{"category","label","bbox"(0~1000)}],"tags":[...]}`
- `POST /model` → `{"name":"r4"}`

## ROS 2 연결

```bash
ros2 run perception detector_client --ros-args \
  -p detector_url:=http://127.0.0.1:8768/detect
```

- 구독: `/camera/color/image_raw`, `/camera/depth/image_rect_raw`,
  `/camera/color/camera_info`, `/project3/approach_goal`
- 발행: `/project3/target_detection` (`TargetDetection`)
- bbox 중심 → `center_x_norm`, bbox 폭 → `bbox_width_norm`,
  깊이 중심값 → `distance_m`.
- 그립 부위는 `top_neck`으로 표시한다.
- **Pi 4 배포**: 검출기 서버는 PC에서 돌린다. Pi의 `detector_client`는 color를
  JPEG(`image_encoding:=jpeg`, 기본)로 압축해 PC로 보내고, depth는 Pi에서 처리한다.
  [../../docs/deployment_pi.md](../../docs/deployment_pi.md)

## 한계

- r4 모델은 srf 시뮬레이터 데이터로 학습됐다. 실제 손목 D435의 배경·조명·렌즈 차이로
  성능이 떨어질 수 있다. 실제 데이터로 재학습·평가가 필요하다.
- 검출기 서버는 별도 프로세스다. ROS 2 노드는 HTTP로 호출한다.
