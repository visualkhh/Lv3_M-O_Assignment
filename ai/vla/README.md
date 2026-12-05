# ai/vla — VLA 행동 헤드

`srf-recycling-ws`의 **VLA 학습 코드·서버·모델 자산**을 우리 구조로 가져왔다.
srf 저장소는 수정하지 않는다.

## 자산

| 경로 | 내용 |
|---|---|
| `ai/assets/vla/v2/vla_head.onnx` | VLA 행동 헤드 (ONNX, 2.1MB) |
| `ai/assets/vla/v2/vla_head.json` | 상태 29 / 행동 9 / chunk 8 메타데이터 |
| `ai/assets/vlm/v3/` | SmolVLM2-500M 기반 특징 추출기 (978MB) |
| `ai/assets/vlm/hf-cache/` | Hugging Face 캐시 (필요 시) |

- 행동 9축: `v, w, j1, j2, j3, j4, gripper, buzzer, arm_speed`
- 우리 `vla_bridge`의 7축(`v,w,j1-4,gripper`)으로 변환할 때 `buzzer, arm_speed`를
  분리·검증한다.
- **검증:** `/act`에 샘플 이미지 + 더미 깊이/상태를 넣어 **8스텝 × 9축** 행동 청크가
  반환되는 것까지 확인했다. 다만 v2 헤드가 v3 VLM 특징에 대해 **정책 품질**이
  검증된 것은 아니다. 실사용 전에 `ai/vla` 학습 코드로 재학습·평가한다.

## 설치

```bash
python3 -m venv ai/.venv
ai/.venv/bin/pip install -r ai/vla/requirements.txt
```

## 서버

```bash
ai/.venv/bin/python ai/vla/server.py \
  --onnx ai/assets/vla/v2/vla_head.onnx \
  --vlm ai/assets/vlm/v3 \
  --device auto --host 0.0.0.0 --port 8765
```

- **Pi 4에서는 실행하지 않는다.** VLA/VLM은 PC/GPU PC에서만 돈다.
- Pi의 `vla_bridge/vla_client`가 `/act`를 HTTP로 호출한다.
  [../../docs/deployment_pi.md](../../docs/deployment_pi.md)
- `GET /health`
- `POST /act` — 관측(이미지·깊이·상태) → 8스텝 행동 chunk
- `POST /model` — `ai/assets/vla/*` 폴더 교체

## 학습 코드

`data.py`, `features.py`, `train.py`, `evaluate.py`, `export_onnx.py`, `smol.py`,
`devices.py`, `report.py`를 함께 가져왔다. 원본 srf 학습 스크립트의 데이터 경로는
`srf-recycling-ws/artifacts/datasets/vla`를 가리키므로, 우리 데이터 경로로 바꿔
실행한다.

## 한계

- VLA는 무겁다(978MB VLM + torch). Docker ROS 2 이미지가 아니라 별도 AI 환경에서
  띄우는 것을 권장한다.
- v2 헤드 ↔ v3 VLM 호환성 검증 전에는 미션 판단에 쓰지 않는다.
- 검출기(r4)는 검증됐지만, VLA는 아직 실측 검증 전이다.
