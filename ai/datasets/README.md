# AI 학습 데이터

대용량이라 git에 넣지 않는다.

## detector r4

- 원본: `srf-recycling-ws/artifacts/datasets/detector/r4` (2.2GB)
- 우리 프로젝트: `ai/datasets/detector_r4` symlink
- 구성:
  - `train/images/`, `val/images/`, `test/images/`
  - 각 split의 `labels.jsonl` — 이미지, 카메라 보정, 물체 bbox, scene, truth
- 샘플 4장은 `ai/detector/samples/`에 복사해 검출기 스모크 테스트에 쓴다.

## VLA 데이터

VLA 학습은 `srf-recycling-ws/artifacts/datasets/vla`의 에피소드 데이터가 필요하다.
현재 우리 프로젝트에는 복사하지 않았다. 필요하면:

```bash
ln -s /path/to/srf-recycling-ws/artifacts/datasets/vla ai/datasets/vla
```

VLA 학습 코드는 `ai/vla/`에 있고, 데이터 경로를 우리 구조에 맞게 넘겨 실행한다.

## 실제 로봇 데이터

TODO: 실제 손목 D435로 수집한 학습·평가 데이터를 `ai/datasets/real/`에 추가한다.
