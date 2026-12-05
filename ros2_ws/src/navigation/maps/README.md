# 지도 파일

추첨된 공통 맵으로 생성한 SLAM 지도를 버전별로 보관한다.

```
maps/
├── common_map_v1.yaml
├── common_map_v1.pgm
└── README.md
```

## 규칙

- 지도 파일명에 버전을 표시한다.
- `ros2 bag`/SLAM 실행 로그와 지도 생성 명령을 함께 남긴다.
- 같은 기준점 사이의 **실측 거리 vs 지도 거리**를 `docs/test-plan.md` §4에 기록한다.
- 지도 해상도·원점·좌표계를 README에 적는다.

## TODO

- [ ] 공통 맵 추첨 결과 반영
- [ ] SLAM 지도 생성·저장
- [ ] 실측 비교 2개 이상
- [ ] Nav2 파라미터와 함께 검증
