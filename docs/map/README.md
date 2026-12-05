# 공통 맵 자료

예시 도면 해설: [example_layout.md](example_layout.md)
설정 파일: [../../config/recycling_mission.yaml](../../config/recycling_mission.yaml)

이 디렉터리에 아래 자료를 버전별로 보관한다.

```
docs/map/
├── README.md
├── selected/                 # 추첨된 공통 맵
│   ├── drawing_v1.pdf        # 도면 (버전 표시)
│   ├── site_photo_*.jpg      # 실제 경기장 배치 사진
│   └── zones.md              # 팀별 공정 구역 표시
└── candidates/               # 팀 후보 맵 (제출용)
```

## 기록 규칙

- 도면 파일명에 버전을 표시한다: `drawing_v1.pdf`, `drawing_v2.pdf`
- 실제 배치 사진은 촬영 날짜와 방향을 남긴다.
- 추첨 후에는 **선정된 맵**만 최종 시연에 사용한다.
- 좁은 통로를 넓히는 등 공통 맵을 임의로 바꾸지 않는다. 변경이 필요하면 튜터에게 알린다.
- 팀별 공정 구역(출발, 작업대, 수거함)을 도면 사본에 표시한다.

## SLAM 비교

- 같은 기준점 사이의 **실측 거리**와 **지도상 거리**를 같은 단위로 기록한다.
- 측정 위치를 지도에 표시한다.
- 결과는 [../test-plan.md](../test-plan.md) §4 표에 기록한다.

## TODO

- [ ] 추첨된 공통 맵 버전 기록
- [ ] 실제 배치 사진 첨부
- [ ] 팀 공정 구역 표시
- [ ] 실측 기준점 2개 이상 선정
