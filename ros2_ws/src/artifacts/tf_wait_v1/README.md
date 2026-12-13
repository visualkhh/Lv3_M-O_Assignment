# TF-WAIT-01 후보(12-13 23:5x, 미설치·Lv3 검토 전·실물 0)
- 원인: 11회차 run 233650 — 처음 보기 `--move` 시작에서 link1 TF를 0.5 s 한 번만 조회 → Pi 막 켠 뒤(부하 7.2) LookupException으로 종료 1(바퀴·팔 0).
- 후보: search_spin **44c0d263** = Pi 설치본 f5fe6508 + 그 줄만 5 s까지 다시 조회(spin 0.1), 넘으면 done(2). 5 s는 Claude 제안값.
- 남은 일(Lv3 지시): 가짜 시험(TF 늦게 옴 → 통과, 5 s 넘음 → done(2)·바퀴 0)·회귀 한 줄·TF-START-01(라이다 TF 5 s)과 같은 방식인지 비교 → 요청 → 승인 뒤 설치. 지금 Pi는 f5fe6508.
- 같이 본 것: 같은 회차 YOLO '2 s 안에 응답 없음'은 PC 노드 12 ms 응답인데 PC↔Pi ping .52~.69 s(bag 영상 약 13 Mbit/s로 무선 포화 추정). 대책 (a) bag 영상 fps·해상도 낮춤 (b) Pi 로컬 저장 뒤 복사 (c) YOLO 대기 늘림 — 사용자 결정 전, 코드 0.
