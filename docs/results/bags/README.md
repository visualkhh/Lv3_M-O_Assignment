# docs/results/bags — ROS 2 bag 목록

bag 본체(`*.mcap`)는 크기 때문에 git에 넣지 않는다(.gitignore). [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)에 올리고 여기에는 텍스트만 둔다.
녹화 · 재생 절차: [../../04_bag_replay.md](../../04_bag_replay.md) · [이슈 #5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5)

폴더: `docs/results/bags/<회차 ID>/bag_info.txt` (`ros2 bag info` 결과)

| 회차 ID | bag 링크 | 녹화한 사람 | 토픽 · 시간 설정 | 재생 명령 | 재현한 사람 |
|---|---|---|---|---|---|
| [E-20261213-R1](../rounds/E-20261213-R1/links.md) | `mission_20261213T145123` ([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | 온창범 | 영상 0장(압축 영상 토픽 미발행, 아래) · 그 밖의 §3 토픽, [bag_info](E-20261213-R1/bag_info.txt) | `ros2 bag play <bag> --clock` | 김민식 |
| [E-20261213-R2](../rounds/E-20261213-R2/links.md) | `mission_20261213T151215` ([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | 온창범 | 영상 0장(압축 영상 토픽 미발행, 아래) · 그 밖의 §3 토픽, [bag_info](E-20261213-R2/bag_info.txt) | `ros2 bag play <bag> --clock` | 김민식 |
| [E-20261213-R3](../rounds/E-20261213-R3/links.md) | `mission_20261213T163305` ([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | 온창범 | 영상 0장(압축 영상 토픽 미발행, 아래) · 그 밖의 §3 토픽, [bag_info](E-20261213-R3/bag_info.txt) | `ros2 bag play <bag> --clock` | 김민식 |
| [E-20261213-R4](../rounds/E-20261213-R4/links.md) | `mission_20261213T173559` ([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | 온창범 | 영상 0장(압축 영상 토픽 미발행, 아래) · 그 밖의 §3 토픽, [bag_info](E-20261213-R4/bag_info.txt) | `ros2 bag play <bag> --clock` | 김민식 |
| [E-20261213-R3V2](../rounds/E-20261213-R3V2/links.md) | `mission_20261213T161845` ([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | 온창범 | 영상 0장(압축 영상 토픽 미발행, 아래) · 그 밖의 §3 토픽, [bag_info](E-20261213-R3V2/bag_info.txt) · 무효 | `ros2 bag play <bag> --clock` | 김민식 |
| [E-20261213-R4V](../rounds/E-20261213-R4V/links.md) | `mission_20261213T170807` ([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | 온창범 | 영상 0장(압축 영상 토픽 미발행, 아래) · 그 밖의 §3 토픽, [bag_info](E-20261213-R4V/bag_info.txt) · 무효 | `ros2 bag play <bag> --clock` | 김민식 |

- 위 bag은 모두 `mission_all.sh bag`(2026-12-12 설치, [04 §3-1](../../04_bag_replay.md#3-1-미션과-같이-녹화-권장-mission_allsh-bag))으로 실물 평가 회차와 함께 녹화했다. 본체(`*.mcap`)는 팀 노션 회차 페이지에 올리고 "bag 링크" 칸에 그 링크를 적는다([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)). 재생 · 재계산은 김민식이 했고 원 회차와 일치했다(2026-12-13, [04 §5](../../04_bag_replay.md#5-재현-결과표), [이슈 #5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5)).

- 모든 회차 bag에는 카메라 영상이 0장이다. Pi에 `compressed_image_transport`가 없어 `/camera/color/image_raw/compressed`가 발행되지 않았고, 녹화용 15 fps 변환 노드 입력이 없었다. 다른 토픽(odom · scan · tf · joint_states · /robot_task · /mission/event 등)은 있다. 로봇 단계 사진은 각 회차 폴더 `photos/`.
- E-20261213-R3V2(무효, 회차 중 손으로 옮김) bag은 녹화기가 정상 마감되지 않아 `ros2 bag reindex`로 메타데이터를 복구했고, 16:24:55 뒤는 없다.
- E-20261213-R3V(무효, 배터리 소진)는 bag을 지웠다.
