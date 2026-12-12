# docs/results/bags — ROS 2 bag 목록

bag 본체(`*.mcap`)는 크기 때문에 git에 넣지 않는다(.gitignore). 외부 저장소에 올리고 여기에는 텍스트만 둔다.
녹화 · 재생 절차: [../../04_bag_replay.md](../../04_bag_replay.md) · [이슈 #5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5)

폴더: `docs/results/bags/<회차 ID>/bag_info.txt` (`ros2 bag info` 결과)

| 회차 ID | bag 링크 | 녹화한 사람 | 토픽 · 시간 설정 | 재생 명령 | 재현한 사람 |
|---|---|---|---|---|---|
| (녹화 후 기입) | | 온창범 | §3 토픽 전체, `--clock` | `ros2 bag play <bag> --clock` | 김민식 |

TODO(온창범): `mission_all.sh bag`(2026-12-12 설치, [04 §3-1](../../04_bag_replay.md#3-1-미션과-같이-녹화-권장-mission_allsh-bag))으로 실물 평가 회차 bag을 녹화해 GitHub Release에 올리고 위 표 · `<회차 ID>/bag_info.txt`를 채운다. 그다음 김민식이 재생 · 재계산한다([이슈 #5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5)).
