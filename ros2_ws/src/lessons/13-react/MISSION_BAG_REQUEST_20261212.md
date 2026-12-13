# MISSION-BAG-01 — 미션 실행에 bag 녹화 선택 붙이기 (Lv3 요청, 2026-12-12)

## 사용자 원문
- "발제 내용에서 말한 bag가 필요합니다. 테스트중 나온 bag를 저장해주세요 라고 해."
- "너가 내게 출력한 추가로 만들어야하는것들 내가 실물 미션 돌릴때 같이 만들어지도록 해줘. 미션 실행에 bag녹화 붙이기와 붙이지 않기 모두 존재하게 해야지."
- 근거: 팀 이슈 #5, 팀 PR #7 `docs/04_bag_replay.md`(평가 회차 녹화 토픽 목록).

## 현재 상태
- 프로젝트 3 실물 bag는 0개다.
  - PC에는 dataset_rec_v1 모의 bag과 8월 시뮬 `~/test1`만 있다.
  - Pi에도 bag가 없다.
- 지금까지 남은 회차 기록은 JSON·사진뿐이다.

## 바꾸는 것 (후보: `artifacts/mission_bag_v1/`)

| 파일 | SHA256 앞 8 | 내용 |
|---|---|---|
| `mission_all.sh` | 9413d980 | 원본 940402f7 + 인자 `bag`. 아래 참고 |
| `mission_event_pub.py` (새 파일) | 5c03ba5a | 미션 사건 발행기. 아래 참고 |
| `test_mission_bag.sh` | 57970563 | 모의 도메인 78 시험. 아래 참고 |

**`mission_all.sh`**
- 인자 `bag`이 없으면 지금과 같다. pi 역할(펴기·launch)은 바이트까지 같다.
- 쓰는 법: `bash mission_all.sh bag` 또는 `bash mission_all.sh voice bag`.
- `bag`을 주면 5번 탭 `bag_rec`가 열린다.
  - 1번 탭이 준비되고 `/joint_states`가 보이면 PC에서 녹화를 시작한다. 명령은 `ros2 bag record -s mcap --disable-keyboard-controls --topics …`이다.
  - 녹화 토픽은 docs/04 목록에 `/mission/event`를 더한 것이다. 깊이 영상은 `P3_BAG_DEPTH=1`일 때만 넣는다(기본 끔).
  - 4번 탭이 끝나거나(q) 5번 탭에서 Ctrl+C를 누르면 멈춘다.
  - 끝나면 같은 폴더에 다음을 모은다.
    - `bag_info.txt`, `README_bag.txt`
    - `records/`: 새 talk.jsonl·mission.jsonl, Pi `p3_demo_search/reports`의 pick·console. Pi는 scp로 읽기만 한다.
    - 주요 토픽 개수와, 0개인 토픽에 대한 경고.

**`mission_event_pub.py`**
- 시작 뒤 새로 생기거나 늘어난 줄을 그대로 `/mission/event`(std_msgs/String)로 낸다.
  - 대상 파일: `artifacts/llm_mission/*/talk.jsonl`(지시 원문·LLM 출력)과 `artifacts/mission_run_v2/*/mission.jsonl`(명령·종료 코드).
  - QoS: reliable + transient_local, 깊이 1000.
- 로봇 명령은 발행하지 않는다(`/cmd_vel`·`/robot_task`·팔 0).
- llm_mission과 mission_run 코드는 바꾸지 않는다. 미션 판단이나 동작은 bag 유무와 상관없이 같다.

**`test_mission_bag.sh` 결과: PASS**
- bag 폴더, records, 사건 4개가 순서대로 들어갔다(bag_start, talk, mission end, summary).
- 시작 전 기록은 빠졌다. 반쯤 쓴 줄은 다 쓴 뒤에 들어갔다.
- 남은 프로세스는 0개였다.
- 인자 처리(`""`, `bag`, `voice bag`, 모르는 인자)도 확인했다.

## 시험 중 발견해 고친 것
1. Lyrical `ros2 bag record`는 위치 인자로 준 토픽을 거부한다(unrecognized arguments). 그래서 `--topics`를 붙였다.
   - PR #7 docs/04 §3의 명령은 위치 인자 형식이라 그대로 치면 실패한다. 팀에 알릴 것.
2. 비대화형 bash에서 `&`로 띄운 자식은 SIGINT를 무시해, INT로는 녹화기가 멈추지 않았다. 그래서 SIGTERM으로 바꿨다.
   - rosbag2는 TERM을 받아도 mcap과 metadata를 정상적으로 닫는 것을 시험으로 확인했다.

## 위험 · 모르는 것
- PC가 `/camera/color/image_raw/compressed`를 구독하면 Pi가 JPEG 압축을 시작한다.
  - Pi CPU가 늘 수 있다(CPU-GUARD 이력). 컬러 640×360 30 fps이고, 실물 수치는 아직 모른다.
  - 깊이 PNG는 부하가 더 커서 기본에서 뺐다.
- launch에 압축 토픽이 실제로 있는지는 아직 확인하지 않았다. 녹화 장치는 모의로만 시험했다.
  - 첫 실물 회차에서 5번 탭에 표시되는 카메라 개수가 0이면 보고한다.
- 카메라는 30 fps 그대로 둔다. bag 유무에 따라 search_spin 입력이 달라지지 않게 하려는 것이다. 팀 규격 15 fps 녹화는 쓰지 않는다.
- 디스크: PC `~/bags`. 남은 공간은 시작할 때 표시만 하고 막지 않는다.

## 설치 (승인 뒤)
- 사본 두 개를 `lessons/13-react/mission_run_v2/`에 넣는다: `mission_all.sh`, `mission_event_pub.py`.
- 원본은 `artifacts/mission_bag_v1/mission_all.sh.orig_940402f7`에 남긴다.
- Pi 설치는 없다.
- 명령서 MISSION_RUN_V2_COMMANDS 맨 위에 `bag` 사용법을 추가한다.

## 질문
- Q1: 이 범위로 설치해도 되는가?
- Q2: 첫 bag 회차의 보고 항목은 bag_info 토픽 개수와 Pi CPU(top 1회)로 충분한가?
