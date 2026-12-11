# VLA-V1-TEAM prereg v5 (12-11 저녁) — v4 + 자료 범위 넓힘(여러 로봇·누운 물품)

> v4(`VLA_V1_TEAM_PREREG_v4_20261211.md`, prereg.json 5b83ee2a, 코드 `vla_v1_team_v4.py` dce93f4d) 위에 아래 ①~④만 바꾼다. v4·v3 본문은 그대로 유효하고 원문 보존한다(SHA를 v5 prereg.json에 고정).
> 코드 `lessons/13-react/vla_v1_team_v5.py`, 시험 `tests/test_vla_v1_team_v5.py`, 출력 `artifacts/vla_v1_team_v5`(새 폴더). v4 파일·폴더는 손대지 않는다.
> **v4는 실행하지 않고 v5로 대체한다**(holdout은 v5에서 한 번만 씀). v4 labels·extract·fit은 아직 한 번도 안 돌렸다.

## 0. 왜 새로 하나 (사용자 12-11)
- "내 로봇과 정책이 팀 정책으로 채택 … 캔 교사는 내가 하고 다른 두개는 다른 팀원이 하나씩" → 팀원 로봇이 모은 페트·종이팩 자료를 같이 학습해야 한다.
- 자동 교사는 세운 물품을 못 찾으면 누운 물품을 집는다(`approach_lying/`). v4는 `approach/`만 읽었다.
- "학습계획 새로하고 검토받아놔. 내가 자료 받고 학습하라고 알려줄게" → 실행은 사용자 알림 뒤.

## 1. v4에서 바뀐 것 (이것뿐)
| # | v4 | v5 | 이유 |
|---|---|---|---|
| ① 로봇 | 이 PC 자료 `artifacts/auto_teach_data`만, 팔 영점은 로봇 23 값 고정 | 이 PC 자료(로봇 이름 `r23`) + 팀원 자료 `artifacts/auto_teach_data_team/<로봇>/<세션>/ep_*/`. 팀원 로봇 관절은 그 폴더의 `capture_profile.json`(그 로봇 Pi `~/p3_capture_runtime_v13l/capture_profile.json` 그대로) `offsets`로 논리각 변환. 파일이 없거나 4개 숫자가 아니면 **그 로봇 회차 전부 안 씀**(사유 기록). 팀 폴더 이름 `r23` 거부 | 로봇마다 모터 영점이 다르면 관절 입력이 틀어짐. 팀 명령서가 영점을 로봇 23 값으로 복사해 갔으므로, 요약에 "이 PC 영점과 같은지"를 표시해 보고 |
| ② 누운 물품 | `approach/`만 | `approach_lying/`도 읽음(폴더 이름과 episode.json `orientation`이 다르면 안 씀). 입력에 세움/누움 2칸(397 → 399) | 자동 교사가 누운 물품도 모음 |
| ③ holdout | 물품별 시각 순 마지막 20 %(올림) | **칸 = (로봇, 물품, 세움/누움)** 별 시각 순 마지막 20 %(올림). **칸 회차가 1개면 holdout 0**(학습에만) | 로봇마다 시각이 섞여 물품별로만 자르면 마지막에 돌린 로봇만 holdout이 됨. 1회차 칸을 통째로 holdout에 넣지 않으려고 |
| ④ 보고 | 단계별 판정 | 판정 규칙·지표·기준선은 v4 그대로(단계마다 전체 holdout 1회). 추가로 holdout 칸별 step1 지표(model·b1·b2)를 **기술 통계로만** 보고(판정 아님), 학습에 들어간 칸 목록 | 여러 로봇·물품이 섞여 어디가 약한지 보려고. 칸별 비교는 회차가 적어 판단 근거로 쓰지 않음 |

- 그 밖(성공 회차만·better() 동률 false·MIN_EP 20·MIN_HOLD 4·HOLD_FRAC .2·HIST 10·CHUNK 5·PCA 32·α 후보·CV 5겹·BETTER .10·자르기·GAP 1.5 s·AGE .5 s·단계·라벨·기준선·속도 묶음 고르기·모델 SmolVLM2 고정)은 v4 그대로. 시험이 v5 상수 = v4 상수 + 새 칸만임을 확인한다.
- 모르는 물품 이름(ITEMS 밖)은 안 씀(사유 기록).
- **영점 규칙(Lv3 V5-01 Q3, 고정 전 결정):** 팀원 `offsets`가 r23 값과 똑같으면 그 로봇 폴더에 `zero_check.json` = `{"measured_on_this_robot": true, "date": "YYYY-MM-DD"}`가 있을 때만 쓴다. 없거나 날짜 형식이 틀리면 그 로봇 회차는 안 쓴다(사유 기록). 사용자 12-11: "영점은 알아서 맞추겠지. 팀원 영점 포함해서 값달라고 Issue 올리는 명령어 줘" → 팀원에게 이슈로 영점 값·확인을 요청한다.
- **보고 문구(Lv3 Q2):** holdout 회차는 학습 회차와 같은 로봇에서 나온다 → 다른 로봇으로의 일반화는 평가하지 않는다(results.json `generalization_note`).

## 2. 지금 상태 (고정 전 확인, `status`만 — 파일 안 씀)
- 이 PC 자료 성공 회차 20(전부 `r23|coke250|standing`), 실패·누움 실패 20은 사유 'success not true'. 누운 성공 회차 0. 팀원 자료 0.
- 단계별 끝까지 간 회차: search·approach `search_spin|2` 16·`|1` 3 → 아직 최소 20 미달. 이 수 말고 결과(지표)는 본 것 없음.

## 3. 팀원 자료 받는 법
1. 팀원 PC의 `<clone>/ros2_ws/src/artifacts/auto_teach_data/<세션>/` 전체 + 그 로봇 Pi의 `~/arm_poses.json`(실제 영점 원본) + (영점이 r23 값과 같으면) `zero_check.json`을 받는다.
2. 이 PC `artifacts/auto_teach_data_team/<로봇 이름>/`에 `<세션>/`들과 `arm_poses.json`을 둔다(없으면 `capture_profile.json` offsets, 둘 다 있으면 같아야 함 — 다르면 그 로봇 안 씀). 로봇 이름은 팀원 로봇 번호(예: `r24`), `r23` 금지.
3. `status`로 로봇·칸·안 쓰는 회차 사유를 확인한다.

## 4. 실행 순서
1. 지금: 코드·가짜 시험(31 PASS)·`status` → Lv3 → 승인 뒤 `prereg` 모드 1회(artifacts/vla_v1_team_v5/prereg.json) = 고정.
2. 사용자가 "학습하라"고 알리면: `status` → 단계 하나라도 최소 조건을 채우면 labels → extract(GPU 혼자일 때) → fit 각 1회 → Lv3·사용자 보고.
3. 각 명령은 `systemd-run --user --scope -q -p MemoryMax=4G -- …`로 감싼다. 다운로드 0.

## 5. 기준 변경 규칙 (v4 §3 그대로)
결과 뒤에 기준을 바꾸면 "결과 뒤 변경 + 이유"로 적고 원래 기준 결과도 함께 보고한다. 사실과 다른 문구는 쓰지 않는다.

## §6 결과 전 변경 (12-11 저녁, 학습·labels 실행 0회)
- 영점 원본을 `capture_profile.json` → **`arm_poses.json`**(`[_j1_front, *_offsets]`)로 바꿈. 이유: Pi의 launch·search_spin·smooth·그리퍼 표가 실제로 읽는 영점은 `~/arm_poses.json`이고, 팀 저장소 스냅숏의 `capture_profile.json`은 로봇 23 값이라 팀원이 복사하면 실제 영점과 다를 수 있음(사용자 질문 "armpose.json은?"에서 발견).
- `arm_poses.json` 우선, 없으면 `capture_profile.json`, 둘 다 있는데 다르면 그 로봇 안 씀. Q3(r23 값과 같으면 zero_check.json 필요)은 그대로.
