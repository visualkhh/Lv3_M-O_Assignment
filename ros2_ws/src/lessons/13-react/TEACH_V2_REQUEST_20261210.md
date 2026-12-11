# TEACH-V2-01 — VLA 교사 기록을 찾기·운반 단계까지 넓히기 (12-10 밤, 「VLA 261210 1」)

## 0. 왜
- 사용자 결정(12-10 밤): "계산으로 움직이는 search spin말고 VLA를 원함". 정정: "정밀접근 제외한 다른 것들". 그래서 VLA가 배울 것은 **찾기 회전·큰 접근·수거함 찾기·운반**이다. 정밀 접근(다시 재기 뒤)과 집기는 계산으로 남는다.
- 사용자(12-10 밤): 콜라 집기 교사 자료를 주 자료로 쓰고, 필요하면 추가 자료를 만든다.
- 지금 기록(AUTO-TEACH-02 승인판 6f93b2dc)은 **찾은 뒤~들기 판정**만 남긴다. 그래서 찾기·운반 장면이 없다.
- 「VLA 261210 2」가 기록 범위와 필드를 제안했다(prereg v2 초안 dd14c5fe 자료 절과 맞춤). 그 제안대로 구현했다.

## 1. 바꾼 것 — 기록만 늘림, 판단·동작은 같음
**search_spin 6f93b2dc → `66da2854`** (diff `SEARCH_SPIN_TEACHV2_6f93b2dc_to_66da2854.diff` 8027c8d6)

### 단계
| 단계 | 시작 | 끝(성공) | 학습 |
|---|---|---|---|
| bin_search | `--bin` 수거함 보기 자세 전 | 수거함 위치 계산 성공 | 씀 |
| search | 물품 찾기 회전 시작 | 물품 찾음 | 씀 |
| approach | 찾은 물품 중심을 정한 순간 | 다시 재기 거리 도착(가까우면 바로 끝) | 씀 |
| precise | 다시 재기(또는 가까움) | 들기 판정(잡음 = 성공) | **안 씀** |
| carry | 들기 판정 뒤(`--bin` + 잡음일 때만) | 정렬점 도착 | 씀 |
| drop | 정렬점 | 넣기 끝 | **안 씀** |

- `--bin`이 아니거나 빈손이면, 전과 같이 들기 판정에서 기록을 닫는다.
- 단계가 실패하거나 정지(Abort·Ctrl+C)하면, 그 단계를 `ok:false`로 닫는다. 이유는 정지 문구나 종료 코드로 남긴다.

### 행(frames.jsonl)에 더한 필드
- `phase`, `phase_done`: 그 단계가 성공으로 끝난 마지막 장에만 True.
- `scan72`: 라이다 5° 72칸의 최소 거리. 칸 안에 유효 점이 없으면 null. 자기 몸 점도 포함한다.
- `scan_stamp`.
- `teacher`:
  - 목표 odom 점까지의 방위(차체 앞 기준, 왼쪽 +)와 거리.
  - carry: 경유점 번호/수(`wp`/`n_wp`), 정렬점까지 남은 길(`rest_m`).
  - 찾기: 단계 시작부터의 회전 누적(`turned_deg`).
  - 목표는 approach = 물품 중심(LO 고침), precise = 다시 재기 값, carry = 지금 경유점, drop = 수거함 중심이다.
- `w_ms`: 그 장 저장에 걸린 시간. 주 루프가 멈춘 시간이다.

### episode.json에 더한 필드
- `teach_v: 2`.
- `phases` 표: 장 번호 범위, ok·why, 시작·끝 odom, 회전 누적.
- `gather_skipped`, `scan`(frame·규칙), `bin`, 라벨 설명.
- episode.json은 단계가 끝날 때마다 원자 쓰기한다. 중간에 죽어도 표가 남는다.

### 기존 필드
- 기존 필드(`is_done`, `done_index`, `success`, `stage`, `cmd`, `arm_goal`, `joints`, `age_s`, `max_gap_s` …)는 뜻이 같다.

### CPU·RAM 쪽 안전 장치(동작과 무관)
- 정지 10장 확인(GATHER, CPU-GUARD와 같은 쉼) 중에는 주기 장을 건너뛴다. 건넌 수는 기록한다(로봇은 서 있음).
- 기록 폴더 여유가 300 MB 미만이면 기록을 켜지 않는다(auto_teach `--min-data-free-mb` 기본과 같음). 동작은 계속한다.
- 예상 밖 오류로 끝나도 finally에서 열린 단계를 닫는다.

### 새 인자 `--frames-ready` (혼자 실행용)
- 끝난 뒤 회차 폴더(`--approach-frames`의 윗폴더)에 `report.json`(실행 기록 사본), `manifest.json`, `READY`를 쓴다. 쓰는 함수는 auto_teach.write_manifest(bdc13a7a, 승인판) 그대로다.
- 그러면 PC `auto_teach_pull.py`(fcd331db, 승인판)가 sha256을 맞춰 가져가고, 목록 파일만 지운다.
- auto_teach는 이 인자를 주지 않는다(스스로 READY를 씀).
- 폴더 이름이 `…/approach`가 아니면 인자 오류(2)다.

**llm_pick_item_test 31f3b0c4 → `adc7b6f8`** (diff `LLM_PICK_TEACHV2_31f3b0c4_to_adc7b6f8.diff` 63e91888)
- 만드는 search_spin 명령 끝에 `--approach-frames /dev/shm/auto_teach/run_$(date +%m%d)/ep_$(date +%H%M%S)/approach --frames-ready`를 붙인다. `$(date)`는 Pi bash가 푼다.
- 다른 것은 같다(--bin-max-carry 1.5, --hold).

## 2. 시험 (PC, 가짜)
- 새 `tests/test_teach_phases.py` facafa78: **ALL PASS(25)**.
  - P1 scan72: 칸 경계·NaN·range_min/max.
  - P2 방위 부호.
  - P3 `--bin` 성공 6단계:
    - 행 phase = 표 범위, phase_done은 끝 장만 6장, is_done 1장 = done_index.
    - ±π를 넘는 회전 누적.
    - GATHER 4장 건넘.
    - approach·carry 교사 값(carry는 길 정하기 전 첫 장 목표 없음).
  - P4 운반 중 정지 → carry 실패·why.
  - P5 빈손 → precise 실패, 기록 닫힘.
  - P6 여유 부족 → 기록 안 켬.
  - P7 frames_ready → `auto_teach_pull --local --once`로 가져가고 Pi 쪽 지움.
  - P8 실제 argparse.
  - P9 정적 연결 순서: 주 흐름·pick·deliver·done·finally.
- 고친 기존 시험:
  - test_approach_guardmap caae2915: G6·G7을 새 함수로. **ALL PASS**. 단계 없이 시작해도 전과 같은 기록이 남는 것을 그대로 본다.
  - test_bin_deliver ef9bfddf: 가짜 환경에 TEACH·af_* 자리. **ALL PASS**.
  - test_llm_pick_cmd 93002382: L2 기록 인자.
- 회귀(그대로 통과): search_spin_logic·bin_look·block_reloc·carry_detour·guard·hangup_stop·photo_log·pick_measure_b1·lo_replay·lo_solver·nav_seen·install_sim·auto_teach·grip_inside.
- 알려진 실패 2건:
  - test_pick360 T7: 설치 SHA 비교. 설치 뒤 바꾼다.
  - test_llm_pick_cmd L1: BIN_LOOK 명령서 4번과 글자 비교. 승인 뒤 명령서 4번에 같은 기록 인자를 넣으면 통과한다. **승인 전에는 명령서를 바꾸지 않는다.** 옛 판이 설치된 Pi에서 새 인자는 오류가 나기 때문이다.

## 3. 크기·시간 (PC 측정, Pi는 첫 실물 w_ms로 확인)
- 640×480 컬러 jpg 92 KB(0.7 ms), 깊이 png 55 KB(2.7 ms) → 한 장 약 150 KB, 2 Hz면 약 0.3 MB/s.
- `--bin` 한 번(약 3분)이 약 54 MB다. Pi는 저장이 5~10배 느리다고 보면 한 장 20~35 ms다.
- 자동 교사 회차는 찾기 회전(최대 odom 400° ≈ 35 s, 약 70장 ≈ 10 MB)만큼 커진다.

## 4. 설치·명령서 (승인 뒤, Pi가 켜졌을 때)
- 설치 대상: AUTO-TEACH-02 묶음(6f93b2dc 자리를 **66da2854**로), 같은 설치 스크립트 c30d248d로 1회.
  - 6f93b2dc를 먼저 설치하지 않는다. 사용자는 아직 6f93b2dc로 실물을 한 적이 없다.
- 그 뒤 「VLA 261210 2」가 smooth f58891af를 설치한다(그쪽 순서 그대로).
- 명령서:
  - BIN_LOOK 4번 명령 끝에 같은 기록 인자를 붙인다.
  - PC에서 `auto_teach_pull.py`를 켜 두면 끝날 때마다 가져간다. 안 켰으면 나중에 `--once`.
  - AUTO_TEACH 명령서에는 "접근 장면 = 찾기부터"를 적는다.
  - auto_teach.py는 바꾸지 않는다. 그 안 설명 한 줄("찾은 뒤~")은 옛 뜻으로 남는다.

## 5. 묻는 것
- Q1. 위 6단계 경계와 학습 쓰임(precise·drop 안 씀)을 그대로 써도 되는가.
- Q2. 안전 장치 2개(GATHER 중 건넘, 여유 300 MB 미만이면 기록 안 켬)가 적절한가. 둘 다 동작과 무관하다.
- Q3. `--frames-ready`와 LLM 실행기의 기록 인자: 설치·사용 승인.
- Q4. 설치 대상을 66da2854로 바꿔 한 번에 설치하는 것(6f93b2dc를 따로 설치하지 않음).
