# LYING-TEACH-01 — 자동 교사가 세운 캔·누운 캔을 한 실행에서 잡기 (12-11, 「VLA 261210 2」)

## 1. 사용자 요청
- 사용자 원문(12-11, 「VLA 261210 3」이 전함): "여러번 해야하면 261210 2의 교사 모방학습에서 세움 누움 둘다 가능하도록 한번에 실행하도록 해. 어차피 그 세션에서의 명령어로 교사 모방학습 자료 만들고 시킬거야."
- 지금 auto_teach cf9f68e2는 세운 캔 집기가 3(못 찾음)이면 누운 캔 **찾기만** 한다(`--pick` 없음). 찾으면 사람이 세우고 엔터를 친다.
- 누운 물품 집기는 Pi search_spin b34d9c00(O4 + O4-FRESH + O4-NEAR)에 이미 있다: `--pick --orientation lying --shape measured`. search_spin은 바꾸지 않는다.

## 2. 무엇을 바꾸나 (auto_teach cf9f68e2 → **bf6a5a3d**, `artifacts/lying_teach_v1/patch_lying_teach.py` ce0306e7)
- 새 인자 `--lying {pick, ask, off}`, 기본 **pick**.
  - ask: 옛 동작(누운 캔 찾기만, 사람이 세움).
  - off: 누운 캔을 안 본다. 옛 `--no-lying-check`와 같고, 그 인자도 남긴다.
- pick이면 한 회차가 이렇게 돈다.
  - 세운 캔 집기 → 3이면 누운 캔 집기를 부른다. 인자: `--pick --item <item> --orientation lying --shape measured --rounds 1` + 같은 guard 인자 + (`--yolo`면 --yolo).
  - **다음 회차는 앞 회차에서 캔을 찾은 자세부터 시도한다.** 누운 캔이 그대로 누워 있으면 세운 캔 찾기 한 바퀴(약 400°)를 아낀다. 3이면 다른 자세로 이어서 시도한다.
- 결과 셈:
  - 0 = 잡음, outcome `held_lying`(성공).
  - 9 = 빈손 `empty_lying`, 14 = 팔 없이 건너뜀 `skip_lying`. 둘 다 실패로 세고 연속 2번이면 멈춘다(사용자 12-10 규칙 그대로).
  - 둘 다 3이면 `not_found`.
  - 그 밖의 코드(4·5·2·130 등)는 바로 멈춘다. 끝 사유에 '누운 캔 집기'를 적는다.
- 잡은 뒤(또는 9·14 뒤) 뒤로·회전은 세운 캔과 같다(`back_turn`으로 떼어 냄, 동작 그대로).
- 기록:
  - 회차 row에 `tried`([[자세, 코드], …]), `orientation`, `lying_rc`, `lying_report`.
  - summary에 `held_lying`, `lying`.
  - 누운 캔 접근 장면은 `<회차>/approach_lying/`에 남긴다.
  - VLA prereg 자료 읽기(vla_v1_team load_episodes)는 `approach/`만 본다. 누운 캔 장면을 학습에 넣을지는 VLA 담당이 따로 정한다. episode.json에는 orientation=lying이 들어 있다.

## 3. 시험 (복사 트리, 공유 pi/·Pi 0)
- `test_auto_teach.py` 091dd9d5 → **4d6406f8**. 가짜 search_spin으로 돌린다.
  - 옛 §7(누운 캔 찾기·사람이 세움)은 `--lying ask`로 그대로 통과한다.
  - 새 §16 L1~L13:
    - 세움 3 → 누움 0 → 뒤로·회전 → 다음은 누움부터.
    - 인자·접근 장면 폴더, 14 연속 멈춤, 9 실패 셈, 둘 다 3 연속 멈춤, 누운 캔 집기 4 → 바로 멈춤.
    - 누움부터 3 → 세움 0, 세움 0이면 누운 캔 집기 안 부름, off, 이상한 값 거부.
  - 기준 cf9f68e2는 `--lying` 인자를 거부해 실패한다.
- `test_yolo_link.py` b153d05f → **7623c408**: S10의 `+ yolo_args` 개수 2 → 3(누운 캔 집기에도 --yolo).
- 복사 트리 전체 회귀(search_spin b34d9c00, auto_teach 후보): 결과 `artifacts/lying_teach_v1/regress_summary.txt`.

## 4. 알아 둘 점 (「VLA 261210 3」 설명)
- 누운 물품 집기 창이 있는 것은 사실상 **콜라(coke250)뿐**이다. 누운 포켓볼·초코 넓은 면은 창이 한 점이라 14(팔 0)가 된다. 자동 교사 기본 item은 coke250이다.
- 누운 흐름은 본 바닥 지도와 LOWOBS를 자동으로 켠다. --guard라 낮은 장애물 대기는 guard_wait(120 s) 뒤 종료 5 → 멈춤이다.
- .50 m보다 멀면 .45까지 다가가 다시 찾고, 끝 쪽 자리로 옮겨 다시 잰 뒤 창을 맞춰 내린다. 그래서 접근 장면 모양이 세운 캔과 다르다(그래서 폴더를 나눴다).
- 누운 캔 실물은 Lv3가 범위를 닫은 1회(103100 종료 0)뿐이다. **반복 실물은 이번이 처음**이다. 회차마다 RUNLOG에 lying_near·fresh_wait·lying_straight가 남고, `lessons/13-react/o4_first_run_report.py`(70b39030)로 볼 수 있다.

## 5. 묻는 것
- Q1 auto_teach 후보(+시험 2개)를 설치해도 되나? 설치는 Pi 쪽 auto_teach.py 한 파일이다(87349677 계열 스크립트, 1이 한다). 설치 전에 4에게 미션이 안 도는지 묻는다.
- Q2 첫 실물 보고 항목 제안: 회차별 tried·outcome, 누운 캔 회차의 lying_near(d_found·shift)·lying_straight·여유 mm·들기 전류, 14 사유 분포.
