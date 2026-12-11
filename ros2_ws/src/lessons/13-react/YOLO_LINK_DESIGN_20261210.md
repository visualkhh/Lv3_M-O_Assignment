# YOLO-LINK-01 설계: YOLO 물품 정체 확인을 search_spin 찾기 확인 단계에 연결 (12-10 밤, 「VLA 261210 2」)

코드 0줄. Lv3 승인 뒤 구현한다. search_spin은 공유 파일이라 고치기 전에 「VLA 261210 1」에 알린다(지금 Pi 87db2d26).

## 0. 목적과 범위
- 목적: 깊이로 찾은 물품 후보가 정말 `--item`인지 YOLO(YOLO-ITEM-01, Lv3 결과 승인)로 확인한다.
  - 다른 물품이나 바닥 물체(전선·어댑터·수거함 벽)를 잡으러 가지 않게 하는 것이다.
- 쓰는 곳: **찾기 확인(confirm) 단계 하나.** search_cont·cut_look·단계 찾기가 부르는 `confirm('item', …)`만 해당한다.
- 쓰지 않는 곳:
  - 집기 직전 다시 재기: `confirm(..., allow_grip_zone=True)`, search_spin 2342줄.
  - 운반·놓기·수거함 찾기.
  - 근거는 EB-480c precise .278, carry .000이다.
- 기본 꺼짐: `--yolo`를 줄 때만 켠다. 자동 교사는 `auto_teach.py --yolo`로 넘긴다.
- 로봇 동작은 늘지 않는다. YOLO는 깊이 후보를 **빼기만** 한다. 새 후보를 만들거나 위치를 바꾸지 않는다.
  - PC는 /cmd_vel·/robot_task·팔 명령을 내지 않는다(결과 문자열만 보낸다).

## 1. 근거 (재생, 실물 구동 0)
| 확인 | 결과 | 파일 |
|---|---|---|
| JPEG(품질 90) 주고받기 뒤에도 평가와 같은가(EB-360 59장, GPU) | τ 이상 검출 클래스가 달라진 장 0, 상자 최대 차 .30 px | `artifacts/yolo_link_v1/jpeg_rt.py` |
| CPU(4스레드)도 같은가 | 달라진 장 0, 최대 차 .29 px, 복호+추론 24 ms(JPEG 71 KB) | `jpeg_rt_cpu.py` |
| 맞춤 규칙 | **재생 전에 고정** — `RULE_BEFORE_REPLAY.md` b7daad7d(아래 §3) | |
| 같은 장 재생: 실물 사진(12-10 launch 133634~210940, 자동 교사 205910, bin_run 202958)의 저장 깊이로 지금 find_roi_split을 다시 돌려 같은 장 YOLO와 맞춤 | 진짜 콜라 후보 **38/38 맞음**(360 10·480 28, cov 최소 .583·중앙 .78, 가로 차 −6.6~+1.1 px). 거짓 후보 **21/21 없음**(누운 캔 거짓=전선·어댑터 9, 13:36 실행에서 수거함 벽을 콜라로 본 것 12) | `sameframe_v1.json` 5f6e8a0b, `sameframe.py` |

**새로 안 것:** 처음 재생(`replay_v1.json` a2992174)에서는 기록된 의심 후보 상자가 사진 속 콜라보다 45~109 px 왼쪽에 있었다.
- 원인은 시간 차이다. 의심 후보는 회전 중인 장에서 나왔고, 사진은 멈춘 뒤 0.15 s 이상 지나 찍은 다른 장이다. 같은 장으로 다시 재면 차이는 −6.6~+1.1 px이다.
- 그래서 카메라 정렬이나 깊이 위치에는 문제가 없다.
- **설계 결론:** YOLO에는 반드시 그 후보를 만든 깊이와 짝인 컬러 장(같은 stamp)을 보내야 한다. 나중 장을 보내면 진짜 후보도 떨어진다.
- 덧붙임: 지금 `suspect` 사진의 후보 상자는 사진보다 앞선 장의 것이다. 사진 기록을 볼 때 주의해야 한다. 구현할 때 meta에 후보 장 stamp를 추가할 것을 제안한다.

밝혀 둘 것:
- 재생 근거는 콜라뿐이다. 다른 물품의 찾기 거리 실물 사진은 없다(검증은 원주·찌그러짐 val뿐).
- 거짓 후보는 전선·어댑터·수거함 벽뿐이다.
- 같은 장 재생은 지금 코드의 find_roi_split만 썼고, drop_near_bins(태그)와 색 확인은 빼고 돌렸다. 그래서 YOLO 혼자의 판정이다.

## 2. 구조
```
Pi search_spin(--yolo)                         PC yolo_item_node (yolo-venv, CPU)
 confirm('item') 통과 후보 →
   후보 장 3개의 컬러(같은 stamp)를 JPEG →  /yolo_item/request  (sensor_msgs/CompressedImage)
                                              header.stamp = 그 컬러 stamp, frame_id = "<run>:<seq>"
                                          ←  /yolo_item/result   (std_msgs/String JSON)
                                              {req, stamp, model8, tau, res:[h,w], dets:[[cls,conf,x1,y1,x2,y2]…], ms}
   판정(§3) → 통과면 지금처럼 res, 아니면 None(그 자리 건너뜀)
```
- **PC 노드** `lessons/13-react/yolo_item/yolo_item_node.py`(새 파일)
  - 시작할 때 best.pt SHA 826d588a와 tau.json(τ .62, 9e84e35e)을 대조하고, 다르면 시작하지 않는다.
  - 평가와 같은 설정: imgsz 640, conf .01 → τ 거름, iou .7. YOLO_OFFLINE=1.
  - CPU 4스레드로 돈다. GPU를 쓰지 않아 Ollama(LLM 대화)·Isaac과 겹치지 않는다.
  - 640×480이 오면 평가와 같은 `to360`으로 바꾸고, 상자는 원래 좌표로 되돌려 보낸다.
- **Pi 쪽** `pi/yolo_check.py`(새 모듈, search_spin이 import)
  - 요청을 보내고 req·stamp가 맞는 결과만 받는다.
  - 판정 함수는 PC 시험과 같은 코드를 쓴다.
- **search_spin 수정**(작게):
  - ① one_frame·gather가 컬러 메시지도 함께 돌려준다.
  - ② confirm 끝에 `if a.yolo and kind == 'item' and not allow_grip_zone:`이면 yolo_check를 부른다.
  - ③ `--yolo` 인자와 시작 확인(§4)을 둔다.
  - ④ RUNLOG 기록과 사진을 남긴다.
- **auto_teach** `--yolo`를 search_spin으로 넘긴다(이 세션 담당 파일).
- ROS: 실물은 도메인 23·CycloneDDS로 지금과 같다. 모의는 77/78.
  - 영상은 확인 때만 보낸다. 한 번 확인에 약 3×71 KB다. 계속 흘려보내는 방식은 쓰지 않는다.

## 3. 판정 규칙 (b7daad7d 그대로)
- 한 장 판정(후보 깊이 ROI 기준):
  - **맞음**: 클래스 == `--item`이고 conf ≥ τ인 상자가 ROI 넓이의 절반 이상을 덮는다.
  - **다른 물품**: 다른 클래스 상자가 그렇게 덮는다.
  - **없음**: 둘 다 아니다.
- 한 후보 판정: confirm에서 그 후보를 본 장들(hits) 가운데 처음·가운데·끝 3장을 보낸다.
  - 2장 이상 맞음이면 통과한다.
  - 2장 이상 다른 물품이면 "다른 물품(YOLO: <클래스>)"으로 뺀다.
  - 그 밖은 "YOLO로 확인 안 됨"으로 뺀다.
  - 뺀 후보는 다른 거부와 같이 그 자리를 이번 찾기에서 건너뛰고 회전을 계속한다.
- fail-closed: 아래면 그 후보를 뺀다(통과로 치지 않는다).
  - 2.0 s 안에 3장 결과가 다 오지 않음.
  - req·stamp가 다름.
  - model8·τ가 search_spin 상수와 다름.
  - JSON이 깨짐.
- 색 확인(ITEM-COLOR, 콜라)은 그대로 먼저 한다. YOLO는 그 뒤다.
- `--item`이 YOLO 클래스 5개(coke250, pokeball_soda220_label/nolabel, chocoemong190_choco/matcha) 밖이면 `--yolo`를 쓸 수 없다(시작 거부).

## 4. 시작 확인 (Lv3 판단 요청)
- `--yolo`일 때 시작하면서 첫 컬러 1장으로 요청을 보낸다. 5 s 안에 맞는 결과가 없으면 종료 2로 시작을 거부한다. 바퀴·팔은 움직이지 않는다.
  - 메시지: "PC yolo_item_node 응답 없음 — PC에서 노드 켜기".
- 이유: 노드가 꺼진 채 시작하면 모든 확인이 fail-closed로 떨어진다. 그러면 로봇이 아무것도 못 찾고 계속 돈다.
- 이것은 횟수 제한이나 잠금이 아니라, 빠진 준비를 시작 전에 알리는 것이다.

## 5. 기록(사진 로그 규칙)
- RUNLOG `yolo=dict(req, frames=[stamp…], dets, per_frame, verdict, wait_ms, why)`
- 화면 글 `[YOLO] 3장 중 맞음 2 → 통과` 또는 `… → 뺌(이유)`
- 사진 `<물품>yolo_<시각>.jpg`: 보낸 바로 그 JPEG를 저장한다(나중 장 아님). meta에 dets·판정·후보 ROI.
- PC 노드는 요청마다 한 줄 로그를 남긴다(`artifacts/yolo_link_v1/node_<시각>.jsonl`). 영상은 저장하지 않는다.

## 6. 시험 계획(구현 뒤, 실물 전)
1. 판정 함수: sameframe 재생 → 38/38 통과, 21/21 뺌. 경계 사례도 본다(cov .49/.50, 다른 물품, 1/3·2/3).
2. PC 노드 단독: EB-360을 JPEG로 요청 → 결과가 eval 예측과 같다(달라진 장 0).
3. 모의 ROS(도메인 78): 가짜 search_spin 요청기 ↔ 실제 노드.
   - 정상, 응답 없음(노드 끔), stamp 다름, model8 다름, 2.0 s 넘김을 보고 모두 fail-closed인지 확인한다.
4. search_spin 가짜 시험: `--yolo` 꺼짐이면 지금과 byte 단위 같은 판정. 켜짐이면 confirm만 바뀌고 allow_grip_zone·bin은 안 바뀐다.
5. 회귀: test_item_color·wall_split·search_spin_logic·pick360 등 지금 묶음.
6. Pi 부하: Pi에서 JPEG 3장 만드는 시간을 잰다(목표 < 60 ms). gather 중 LO는 쉬고 있으므로 겹치지 않는다.

## 7. Lv3에 묻는 것
- **Q1** 범위: confirm('item') 찾기 확인 하나, 기본 꺼짐, 후보 빼기만, PC는 결과 문자열만. 이 범위가 맞나.
- **Q2** 판정: b7daad7d 한 장 규칙, 3장 중 2장, 2.0 s, fail-closed 목록. 이대로 구현해도 되나.
- **Q3** 시작 확인(§4): 노드 응답이 없으면 시작 거부(종료 2). 넣어도 되나. 안 넣으면 노드가 꺼진 채 돌 때 계속 돈다.
- **Q4** 480 입력: to360 변환으로 받는다(같은 장 480 28/28). 받아도 되나.
- **Q5** CPU 노드(GPU 안 씀). 맞나.
- **Q6** 구현 순서: yolo_check·노드 → 시험 1~6 → 결과 보고 → Pi 설치(c30d248d 묶음에 yolo_check.py 추가). 이 순서로 가도 되나.
  - 첫 실물은 자동 교사 `--yolo` 1회차로 하고, 보고 항목은 판정·대기 시간·뺀 후보 사진이다.
