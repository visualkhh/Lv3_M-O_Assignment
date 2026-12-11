# TRASH-GRASP O4 — 누운 물품 집기를 search_spin에 연결 (Lv3 설치 승인 요청, 2026-12-10 밤, 「VLA 261210 3」)

O4 승인 내용(12-10 밤 늦게)은 다음과 같다.
- standoff .42
- 창 밖이면 odom 직진으로 맞춘다(지금 정밀 접근 규칙). 그래도 밖이면 팔을 내리지 않는다.
- `--shape measured`는 기본 꺼짐이다.
- 견딤 < 인식 오차는 기록만 한다.

이 승인에 따라 연결했다. 아래 §3에 구현하다 찾은 것 다섯 가지와 판단을 부탁할 것이 있다. 실물 실행은 0회, Pi 설치도 0회다.

## 0. 사고와 파일 위치(22:20 정정)

O4를 PC 공유 파일 pi/search_spin.py에 얹은 직후(22:16:15), 다른 실행의 설치 스크립트(b48964cf)가 승인 전 336926b2를 Pi에 복사했다. 그 판은 lying_grasp를 import하는데 b48964cf가 그 파일을 복사하지 않아 Pi search_spin이 시작 못 했다(「VLA 261210 1」 보고).
- 「VLA 261210 3」은 Pi에 설치를 돌리지 않았다.
- PC는 바로 pi/search_spin.py를 86160748, 설치 스크립트를 b48964cf(둘 다 승인본)로 되돌렸다.
- Pi는 「VLA 261210 1」이 backup_261210221613(86160748)으로 되돌리는 중이다.
- **O4 후보는 승인 전까지 `artifacts/trash_grasp_o4_candidate/`에만 둔다**(search_spin_336926b2.py·install_grip_table_to_pi_87349677.sh). 승인 뒤 그때 공유 판 위에 패치 스크립트로 얹어 같은 SHA인지 확인하고 설치한다.
- 원인은 공유 작업 파일을 곧 설치본으로 쓰는 방식이다. 앞으로 이 세션은 승인 전 판을 공유 경로에 두지 않는다.

## 1. 파일·SHA

| 파일 | SHA | 비고 |
|---|---|---|
| pi/search_spin.py | **336926b2** | 「VLA 261210 2」가 놓은 86160748(YOLO-LINK) 위. diff `SEARCH_SPIN_O4_86160748_to_336926b2.diff`(283줄), 패치 스크립트 `trash_grasp_o4_patch.py` 675fd5ea |
| pi/lying_pick.py (새) | 251f43fa | 순수 numpy. 깊이 장 → 잰 값, O1 Q4 흐름(run_flow), 창 맞추기 거리 |
| pi/lying_grasp.py | 7f14cbd7 | O3 4dd4cf31에서 두 가지를 더함: `grasp_params(tol=0)` 인자, 포켓볼 닫는 폭 `grip_w` .0528(몸통. across .0584는 O2 외접 원통). 판정·표 값은 그대로 |
| pi/install_grip_table_to_pi.sh | 87349677 | b48964cf에 lying_grasp·lying_pick의 복사·백업·import·SHA 확인을 더함. diff `INSTALL_O4_b48964cf_to_87349677.diff` |
| tests/test_lying_pick.py (새) | 2c4f3f2d | 33개 통과 |
| tests/test_lying_hook.py (새) | 5f8bbfee | 23개 통과(search_spin pick_lying·pick·grasp_tail·deliver·reset를 ast로 떼어 가짜 차체·렌더로 실행). 승인 전에는 `SS_O4=<후보 경로>`로 실행 |
| tests/lying_render.py (새) | 4778c935 | 시험 공용 가짜 깊이 렌더 |
| tests/test_block_reloc.py | 8135fd92 | frame_result 환경에 `a`(shape off) 한 줄 |

## 2. search_spin 바뀐 곳(기본 `--shape off`면 지금 동작 그대로)

1. 새 인자 `--shape off|measured`(기본 off). import lying_grasp·lying_pick.
2. `RAW` 깊이 장 버퍼(maxlen 12)를 둔다. frame_result는 `--shape measured`일 때만 이 버퍼에 (깊이, K, odom←카메라)를 넣는다.
3. pick() 첫 줄: measured이고 lying이면 `pick_lying(res, bin_front)`로 간다. 아니면 지금 길 그대로다(H5 시험: off에서 누운 물품은 지금처럼 7).
4. pick()의 잡기 뒤 공통 부분을 `grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, grip_w, G_extra)`로 뗐다. 본문은 그대로이고 바뀐 줄은 둘이다.
   - 닫는 폭 `grip_close_g3(grip_w)`: 세운 물품은 `ITEM_GRIP_W[a.item]`을 그대로 넘긴다.
   - deliver에 넘기는 `Gd`에 `**G_extra`를 더한다.
5. deliver의 넣는 깊이 `ins_t = G.get('inside', BIN_INSIDE)`.
   - 세 곳(stop_x·팔 뻗기 조건·뻗기 목표)에 쓴다.
   - bin_final 기록에 inside_target·drop_window·in_drop_window를 더한다(기록만, 멈춤 조건 아님).
6. reset_cycle 다시 잡기 폭은 `G.get('grip_w', ITEM_GRIP_W[a.item])`.
7. **pick_lying 흐름**
   - ① 찾은 자리에서 정지 10장으로 처음 재기 → `LG.next_step('first')`. C(짧은 변 > .0725)이면 14.
   - ② 끝 쪽 자리 두 곳을 가까운 쪽부터 간다. 자리는 물품 중심이 link1 앞 .42(차체 중심 .328)인 축 위 점이다.
     - 본 바닥 길로 간다: `SEEN.plan`(빈손 원 .25, 출발 둘레 .20 면제, reset_return과 같음) + `follow_route`(운반과 같은 앞 통로·막힘 우회/대기).
     - **끝에 fine_to로 그 점에 곧장 맞춘다(§3 F2).** 그다음 물품 중심을 향해 rotate.
     - 두 곳 다 길이 없으면 14.
   - ③ 끝 자리에서 confirm(near .10, 그리퍼 자리 허용) 10장 → `next_step('end')`.
     - 폭이 크면 ±15° 한 번 → `next_step('turned')`.
     - 아니면 14.
   - ④ x_target(콜라·초코 좁은 면 .29, 초코 넓은 면 .315, 포켓볼 .32)까지 간다. pick 집는 자리 접근과 같은 루프다(앞 라이다, Pi .30 정지, 2초 정체).
   - ⑤ `grasp_params(tol=WIN_TOL)`. 창 밖이면 odom 직진 한 번으로 맞춘다.
     - 앞으로: 같은 루프, 멈춤 여유 .001.
     - 뒤로: forward_back(뒤 띠 검사).
     - 그래도 밖이면 14, 팔은 안 움직임.
   - ⑥ 잰 뒤 이동이 FINAL_MOVE_MAX(.20) 넘으면 14.
   - ⑦ φ 고정 IK. `ik_phi(gx, gy, gz, .9)`가 없으면 8이다(다른 φ로 바꾸지 않음). 물품 위 +.06·들기 +.08은 pick과 같다(같은 φ, 없으면 ik 자동 φ).
     - gz = 바닥 + H/2 + dz.
   - ⑧ grasp_tail. 닫는 폭은 variant across(포켓볼 .0528), 넣는 깊이는 variant inside(포켓볼 .098)다.
   - 기록: RUNLOG `lying`(흐름 단계마다 잰 값·장마다 값·이유), `grasp_target_link1.lying.grasp`(r·dz·견딤·인식 가정).
   - 사진: lyingskip·lyingend·lyingturned + 기존 prepick~.
8. 실행 인자 예(사용자 실행, 승인 뒤): `search_spin.py --pick --item coke250 --orientation lying --shape measured [--bin --bin-max-carry 1.5]`

## 3. 구현하다 찾은 것 — 판단 부탁

**F1 닫는 방향 기준점을 카메라에서 차체 중심으로 바꿨다(O1·O3 의미 정정).**
- O1 close_axis는 '카메라→물품에 수직'이다. 원주 사진에서는 카메라가 곧 다가가는 쪽이었다.
- 로봇의 D435(컬러 광학)는 정면 자세에서 차체 중심선 **왼쪽 .0325**·앞 .0415, 높이 .277, 아래 31.7°+4.35°다(URDF FK `capture_pose_v2_search.fk`).
- 끝 쪽 자리(카메라–물품 .287 m)에서는 보는 선이 축과 약 6.5° 틀어진다.
- 그러면 누운 콜라 윗면 띠(.133)가 닫는 방향으로 .015쯤 더 잡혀 width_max가 .062~.068이 된다. 결과는 W_MAX .060 초과 → ±15° → 건너뜀으로, 늘 실패한다.
- 가짜 렌더 시험 L7에서 같은 장을 두 기준으로 쟀다.
  - 차체 기준: .0552
  - 카메라 기준: .0682
- 그리퍼는 다가가는 방향(차체 중심→물품)에 수직으로 닫으므로 차체 중심이 맞는 기준이다.
- 그래서 lying_pick이 `measure_lying`에 차체 중심을 넘긴다. 카메라 자리는 기록(cam_xy)만 한다. lying_grasp 함수·W_MAX·판정 규칙은 그대로다.
- **이 정정을 받아들일지 판단 부탁.**

**F2 끝 쪽 자리 정밀 도착(fine_to)을 더했다.**
- follow_route(carry_goto)는 경유점 .04 안에서 멈춘다.
- 옆으로 .02 어긋나면 다가가는 방향이 축과 3.5° 틀어진다. 그러면 .133·sin 3.5° = .008이 폭에 더해져 W_MAX에 걸린다.
- 그래서 도착 뒤 끝 쪽 자리 점까지 ≤ .04 m를 곧장 간다.
  - rotate(라이다 회전 궤적 검사)
  - 직진 .03~.05 m/s. 앞 라이다 .33·2초 정체·15 s면 멈춤.
  - 그 뒤 물품 중심을 향해 돈다.
- 본 바닥 길 도착 원(.25 빈 칸) 안의 이동이다.
- 이 단계 추가가 '지금 이동 규칙 그대로'에 드는지 판단 부탁.

**F3 창 여유 WIN_TOL = 0(승인 규칙 그대로). 대신 한 점 창 물품은 사실상 못 집는다.**
- 포켓볼(.32 한 점)·초코 넓은 면(.315 한 점)은 odom으로 정확히 그 값에 맞출 수 없어 늘 14다.
- 콜라·초코 좁은 면([.275, .305])은 영향이 없다.
- 선택지
  - (a) 지금처럼 0(누운 포켓볼·초코 넓은 면은 건너뜀)
  - (b) 격자 반 칸 .0025 허용(계산 안 한 자리를 넓힘)
  - (c) O2를 그 두 점 둘레 .001 격자로 다시 계산(새 prereg)
- 제안: 지금 (a)로 두고, 사용자가 누운 포켓볼을 원하면 (c). 스스로 넓히지 않았다.

**F4 처짐: 내린 자세의 실제 손끝이 목표보다 낮으면 손가락이 바닥에 닿을 수 있다.**
- 12-10 14:41 세운 콜라 집기에서 내린 자세 j3가 .049 rad 덜 가서, 손끝이 .9 cm 짧고 **1.45 cm 낮았다**.
- 누운 물품은 패드 z = 바닥 + .026(콜라)이고 O2 손가락–바닥 기준은 .002다. 같은 처짐이면 닿는다.
- grasp_tail의 처짐 보정(sag_aim)은 수평만 다시 겨눈다(지금과 같음). 높이 차는 RUNLOG `sag`(목표·실제 FK)에 남는다.
- 바닥에 닿으면 900 mA 정지가 남은 장치다.
- 새 조건은 넣지 않았다. 첫 실행은 사람이 보고 Ctrl+C하는 것을 제안한다. 다른 조치가 필요하면 지시 부탁.

**F5 운반·놓기는 세운 물품 규칙 그대로다.**
- 운반 자세는 `carry_pose`(O2가 같은 함수로 계산), 놓기는 `ins_t`(variant inside)다.
- 놓기 창 밖은 기록만 한다(in_drop_window). 팔 뻗기 조건은 지금과 같은 `inside < ins_t − .02`다.
- 든 물품 라이다 빼기 반경은 `ITEM_HALF_W`(세운 값)이다. 누운 물품은 앞뒤로 L/2(.0665)까지 나온다.
  - 물품이 라이다 높이에 걸리면 빠지지 않은 부분이 장애물로 보인다.
  - 그러면 B1 내려놓기(13)나 막힘 대기로 간다(fail-closed). 기록만 한다.
- 좌우 보정 dy(grasp_calib.json)는 세운 물품처럼 적용한다.

## 4. 시험(로봇·ROS 0)

- `test_lying_pick.py` 33개 통과.
  - L1·L2: 렌더 깊이 한 장 → 끝/옆에서 잰 값
  - L3: 장 합치기(축 2θ 평균)
  - L4: 창 맞추기 거리·WIN_TOL 0
  - L5: 흐름 — 옆→끝→grasp, 첫 자리 길 없음→둘째 자리, 두 자리 다 없음 14, ±15° 뒤 grasp, 돌아도 폭 큼 14, 찌그러진 눕힘 C 14, 장 없음 14, 투명 14
  - L6: 초코 좁은 면
  - L7: 카메라 옆 위치(F1)
- `test_lying_hook.py` 23개 통과. 정면 자세 카메라 URDF 값으로 렌더했다.
  - H1: 누운 콜라 전체 → grasp_tail. r 창 안, φ .9, gz = 바닥+H/2, 닫는 폭 .0525, inside .08, 놓기 창 기록. 도착 오차 .03에서 fine_to.
  - H2: 미끄러져 .27 → 뒤로 .02 → grasp
  - H3: 후진 막힘 → 14
  - H4: 길 없음 → 14, 직진 0
  - H5: off는 지금 길, measured+standing도 지금 길
  - H6: 정적(grasp_tail 폭·Gd·deliver ins_t·reset 폭·기본 off·RAW 조건)
- `test_lying_grasp.py` 65개 통과(O3).
- 기존 회귀 34개 파일 통과.
  - search_spin_logic·guard·pick_measure_b1·bin_deliver·bin_reset·bin_look·auto_teach·yolo_link·yolo_check·install_sim(I1~I3) 등.
  - test_pick360 T7(Pi 설치본 SHA)만 86160748≠336926b2로 1실패. 관례대로 설치 승인 때 바꾼다.

## 5. 요청

- F1~F5 판단과 search_spin 336926b2·lying_pick 251f43fa·lying_grasp 7f14cbd7·설치 스크립트 87349677의 **Pi 설치 승인**을 부탁한다.
- 승인되면 다음 순서로 한다.
  1. Pi가 켜졌을 때 설치 스크립트를 1회 돌린다.
  2. SHA를 대조한다.
  3. T7을 바꾼다.
  4. 사용자 실행 명령서(새 파일 `TRASH_GRASP_O4_RUN_COMMANDS_20261210.md`)를 쓴다.
- 기존 BIN_LOOK·AUTO_TEACH 명령서는 다른 세션 담당이라 건드리지 않는다.
- 첫 실행은 누운 콜라 1개로 한다.
  - `--pick --item coke250 --orientation lying --shape measured`
  - --bin은 사용자가 정한다.
  - 기록: held·옆 오차·들기 전류·sag.

## 6. Lv3 조건부 승인 뒤 F4 반영(12-10 밤 늦게)

Lv3 판정은 다음과 같다.
- F1·F2·F5 승인.
- F3은 (a). 한 점 창 물품이 14로 끝나는 것은 기록한다.
- F4 수정 요청: 두 단계 내리기 S1·S2와 가짜 시험 3개.

반영한 내용이다.

- **새 후보 search_spin d5964a13** — `artifacts/trash_grasp_o4_candidate/search_spin_d5964a13.py`
  - 86160748 위에 패치 스크립트 `trash_grasp_o4_patch.py` 7cc3c0fb로 얹었다.
  - diff `SEARCH_SPIN_O4_86160748_to_d5964a13.diff`(359줄)
  - 336926b2는 이 판으로 대체한다(철회).
  - grasp_tail에 `lower=None` 인자를 더했다.
    - lower가 있으면 `code_, jg = lower()`, 14면 그대로 끝낸다.
    - 없으면 원래 '4/내리기'와 처짐 보정(sag_aim) 줄을 들여쓰기만 해서 그대로 쓴다(세운 물품 동작 같음).
  - pick_lying은 `lower_two_step`을 넘긴다.
    - **S1** 목표 +.03까지 같은 φ IK로 내린다(IK가 없으면 내리지 않고 14). 실제 관절 FK와 명령 FK의 차(ex·ey·dz_sag)를 잰다. 그만큼 옮긴 최종 목표를 같은 φ IK로 보낸다(없으면 14).
    - **S2** 도착 뒤 실제 관절 FK로 손가락–바닥 여유를 구한다. 여유 = 실제 패드 바닥 위 높이 − 높이 차 표(φ). 여유 < .002이거나 φ가 표 밖이면 닫지 않는다. jp(+.06)로 올리고, go_home 뒤 14로 끝낸다(사진 lyingabort).
    - 기록: RUNLOG `lying_lower`(stage 명령·실제·dz_sag, final 실제·φ·여유·목표와 차·abort 이유).
    - 뒤의 내려놓기·deliver·reset은 보정한 최종 관절을 쓴다.
- **pi/lying_pick.py c6e42fc8**
  - 더한 것: LOWER_STAGE_DZ .03, FINGER_FLOOR_MIN .002, finger_offset·finger_clearance·sag_target.
  - FINGER_OFFSET 표: 패드 중심(arm_ik.fk 점)과 손가락 최저점의 높이 차. 양쪽 손가락이고 끝 c .002를 포함한다.
    - PC에서 `trash_grasp_o2_v1.finger_floor`(ad838f83, URDF link5 + gripper_model_v2 871426d8, 열린 손가락)로 계산했다.
    - x .26~.35·y ±.04·z 세 값, 모든 점에서 차 0이다. 그래서 φ만의 함수다.
    - 범위 φ .50~1.16, .01 간격. φ .9에서 .01675, 누운 콜라 명목 여유는 9.5 mm.
    - Pi에는 URDF·그리퍼 모형이 없어 표로 옮겼다.
- **시험(로봇·ROS 0)**
  - test_lying_pick 39개 통과(ebd4646a). L8은 표·보간·표 밖 None·명목 여유·처짐 목표.
  - test_lying_hook 32개 통과(37d0596e, `SS_O4=후보`).
    - H7: 처짐 1.45 cm → dz_sag .0145 → 실제 패드 ±1 mm·여유 9.5 mm → (None, 보정 관절)
    - H8: 보정 목표 IK 없음 → 14, 최종 내리기 없음·위로·복귀
    - H8b: +.03 IK 없음 → 14
    - H9: 도착 뒤 처짐 +1 cm → 여유 < .002 → 위로(+.06)·복귀 14
    - H9b: 세운 물품 원래 줄 그대로
  - 기존 회귀 35파일 통과. 공유 경로가 아니라 복사 트리에 후보를 두고 돌렸다(`artifacts/trash_grasp_o4_candidate/regress_d5964a13.txt`). test_pick360 T7만 설치 SHA라 설치 때 바꾼다.
  - install_sim I1~I3(87349677) 통과.
- **설치 묶음**
  - search_spin d5964a13 · lying_pick c6e42fc8 · lying_grasp 7f14cbd7 · install_grip_table_to_pi 87349677.
  - 설치 순서(Lv3)
    1. 공유 판 86160748 위에 패치한다.
    2. 같은 SHA d5964a13인지 확인한다.
    3. Pi가 86160748인지 SHA로 확인한다.
    4. launch가 꺼졌는지 확인한다.
    5. 1회 설치·SHA 대조·T7.
    6. 명령서를 쓴다.
    7. 첫 실행은 누운 콜라 1개를 사람이 감시하며 한다.

## 7. Lv3 설치 승인(12-10 밤 늦게)

- Lv3가 확인한 것: search_spin d5964a13·lying_pick c6e42fc8 SHA 일치, test_lying_pick ALL PASS(Lv3가 직접 실행). S1·S2와 세운 물품 경로가 바뀌지 않은 것도 확인했다.
- 설치는 §6 순서 그대로 한다. **336926b2는 철회했다**(승인 전 Pi에 잘못 복사된 판. Pi에는 `search_spin.py.336926b2_unapproved`로 보관 중이고 실행하지 않는다).
- 첫 실행 보고에 넣을 것: dz_sag 실측값, 도착 뒤 손가락–바닥 여유, 잡았는지, 들기 전류.

## 8. 합친 판 설치 승인(12-10 밤 늦게)

- 「VLA 261210 1」 ALIGN-TRY 867247af와 갈라졌다. 나중에 설치하는 O4가 그 위에 패치 7cc3c0fb를 다시 얹었다 → **search_spin 28d14f5c**. 1도 따로 얹어 같은 값을 얻었다.
- d5964a13과의 차이는 867247af 수정분과 같다.
- 시험: test_align_try 10/10, lying_*·o4_report ALL PASS, 회귀 37, install_sim 통과(`artifacts/trash_grasp_o4_candidate/regress_28d14f5c.txt`).
- Lv3 설치 승인. 순서는 867247af(1) 설치 → 87349677로 1회 설치·SHA 대조·T7 → 명령서·보고 뽑기 SHA 확정 → 누운 콜라 1개를 사람이 지켜보며 실행 → 2·4 세션에 기준판 28d14f5c 알림.
- d5964a13은 설치하지 않는다(28d14f5c가 대신한다).

## 9. 설치 기록(12-11)
- Lv3 제안(모두 승인된 마지막 판 하나만 1회 설치)에 따라, 「VLA 261210 1」이 12-11 09:09 Pi에 최종 판을 87349677 스크립트로 설치했다. 백업은 `~/p3_demo_search/backup_261211090855`다.
  - Pi 대조: search_spin **05dfc64d**, lying_grasp **7f14cbd7**, lying_pick **c6e42fc8**.
  - 'import: lying_grasp·lying_pick(O4) 됨' 줄이 찍혔고, Pi 실제 import 실패 0, test_pick360 T7 05dfc64d 통과.
- 05dfc64d = 28d14f5c(§8) + CONFIRM-EARLY 4cf28a62 + 「VLA 261210 1」 패치 다섯(01aaf143) + 「VLA 261210 2」 LOWOBS·세움 하한.
  - 3이 확인한 것: O4 함수(pick_lying·grasp_tail·lower_two_step·frames_now·go_spot·fine_to·look_here·approach_x·frame_result·reset_cycle)는 28d14f5c와 같다.
  - gather·confirm이 바뀌었지만 O4 재기는 10장 그대로다(look_here는 allow_grip_zone=True라 early 아님, frames_now는 done 없음).
  - pick 첫 줄 분기는 그대로이고, item_top_lim 누움은 그대로다. SS_O4=05dfc64d로 test_lying_hook ALL PASS.
  - LOWOBS는 세운 물품 접근에만 걸린다. 누운 물품 끝 쪽 이동에는 없다. 명령서 한계에 적었다.
- 첫 실행 명령서 `TRASH_GRASP_O4_RUN_COMMANDS_20261210.md`를 0cfc0ce9로 확정했다.
  - 0번은 사용자 SHA 확인만 남긴다(05dfc64d·c6e42fc8·7f14cbd7).
  - launch는 「VLA 261210 4」가 사용자 지시(12-11 "realsense RGB는 무조건 640*360")로 `start_pick_demo_360.sh`로 바꿨다. Lv3 CAMERA-360-RUN 승인분이다.
  - 3의 판단: O4는 aligned depth와 컬러 K로 점을 만들고 px_m=깊이/fx라 해상도에 묶인 상수가 없다. O1 자료도 640×360이었다.
- 보고 뽑기 `o4_first_run_report.py` f5a906d7(설명 줄만 05dfc64d로 바꿈, test_o4_report ALL PASS).
- 첫 실행(누운 콜라 1개, 사람 감시)은 사용자가 로봇 쓸 때 정한다. 끝나면 dz_sag·손가락–바닥 여유·잡음·들기 전류를 보고한다.
