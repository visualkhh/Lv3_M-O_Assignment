# BIN-RELOC-02 코드 보고 (12-11, 「VLA 261210 1」)

- 설계 요청서 `BIN_RELOC2_REQUEST_20261211.md`(95bbba02)는 Lv3 Q1~Q4 승인을 받았다.
- 이 보고는 그 코드 조건 (a)~(d)를 반영한 후보다.
- **공유 pi/·tests/는 바꾸지 않았다. Pi에도 넣지 않았다.** 후보는 `artifacts/bin_reloc2_v1`에만 있다.

## 1. 기준과 후보

| 항목 | SHA |
|---|---|
| 기준: Pi·공유 pi 설치판(4의 FRONT-FRAC-01, 12-11 11:50) | 75cd37fe |
| 패치 `patch_bigreloc.py` | 0a5cc111 |
| 후보 `search_spin_bigreloc.py` | 96948511 |
| 시험 `test_bin_reloc2.py` | 2da502c1 |
| 끝까지 가짜 시험 `test_bin_reloc2_e2e.py`(Lv3 조건 1) | 09c7c513 |
| 복사 트리 회귀 `run_in_copy_tree.sh` | d2591aad (75cd37fe 회귀 때 bee1a72f) |
| 재생 `replay_realign.py` | 49d9bc18 |

- 설치 순서는 2 FAR-LOOK → 1 BIN-RELOC-02다(2 동의).
- FAR-LOOK `patch_far_look.py`는 deliver·bin_reloc·thin_near_groups를 건드리지 않는다.
  - 75cd37fe → FAR-LOOK(d75a72ab) → 이 패치로 얹어도 충돌이 없다(2b1ffe27, test_bin_reloc2 0 FAIL).
  - 실제 설치는 FAR-LOOK 설치판 위에 다시 얹고, 새 SHA와 회귀 결과를 보낸다.
- 첫 후보 e66af301(같은 폴더 `old_e66af301/`)은 철회했다.
  - bin_reloc 인자를 바꾸고 새 함수를 main·모듈에 둬서 공유 시험 5개(test_front_frac·test_bin_deliver·test_near_closer·test_sensor_wait·test_thin_near)를 깼다.
  - 지금 후보는 공유 시험을 하나도 고치지 않고 통과하도록 구조를 바꿨다.

## 2. 바꾼 곳

1. **모듈 상수와 순수 함수**(numpy만 씀. 시험이 모듈 문장만 따로 실행해도 됨)
   - `RELOC_BIG_D .50`, `RELOC_BIG_TH 25°`(Q1)
   - `RELOC_MS_STARTS`: odom 시작값에 (0,0,±10°), (0,0,±20°), (±.15,0,0), (0,±.15,0)을 더한 8개(Q2)
   - `RELOC_MS_D .03`, `RELOC_MS_TH 1°`(Q2)
   - 함수: `se2_gap`, `ms_inits`, `ms_others`
2. **`bin_reloc()`**: 이름·인자·판정 줄·RUNLOG는 그대로다. 두 줄만 더했다.
   - 시작에서 `ref.pop('big', None)`: 지난 후보를 버린다.
   - 품질 통과 뒤 Q4를 넘으면 `ref['big'] = dict(pts, P, D, T, G, sh, th)`를 남긴다. 반환은 전과 같은 `(None, '보정이 큼(…)')`이다.
3. **deliver 안**
   - **`follow_route(face, use_seen)`**: 운반 경유점 반복을 그대로 함수로 뺐다. `use_seen`은 반복 뒤에 쓰지 않는다.
   - **`reloc_big(why1)`**(B1·B2·B3)
     - 큰 보정 상한 밖이면 거부하고 ICP를 돌리지 않는다.
     - 상한 안이면 `lo_quiet` 뒤 시작점 8개로 `icp_remote`를 돌린다. 각 결과는 bin_reloc와 같은 판정이다: `reloc_front_check(pair_d=NS.ICP_PAIR_D)` → `NS.icp_ok(정면 짝)` → 상자 안 짝 ≥ `BIN_REF_MIN`.
     - 품질 통과인데 본 답과 3 cm·1° 밖인 답이 있으면 '모호' → 거부한다.
     - 없으면 `lo_apply(G)`·`LT.reset`을 하고 후보를 지운다. `finally`에서 `LO['pause']=False`로 둔다.
     - RUNLOG `bin_reloc_big`: 시작점별 ok·rms·정면 짝·상자 짝·차이, **`ms_dt`(8회 ICP Pi 실측 시간, Lv3 (b))**, n_other.
   - **`realign_big(first, why1)`**(B4·B5)
     - 고친 B(=BREF[0], lo_apply가 그 자리에서 고침)로 정렬점을 다시 계산한다.
     - `NS.plan_carry(SEEN, 지금 자리, 정렬점, start_free_r=NS.START_FREE_R)`로 길을 찾는다. 없으면 ALIGN_TRY_STEP .025씩 당겨 ALIGN_LO .30까지 찾는다.
     - **같은 `follow_route`로 간다**. 그다음 정면으로 `rotate`, 사진 `binrealign`, `bin_reloc()` 1번 순서다.
     - 두 번째도 크면 bin_reloc가 None을 돌려주고, realign_big은 큰 보정을 다시 부르지 않는다 → 13.
     - RUNLOG `bin_realign`.
   - **호출 자리**(비근접 분기, A7이 보는 두 줄 `rotate(turn)` / `res_rl, why_rl = bin_reloc()`는 그대로): 그 뒤에 `if res_rl is None and REF[0].get('big')` → `reloc_big` → 받으면 `realign_big`을 둔다. 반복문 밖이라 한 실행 1번(Q3)이다.
   - 근접 분기(bin_near·near_closer)는 그대로다.
4. **thin_lidar 기록**(§3)
   - `thin_near_groups(..., foot=(−.205, .077, −.155, .155))`: 기본값은 FOOT와 같은 숫자다(시험이 이 함수만 따로 실행하므로 이름 대신 숫자를 씀. D3이 같음을 확인).
   - 차체 바닥 안 점은 묶음에 넣지 않는다. `foot=None`이면 전과 같다.
   - `scan_xy`·`lidar_cluster_keep`(판단 입력)은 바이트 단위 AST가 기준과 같다.

## 3. Lv3 코드 조건 확인 (`test_bin_reloc2.py`, FAILS 0)

- **(a) 두 번째 재고정도 상자 조건, 옮겨진 수거함 → 13**
  - A1: 105913 지금 scan에서 기억한 수거함 둘레 점 30개를 빼면 벽은 맞아도 상자 안 짝이 0 < 8 → 거부된다.
  - A2: bin_reloc의 상자 짝 막이는 그대로다. 큰 후보는 품질 통과 뒤 Q4를 넘을 때만 남는다.
  - A3: reloc_big 시작점 판정도 정면 짝·상자 짝 ≥ 8이다.
  - A4: 다시 간 정렬점은 `bin_reloc()` 1번이고, 큰 보정을 다시 하지 않는다.
  - C2: 두 번째도 크면 거부한다.
- **(b) 8회 ICP 시간 기록**
  - B2: RUNLOG `bin_reloc_big.ms_dt`. PC 재생은 .077 s였고, Pi 값은 첫 실물에서 보고한다.
- **(c) 다시 가기도 운반과 같은 경로**
  - S1: `follow_route` = `carry_goto` + `Detour`(본 바닥 칸 안 우회)
  - S2: `carry_goto` 안에 `check_wheels`(센서 끊김·SENSOR-WAIT), `carry_watch`, `carry_blocked`(막힘·Pi 정지 대기), `carry_turn`이 있다.
  - S3: follow_route 호출이 2곳(운반·다시 가기)이고, realign_big 안에 `carry_goto`·`send`가 없다.
  - S4: reloc_big·realign_big 호출은 각 1곳이고 반복문 밖이다.
  - S5: 비근접 분기의 rotate+bin_reloc는 그대로이고, 그 뒤에만 큰 보정이 있다.
  - S6·S7: 75cd37fe 대비 main 안에서 바뀐 함수는 bin_reloc·deliver뿐이다. 모듈 함수는 새 3개 + thin_near_groups뿐이다.
- **(d) FOOT 빼기는 기록만**
  - D1: 112820 꼴(r .116~.126) 점이 묶음에서 빠진다(3→1).
  - D2: scan_xy가 기준과 같다.
  - D3: 기본 foot = FOOT.
  - D4: lidar_cluster_keep은 FOOT와 무관하다.
- **실물 재생**
  - R1: 105913은 rms .0101, 정면 짝 .954, 상자 안 짝 16/19, 보정 .354 m·15.0°다. 품질 통과·Q4 초과·큰 상한 안이다.
  - R2: 105913의 시작점 8개 중 품질 통과 6개가 모두 같은 답이다(다른 답 0).
  - B1: 받아들여져 lo_apply 1번, LT.reset, LO 쉼 풀림, 후보 지움.
  - R3: 112820은 보정 .014 m라 큰 보정 경로를 타지 않는다.
- **거부 경우**
  - B3: 상한 .50 m 넘음 → 거부, ICP 안 돌림
  - B4: 26° → 거부
  - B5: 품질 통과 다른 답 1개(5 cm) → 모호 → 거부, lo_apply 0, LO 쉼 풀림
  - B6: 후보 없으면 아무것도 안 함
  - C1: 길 없음(.40→.30 5번) → 거부, 이동 0
  - C3: 두 번째 통과 → 정면 방향으로 다시 가서 넣기로 간다.

**공유 test_bin_deliver 71e71d8a의 Q4 .22 m·12° 경우**
- 이제 reloc_big까지 간다.
- 그 시험의 fake_icp는 시작값에 넣은 어긋남을 곱해 돌려주므로, 시작점 8개가 모두 품질 통과인 다른 답이 된다 → '모호' → 13.
- 결과(13·재고정 뒤 바퀴 0·되돌리기 놓기·'보정이 큼' 문구)는 전과 같아서 공유 시험은 고치지 않았다.
- 큰 보정을 받아 다시 가는 경로는 위 B1·C3(실물 재생·가짜 이동)이 시험한다. test_bin_deliver 하네스로 넣기까지 이어지는 끝까지 시험은 없다(가짜 ICP가 시작값을 따르지 않음). 필요하면 하네스에 시작값을 따르는 가짜 정합을 넣어 추가하겠다.

## 4. 105913 재생: 고친 정렬점까지 길 (`replay_realign.log`)

- 본 바닥 지도는 Pi `seenmap_20261211T105913.npz`(운반 시작 때 저장본, 7829e5f1)에 큰 보정 G를 곱해 썼다.
- 결과: 고친 수거함 중심 (−1.046, −.164), 로봇 (−.608, .292) yaw −171°, 정면 −156°.
- 정렬점 앞 끝 바깥 .45 m가 로봇에서 .24 m이고, 본 바닥 길이 있다(1점, 회전 원 .29).
- 한계: 운반 중 LO 보정은 저장본에 없어 근사다.

## 5. 복사 트리 회귀

- 기준 75cd37fe → patch_bigreloc → 후보 96948511을 복사 트리에서 돌렸다.
- 시험 57개(공유 tests 전부 + test_bin_reloc2), **실패 0**. 요약은 `regress_summary.txt`(eaec9d90)다.
- 공유 시험 판: test_front_frac 8b721503, test_bin_deliver 71e71d8a. T7 INSTALLED만 후보 SHA로 바꿔 돌렸다.
- test_bin_deliver Q4 .22 m 경우의 내려놓기 사유(`reg_test_bin_deliver.txt`):
  `정렬점 라이다 재고정 실패(보정이 큼(중심 22.0 cm, 회전 +0.0° > 20 cm·10°); 여러 시작점 8개 중 8개가 품질 통과인데 다른 곳 → 정합이 모호함)`
  - 하네스의 가짜 정합이 시작값을 따라가서 생긴 '모호'다(§3 끝).

## 6. 알려진 한계

- **대칭 벽**: 품질 통과 다른 답이 없으면 받는다. 시작점 8개가 못 닿는 먼 대칭(±.15 m·±20° 밖)은 못 잡는다. 큰 보정 상한 .50 m·25°가 그 범위를 줄인다.
- **다시 가는 길**: 고친 정렬점으로 가는 길은 이미 본 바닥 칸만 쓴다. 지금 자리 둘레는 출발 면제 .20이다.
- **값의 출처**: .50 m·25°, 8개·3 cm·1°, 1번은 모두 Claude 제안값이다(사용자에게 알림).

## 7. Lv3 조건부 승인(12-11)과 조건 1 반영

- Lv3: 조건부 승인. 조건 1(필수)은 '큰 보정 받음 → 고친 정렬점으로 다시 감 → 두 번째 재고정 작은 보정 통과 → 넣기(0)'까지 가는 가짜 시험이다. 시작값을 따르지 않는 가짜 정합으로 한다.
- 설치 절차(Lv3): FAR-LOOK(+auto_teach) 설치판 위 새 SHA와 함께 세 가지를 보낸다: 조건 1 PASS, test_bin_reloc2 FAILS 0, 복사 트리 전체 회귀 실패 0. 셋 다 되면 재검토를 기다리지 않고 87349677로 1회 설치한다. 하나라도 실패하면 설치하지 않는다.
- **`test_bin_reloc2_e2e.py`(09c7c513), 96948511에서 FAILS 0**
  - 하네스: 공유 test_bin_deliver.py의 run_deliver 정의까지를 그대로 읽어 쓰고, 가짜 정합만 바꿨다.
  - 가짜 정합: 첫 정합 때 '기억값 + (dx, dy, dθ)'를 참 수거함으로 고정한다. 답은 지금 자리·지금 기억값으로만 정한다(init 안 씀).
  - E0~E7(옆 .30 m, 옆 .25 m·12° 두 경우):
    - 종료 0, 넣기
    - 시작점 8개 모두 같은 답, 큰 보정 받음
    - **lo_apply는 큰 보정 1번 + 두 번째 재고정(기존 Q4 경로) 보정 0 1번뿐**
    - 두 번째 재고정 shift 0 통과
    - **큰 보정 뒤 두 번째 정합 전까지 바퀴 명령 132·159개가 모두 carry_goto(follow_route) 또는 rotate 안이다. 밖 0**
    - **bin_final 판정이 그대로 돈다**(옆 0 ≤ .074, 안쪽 .075 ≥ .06, 입구 반폭 .12)
    - 넣을 때 쓴 수거함 중심 = 참 수거함
    - 사진 binrealign
  - E8: 본 바닥 길 없음 → 13, 넣기 없음, 큰 보정 뒤 전진 0
  - E9: .55 m(상한 밖) → 13, lo_apply 0, 시작점 ICP 0
  - E10: .10 m → 기존 Q4 경로, 0
