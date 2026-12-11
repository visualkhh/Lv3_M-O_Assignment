# 수거함 보기 자세 실물 1회 명령서 (12-10 낮, BIN-LOOK-V1)

> **【12-11 지금은 임시로 v2t 드라이버】** 사용자 결정("v2t로 임시 되돌려서 자료만들어도 학습에문제없으면 임시 롤백해서 쓰고 있자")으로 2가 `capture_env_v2t.bash`를 v2t 판(390b5c43)으로 되돌렸다. v2u 판은 `capture_env_v2t.bash.v2u_143f0d80`에 있다. 되돌린 이유: v2u 설치 때 집기 시작 스크립트(start_pick_demo(_360).sh)의 확인 줄이 v2t만 받아 "중단: p3_capture_hardware 가 새 드라이버(v2t)가 아님"으로 launch가 안 됐다(1의 설치 범위 결함). 고친 생성기 make_demo_launch.py 59640778(v2t·v2u 둘 다 받음)은 Lv3 회신 대기다. 지금 v2t에서는 시작 검사가 통과하지만 `WHEEL-WRITE-DIAG` 줄은 나오지 않는다(아래 grep 결과 0줄이 정상). v2u로 다시 돌리는 것은 고친 판 설치 뒤 사용자가 정할 때만 한다. 원주 촬영 시작 스크립트(start_capture_v2t.sh·start_capture_360.sh)도 v2t만 받으므로 v2t 상태에서만 시작된다.
>
> **【12-11 드라이버 overlay v2u 설치 — WHEEL-WRITE-DIAG-01, Lv3 조건부 승인·사용자 "괜찮으면 바로 올려 launch껐어"】** **설치 완료 12-11 11:40**(Pi 빌드 1회, 스크립트 `p0p4_overlay_build_v2u.sh` 10dc1da6, P1 검사 OK·ldd not found 0, libp3_capture_hardware.so 8b030c07). launch·search_spin 명령은 그대로다(같은 `capture_env_v2t.bash`를 source).
> - 바뀐 것: `~/p3_capture_runtime_v13l/capture_env_v2t.bash` 5번째 줄만 `p3_capture_overlay_v2t` → `p3_capture_overlay_v2u`로 바꿨다. 수정 전 사본은 `capture_env_v2t.bash.v2t_backup`(SHA 390b5c43), 수정 뒤 SHA 143f0d80. v2t 폴더는 그대로다.
> - 동작: 읽기·바퀴·팔·그리퍼 통신이 한 번 실패하면 같은 값을 1회 다시 보낸다. 두 번째도 실패하면 지금처럼 하드웨어가 꺼진다(팔 토크 유지, 자동 재활성화 없음). 늦게 온 응답은 길이를 확인해 건너뛴다.
> - 되돌리기(launch 끈 뒤, Pi 한 줄):
>   `cp ~/p3_capture_runtime_v13l/capture_env_v2t.bash.v2t_backup ~/p3_capture_runtime_v13l/capture_env_v2t.bash && sha256sum ~/p3_capture_runtime_v13l/capture_env_v2t.bash`  (390b5c43이면 v2t로 돌아감)
> - 실행 뒤 보고(Lv3 조건 2): launch를 끄기 **전**에 Pi에서 아래를 실행해 나온 줄을 붙여 준다. ros 로그는 /dev/shm이라 전원을 끄면 사라진다.
>   `grep -h "WHEEL-WRITE-DIAG" $(ls -t /dev/shm/ros_log/ros2_control_node_*.log ~/.ros/log/ros2_control_node_*.log 2>/dev/null | head -1) | tail -20`
>   - 보는 것: `retries ok`, `late replies skipped`, 전압 min/max. 재시도가 한 번이라도 났으면 그 줄(시각·전압)도 함께 보고한다.
>
> **【12-11 16시 지금 Pi 판】 search_spin d18e124a** = 1c6bc567 + J1-ENTRY-01(3, `--lying-j1` 기본 꺼짐, 7bf135f7) + ROAM-SEARCH-02(4, `--mem`일 때만). 이 명령서의 --bin 명령은 두 옵션을 쓰지 않아 동작이 1c6bc567과 같다. Pi에 lying_j1.py 1f1b716b·roam_mem.py d8a6e0d0이 함께 있어야 시작된다(설치 스크립트 f1b7c7d0이 넣음).
> 이전: **search_spin 1c6bc567**(「VLA 261211 2 - 교사학습」 SEARCH-DIR-01 설치 = 17a65a71 + 찾기 회전 방향 `--search-dir`, 기본 left. 이 명령서의 --bin 명령은 옵션을 안 넘기므로 아래 17a65a71 줄과 동작이 같다.)
>
> **【12-11 15:17 Pi 판(이전)】 search_spin 17a65a71 + roam_mem.py 26f7d5fa**(「VLA 261211 4 - 미션」 설치. ROAM-SEARCH-01 (a) Lv3 Q1~Q3 승인, 설치 스크립트 f1fd0b1a 1회). = bc5148fa + 기억 표(`--mem 파일`을 줄 때만 동작: 수거함 찾기 중 본 물품 덩어리·태그를 기억하고, 물품 찾기 한 바퀴 실패 뒤 그 자리로 본 바닥 길을 따라 다가가 다시 찾음). **이 명령서의 --bin 명령은 `--mem`을 넘기지 않으므로 bc5148fa와 동작이 같다.**
>
> **【12-11 13시 전 Pi 판(지금 판의 아래)】 search_spin bc5148fa·make_demo_launch 59640778**(4가 설치. Lv3 SEEN-MOVE 승인. 87349677 1회). bc5148fa = 2b1ffe27 + `--move` 전진(>0) 중 깊이 카메라 낮은 장애물 검사(LOWOBS 기본 켬, `--no-lowobs`면 전과 같음). 이 명령서의 --bin 명령은 그대로다.
> - LLM 대화의 "전진"(--move)도 검사한다. 출발 전 깊이를 1~3 s 쌓고, 2장 미만이면 전진하지 않고 **종료 2**(바퀴 0)다. 가는 중 앞 띠에 낮은 물체(3~40 cm)가 보이면 바퀴를 세운다(우회 없음). `--guard`가 없으면(LLM 대화·미션) 비켜질 때까지 **계속 기다린다**(30 s마다 "아직 막힘", Ctrl+C면 130, 기다린 시간은 시간 초과 10에 안 셈). 사진 `lowobs` 3장까지. 후진은 전과 같다.
> - **알려진 한계(13시 미션에서 드러남)**: 막힌 칸은 카메라가 그 칸에서 바닥만 다시 볼 때 지워진다(시간이 지나도 저절로는 안 지워짐). 그 칸이 카메라 사각(범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안)이나 화면 밖이면, 사람이 치워도 계속 기다릴 수 있다. 그때는 Ctrl+C로 끝낸다.
> - make_demo_launch 59640778: 집기 launch 시작 검사가 드라이버 overlay v2t·v2u를 둘 다 받는다(v2u 설치 뒤 "새 드라이버(v2t)가 아님"으로 멈추던 것 수정, Lv3 V2U-LAUNCH-FIX-01). 지금 드라이버는 사용자 결정으로 임시 v2t다.
>
> **【이전 판(12-11 12:10)】 search_spin 2b1ffe27**(1이 설치. Lv3 BIN-RELOC-02 승인. 87349677 1회, Pi 백업 `backup_261211121051`(d75a72ab)). auto_teach bf6a5a3d는 그대로다. 2b1ffe27 = d75a72ab + --bin 정렬점 큰 보정이다. 정렬점 라이다 재고정이 품질은 통과했는데 보정이 .20 m·10°를 넘으면, 전에는 바로 13이었다. 이제는 .50 m·25° 안이면 시작점 8개로 정합을 다시 돌린다. 모두 같은 답이면 받아들여 고친 정렬점으로 본 바닥 길을 따라 다시 간다(한 실행 1번). 그 자리에서 한 번 더 재고정(.20 m·10° 그대로)한 뒤 넣는다. 다시 갈 길이 없거나, 다른 답이 나오거나, 두 번째도 크면 전처럼 13(그 자리에 내려놓고 끝)이다. --bin 명령은 그대로다.
> - 실행 뒤 보고: 실행 기록(pick_<run>.json) RUNLOG의 `bin_reloc_big`(ms_dt = Pi에서 8회 정합 시간, starts, n_other)과 `bin_realign`(다시 간 길, 두 번째 재고정)이 있으면 그 줄, 종료 코드, 넣기 결과. 사진 `binrealign`이 다시 간 정렬점 사진이다.
> - 기록만 바뀐 것: 끝 줄 thin_lidar의 가까운 묶음에서 차체 바닥 안 점(자기 몸)은 뺀다(판단에는 안 씀).
>
> **【이전 판(12-11 12:06)】 search_spin d75a72ab·auto_teach bf6a5a3d**(1이 설치. Lv3 FAR-LOOK-01 최종 판 승인. 87349677 1회, Pi 백업 `backup_261211120607`(75cd37fe)). d75a72ab = 75cd37fe + 2의 먼 물품 확인(물품 후보가 .90~1.40 m면 멈춰 보기 자세로 카메라를 들어 확인). auto_teach는 2의 LYING-TEACH-01(세운 캔 못 찾으면 누운 캔 집기). --bin 명령은 그대로다.
> - **알려진 한계(FAR-LOOK)**: 먼 물품(.90~1.40 m)을 찾으면 접근이 최대 약 1 m다. --speed .5면 40 s 상한까지 여유가 약 4 s다(넘으면 그 자리에서 다시 재기로 이어감). 먼 의심마다 팔을 들어 확인하는 데 약 8 s가 든다.
>
> **【이전 판(12-11 11:50)】 search_spin 75cd37fe**(4가 설치. Lv3 FRONT-FRAC-01 승인. 87349677, Pi 백업 `backup_261211115034`(b34d9c00)). 75cd37fe = b34d9c00 + 정렬점 라이다 재고정의 짝 비율을 정면 ±90° 점으로만 세고(뒤쪽 사람·선 때문에 거부되지 않게), 기억한 수거함 자리에 짝인 점이 8개 미만이면 거부(수거함이 옮겨졌을 수 있음). 실행 기록 bin_reloc에 frac_front·n_front·n_bin_now·n_bin_ok가 더 남는다. --bin 명령은 그대로다.
>
> **【이전 판(12-11 11:20)】 search_spin b34d9c00**(3이 설치. Lv3 O4-NEAR-01 승인. 87349677, Pi 백업 `backup_261211112037`(d5056462)). b34d9c00 = d5056462 + 누운 물품을 .50 m보다 멀리서 찾으면 .45 m까지 다가가 다시 찾기(pick_lying 안만). --bin 경로와 명령은 그대로다.
>
> **【이전 판(12-11 11:06)】 search_spin d5056462**(Lv3 O4-FRESH-01·THIN-NEAR-01 합친 판 승인. 사용자 "launch껐고 설치해" 뒤 87349677로 1회 설치, Pi 백업 `~/p3_demo_search/backup_261211110635`(38f15d72)). d5056462 = 38f15d72 + 가까이서 뺀 라이다 점 기록(1의 THIN-NEAR 65284c71) + 회전 전 센서 신선도 확인(3의 patch_fresh a00762fb). 명령은 그대로다.
> - 실행이 끝나면 화면에 `[라이다] 가늘어서 장애물로 안 본 점: 0.6 m 안 N개·1.5 m 안 M개` 한 줄이 나온다. 위치는 실행 기록 thin_lidar.near_closest(가까운 순 40개)에 남는다. 첫 실물 몇 회는 Lv3에 보고한다.
> - 3의 Lv3 보고 항목: RUNLOG fresh_wait 줄, rotate 시작이 늦어진 정도.
>
> **【이전 판(12-11 10:26)】 search_spin 38f15d72**(Lv3 LIDAR-CLUSTER-01 승인. 사용자 "라이다 보완 설치 먼저 하자 launch 껐어" 뒤 설치 스크립트 87349677로 1회 설치, Pi 백업 `~/p3_demo_search/backup_261211102552`(6bdd5f61)). 38f15d72 = 3의 O4-STRAIGHT-01 승인판 edec92a1(6bdd5f61 + 누운 물품 끝 쪽 자리 직선 이동) + 라이다 덩어리 기준(1b946658). 명령은 그대로다.
> - 라이다 점은 이웃 점과 3 cm 안으로 3개 이상 모여야 장애물로 본다. 적용하는 곳: 회전 궤적 검사, 막혔을 때 후진·회전 계획, 운반 우회, 뒤 띠. 운반 중 앞 통로(사용자 "지금처럼 점 1개도")·Pi 앞 .30 정지·기록 그림은 모든 점을 그대로 쓴다.
> - 정렬점 재고정 재생 기록이 남는다: 사진 폴더 `binref_<run>.json`·`binreloc_<run>.json`·`binalign_<run>_scan.png/json`. 실행 기록 끝에 `thin_lidar`(가늘어서 뺀 점 수)가 남는다. 첫 실물 몇 회는 이것을 Lv3에 보고한다.
> - **알려진 문제(Lv3 조건 1)**: 가는 물체는 회전·후진 검사에서 안 보일 수 있다. 사용자 답: 동적 장애물 크기는 정해져 있지 않다.
>
> | 라이다에서 거리 | 항상 못 봄 | 각도에 따라 보이기도 함 | 항상 봄 |
> |---|---|---|---|
> | .2 m | 폭 6 mm 미만 | 6~9 mm | 9 mm 이상 |
> | .3 m | 9 mm 미만 | 9~14 mm | 14 mm 이상 |
> | .5 m | 16 mm 미만 | 16~24 mm | 24 mm 이상 |
> | 1 m | 31 mm 미만 | 31~47 mm | 47 mm 이상 |
>
> 회전 때 부딪힐 수 있는 점은 대체로 라이다에서 .3 m 안이고, 후진 뒤 띠는 .4 m까지다. 앞 .30 정지(Pi)는 이 기준과 관계없다.
> (그 앞 판) **【12-11 11시 반】 search_spin 6bdd5f61**(Lv3 HELD-LIFT-01 승인, 사용자 "설치해 지금 비어있어" 뒤 설치. search_spin.py만 교체, 이전본 Pi `search_spin.py.2fa89042`): 잡았는데 빈손으로 판정하던 것(093130 — 눌린 빈 캔 + 360 화면 아래쪽 캔) 보완. 잡은 직후·들기 뒤 깊이 유효 변화 < .25 + 그리퍼가 목표 + .0005 이상에서 멈춤 → 잡음. 명령은 그대로. 한계: 닫기가 3 s 시간 초과로 목표 전에 끝나면 빈손을 잡음으로 볼 수 있음(빈손 운반, 안전 문제 아님). 첫 실물 몇 회는 RUNLOG lift_check의 dv·grip_over_tgt를 사진과 대조해 보고.
> (그 앞 판) **【12-11 10시】 search_spin 2fa89042**(Lv3 R3-FIX-01 승인·Pi 설치, launch 켠 채 search_spin.py만 교체, 이전본 Pi `search_spin.py.05dfc64d`): 05dfc64d에서 수거함 정렬점 다시 맞추기(near_closer)가 `NameError r3`로 종료 1(운반 자세로 멈춤)이던 것만 고침. 명령은 바뀐 것 없음.
> (그 앞 판) **【12-11 설치됨 09:09】 search_spin 05dfc64d**(Lv3 설치 승인, 「VLA 261210 1」이 스크립트 87349677로 1회 설치, Pi 백업 `~/p3_demo_search/backup_261211090855`). search_spin이 불러오는 파일 전체가 PC 승인본과 같다: nav_seen 23f76db7·yolo_check 94e79b7a·auto_teach cf9f68e2·bin_tags 5ad27081·lying_grasp 7f14cbd7·lying_pick c6e42fc8·orbit_auto_roi 1d2875a6·camera_scale 230a8bdd·표 8a361a05, v13l의 arm_ik 75fe011c·orbit_simple_ctl 61b4cc6a·orbit_simple_v2 7b324940. **§0 설치는 이미 끝났으니 다시 하지 않는다.** 아래 86160748 줄은 이전 판이다.
> - 05dfc64d에서 --bin이 달라지는 점:
>   - 운반 중 180° 가까운 회전은 수거함 쪽으로 돈다. 라이다 점에 막히면 0.5 s마다 다시 보고, 비면 이어 돈다(TURN-SIDE).
>   - 정렬점에서 수거함을 못 맞추면 .30 m까지 다가가 한 번 더 맞춘다(NEAR-CLOSER).
>   - odom·관절·라이다가 끊기면 바퀴를 세우고 5 s 기다린다. 다시 오면 계속하고, 안 오면 4(SENSOR-WAIT, 5 s는 Claude 제안값, `--sensor-wait`로 바꿀 수 있음).
>   - `--turn`·`--move`가 시간 초과면 10(TIMEOUT-RC).
>   - 임시 태그 대응표면 '임시 대응표(실제 대응 아님)'로 표시한다.
>   - 그 밖에 「VLA 261210 2」의 찾기 확인 3장 조기 종료·접근 중 낮은 장애물·세운 찌그러진 물품 높이 하한, 「VLA 261210 3」의 누운 물품 잡기(--shape measured, 기본 꺼짐)가 들어간다.
> - 명령은 바뀐 것 없다.

> **【12-10 밤 최신 Pi 판】 search_spin 86160748·yolo_check 94e79b7a**(「VLA 261210 2」 Lv3 YOLO-LINK-01): 89bd89ce 그대로 + `--yolo`(기본 꺼짐, 찾기 확인 단계만). 이 명령서의 명령은 바뀐 것 없음.
>
> **【12-10 밤 늦게 최신 Pi 판】 search_spin 89bd89ce·nav_seen 23f76db7**(「VLA 261210 1」 Lv3 BIN-WALL-FIT-01 승인·설치): 87db2d26 그대로 + `--bin` 정렬점에서 벽에 붙은 수거함을 라이다로 맞추는 방식만 바뀜(방 벽을 뒷벽으로 잡지 않음, 가까이 맞춤 회전 창 ±16°). 라이다가 수거함을 못 보면 예전처럼 13(내려놓고 끝). 명령은 바뀐 것 없음.
>
> (그 앞 판) search_spin 87db2d26·nav_seen fcdedd09(「VLA 261210 1」 Lv3 BIN-RESET-02 승인·설치): 50ebef14(WALL-SPLIT·콜라 빨강 비율·Ctrl+C) 그대로 + `--reset` 원위치가 본 바닥 길이 없으면 지나온 길을 되짚어 출발 자리로 돌아감, 놓은 뒤 돌기 전에 곧장 .15 m 후진(못 하면 그 자리에서 끝), 무작위 자리는 돌아갈 길이 놓은 물품과 떨어진 자리만. `--reset` 없이 돌리면 동작 같음. 명령은 바뀐 것 없음.
>
> **【12-10 밤 최신 Pi 판】 search_spin 50ebef14·nav_seen fcdedd09**(Lv3 ITEM-COLOR-01 승인·설치, 「VLA 261210 2」): WALL-SPLIT-01(09758447, 벽 앞 콜라 덩어리 나눔) + 콜라 빨강 비율 확인(≥.08) + Ctrl+C 두 번 처리. 명령은 바뀐 것 없음.
>
> **상태: Lv3 BIN-LOOK-V1 조건부 승인 + PHOTO-LOG 조건부 승인(12-10). 설치·실행하는 search_spin은 **`37872659`** + **nav_seen.py `121b6474`** + **make_demo_launch `89822576`**(12-10 저녁 Lv3 WAIT-POLICY-01 승인: 운반 중 막힘 무한 대기(사용자)·--guard 대기 120 s. 그 전 45f2dcd5 = 12-10 17시 Lv3 CPU-GUARD-01 승인: 확인 3장(사용자)·라이다 위치 보정 250점·정지 10장 확인 동안 위치 보정/본 바닥 쉼·집기 launch에서 Pi 카메라 중계 뺌(사용자)·`--guard` 근접 물체 정지(자동 교사용, 기본 꺼짐)·후진 뒤 띠 검사. **Pi를 켜면 Claude가 설치한다 — 설치 끝 알림 뒤 launch를 켠다(새 launch여야 중계가 빠짐).** 그 전 `2a88005c` + nav_seen `cafca121`(12-10 16시 Lv3 승인: 정합을 자식 프로세스로(주 루프 굶김 수정)·다시 재기까지 물품 자리 LO 보정·확인 실패 상세 기록). 그 전 `e5286d98`+nav_seen `aef1c9a9`(12-10 16시 Lv3 SEEN-FLOOR-V1 승인: 라이다 위치 보정 LO·본 바닥 지도 운반 길·정렬점 라이다 재고정(카메라 다시 보기 대신)·앞 통로 = 남은 길 포함). 그 전 `4b7bff39`(12-10 15시 Lv3 조건부 승인: --home 팔만 정면 복귀(운반 쪽은 들기 경유, H1). 그 전 `6abbad2d`: 운반 통로 검사 길이 = min(.35, 남은 거리+.10). 그 전 `f0d05b88`: 들어 올린 뒤 새 깊이 프레임으로 들림 확인(L1). 그 전 `44e18262`: 카메라 기울기 4.35° 보정·내린 뒤 처짐 보정(같은 phi만, ≤.03 m). 그 전 `8ebca21a`: 집는 자리 카메라 재기 없음·다시 잰 값+odom, 잰 뒤 이동 >.20 m면 14. 그 전 `97d30aba` 다시 재기 바닥 z<.03, `8b6fdffb` 보기 자세 시작, `6cc6b29e` 12-10 14:3x BIN-TAG: 수거함은 AprilTag 30~32로만 인정·물품 찾기에서 같은 장 태그 수거함 .25 m 안 제외·`--bin-probe 초` 정지 태그 시험, Lv3 승인). 그 이전은 `ce72d214`(12-10 14:1x 즉석 2차: f6775f71 + 수거함 높이 하한 .10·물품 찾기에도 끊기. 1차 f6775f71: 수거함·벽 덩어리 끊기) 하나다. 그 이전은 `d4de2aa8`(6742a17a에 Lv3 P1 사진 저장 시간 기록을 더한 것). e343a7f4·6742a17a는 설치하지 않는다.** 찌그러짐 촬영이 끝나고 배터리를 충전한 뒤, 사용자가 "로봇 사용 가능"으로 정하고 실행한다. `FIRST_BIN_RUN_COMMANDS_20261210.md`는 쓰지 않는다(오전 기록용). 찌그러짐 촬영이 끝난 뒤, 사용자가 "로봇 사용 가능"이라고 정하고 직접 실행한다. 이전 명령서 `FIRST_BIN_RUN_COMMANDS_20261210.md`(42d53743)를 대체한다.
> - 12-10 사진 기록(e343a7f4 → 6742a17a → **d4de2aa8**, 판단·동작은 같고 기록만 추가. 사진 한 장마다 정지 상태에서 0.15 s 더 쉰다):
>   - 인지 단계마다 사진(컬러 jpg·깊이 png·메타 json)을 남긴다: 시작(start), 보기 자세 도착(binlook), 의심(suspect), 확정(found), 거절(reject), 한 바퀴 못 찾음(notfound), 수거함 기억(binseen), .42 m 다시 재기(remeasure), .30 m 도달(finalmeasure), 집기 직전(prepick), 집은 뒤(grasp), 운반 자세(carry), 되짚기 경유점(carrywp), 막힘(blocked ≤3), 정렬점 도달·다시 보기(binalign), 내려놓음(binputback), 넣기(bindrop·binafter), 끝(end, 정지·실패 포함).
>   - 사진마다 저장에 걸린 시간을 남긴다. 물품을 든 채 찍은 사진이 1 s를 넘으면 실행 기록에 경고를 남긴다(SD 쓰기 멈춤 확인용, Lv3 P1).
>   - 화면 글은 사진과 별개로 `reports/console_<run>.log`에 그대로 남는다. 실행 기록은 `reports/pick_<run>.json`(같은 run id)이고, 사진 메타에도 run id가 있다.
> - 바뀐 것(search_spin 42d53743 → **e343a7f4**):
>   - 수거함을 찾을 때만 손목(j4)을 0.20 rad 들어 카메라가 20° 아래를 본다. 찾은 뒤(못 찾아도) 정면으로 돌아온다.
>   - 수거함 찾기 범위는 **로봇 중심 .50~1.35 m**다.
>   - 한 바퀴는 odom 400°(실제 약 367°)다.
>   - 팔 전류(effort)를 못 받으면 시작하지 않는다(종료 2). 운반 중에 못 받으면 든 채 정지한다.
>   - 어떤 종료든 RUNLOG를 남긴다.
> - **이번 목적:** 보기 자세로 찾기 → 콜라 집기 → 운반 → 정렬점에서 내려놓기(fail-closed)까지 실물로 확인한다.
>   - **넣기는 하지 않는다.** 정렬점에서 수거함을 다시 보는 단계(C1)는 든 자세 카메라로는 수거함이 안 보여 **종료 13(그 자리에 내려놓음)으로 끝나는 것이 예상된 결과다.** C1은 이 결과를 본 뒤 라이다 방식으로 설계한다.
> - Lv3 조건:
>   - **1회, 재시도 없음.** 2회째는 이 결과를 Lv3가 확인한 뒤에만 한다(I3).
>   - 콜라 세움, `--bin-max-carry 1.5`, PC arm_watch **f9e77a42**(12-11 Lv3 CODEX-AUDIT-EH-01: 처짐은 컨트롤러 명령 대비 — 명령이 1 s 멈춘 뒤 .10 rad 넘게 다를 때만, 두 값은 Claude 제안값. 시간 알림 꺼짐. 이전 aa2b2f18).
>   - **보기 자세 전이(손목 들기·내리기)를 눈으로 감시하고 Ctrl+C를 준비한다.**
>   - 【12-10 밤 사용자 결정 "배터리 조건 아예 없애", Lv3 UNFOLD-NOBATT-01 승인】 전압 하한 없음. 1번 `요약:` 줄의 전압과 시각은 기록만 한다. search_spin은 실행 중 전압을 못 본다. 운반 중 처짐이나 전류 경고가 보이면 바로 Ctrl+C.
>   - 팔 받칠 사람 1명. (12-10 밤 Lv3 FOLD-UNBAN-01: 접기 금지 해제 — 접을 때는 눈 감시·Ctrl+C·arm_watch, fold_stop 뒤 사람이 받치고 정상 종료 → 전원 OFF. 자동 Pi 종료는 없음.)
>   - 【12-11 정정】 아래 "좁은 해" 판단은 기울기 부호가 반대인 계산에서 나왔다('위로'가 실제로는 아래). 바른 부호로 보면 실제 카메라에서 −.20의 수거함 전체 보임은 .60~1.35(수거함 45° 돌림·위 5.15°까지), 태그는 .30~2.5 m다. 결과는 `artifacts/bin_look_tiltfix_v1/NOTE.md`. Lv3: −.20·R_MIN .50 유지.
>   - 이 −.20 자세는 이웃 후보(−.15·−.25)가 모두 기준에서 떨어진 좁은 해다. 실측 기울기 오차에 민감하므로 사진으로 화면 안 범위를 확인해 보고한다(Claude가 사진을 본다).
> - 카메라: **집기도 640×360 launch(`start_pick_demo_360.sh`)로 한다**(사용자 12-11 "realsense의 RGB카메라는 무조건 640*360"). 옛 줄 '480 launch·360은 녹화 전용(Lv3 S1)'은 쓰지 않는다. 녹화 때만 `--fps 15`(DATASET-REC R1). --bin 360 실물은 아직 0회라 태그 인식 거리(화면 글 `[태그] … 깊이 … m`)를 보고에 넣는다(480 최대 2.13 m, 360 추정 ≈1.6 m).
> - 이상이 생기면: Ctrl+C → 팔을 아래에서 받친다 → 보고한다. 같은 명령을 다시 돌리지 않는다.

## 터미널
- **T1 = Pi**: 펴기, launch.
- **T2 = Pi**: search_spin 실행.
- **T3 = PC**: 설치, arm_watch.
- **T4 = PC**: 기록 가져오기.

## 배치 (로봇을 켜기 전에 놓는다) — 거리는 **로봇 중심(바퀴축)** 기준, 범퍼는 중심 +7 cm
| 대상 | 조건 |
|---|---|
| 캔 수거함 | **로봇 중심 .55~1.30 m(범퍼 .48~1.23 m), 권장 범퍼 약 0.9 m 정면.** 입구(열린 앞면)가 로봇 쪽 |
| 다른 수거함 | 없음(경기장 밖이나 안 보이는 곳) |
| 콜라(세움) | 로봇 중심 .4~.9 m, 왼쪽 앞. **수거함에서 .65 m 넘게** |
| 다른 물품 | 로봇 .9 m 안에 두지 않음 |
| 로봇 둘레 | **.5 m 안에 벽·물건 없음**(특히 왼쪽 앞). 한 바퀴 못 찾으면 앞 .75 m가 비어야 전진 |
| 바닥 전선 | **로봇이 지나갈 바닥(로봇–콜라–수거함 사이)에 전선·케이블을 두지 않는다.** 12-11 run 094239에서 바퀴가 전선을 밟아 왼쪽으로 틀어짐(Lv3 기록 요청) |

## 0. 설치 (PC T3, 로봇 켠 뒤 1회만, search_spin이 돌지 않을 때)
> **【12-10 밤】 새 설치 묶음(Lv3 AUTO-TEACH-02 승인 + **TEACH-V2-01 승인**): search_spin **533f9827**·nav_seen **d6a1d824**·Pi pi_exec_cont **b3a135a2**(12-10 밤 SPEED-X2: 사용자 "팔과 주행 모두 지금의 2배" — search_spin --speed 기본 2.0(바퀴 .12 m/s·회전 .40·찾기 .30·든 채 .30 rad/s, 팔 이동 시간 ÷2), Pi twist 상한 .16/.40, Lv3 승인·Pi 설치. 79a45a38 = SELF-MASK 때 search_spin. d6a1d824 = SELF-MASK-01: 본 바닥 지도에 깊이를 넣을 때 그리퍼 손가락 덩어리+둘레 12 px를 뺌 — 손가락 가장자리 깊이 잡음이 차체 앞에 가짜 장애물로 찍히던 것, Lv3 승인·Pi 설치. e046d382 = SEEN-START-01: 운반 본 바닥 길 — 차체가 지나간 칸이 그전 장애물 표시를 지움 + 운반 출발 면제 .20(면제 칸도 장애물 칸은 못 지남, 우회 재계획은 .05), 사용자 결정·Lv3 승인·Pi 설치. f3536c0f = BIN-NEAR-LOOK-01: 9ffda98c + 정렬점에서 수거함 정면으로 돌 때 20° 덜 돈 자리 scan과 정면 scan을 합쳐 맞춤(든 물품 라이다 그림자 비키기, 사용자 제안)·내려놓기 문구 '지금 자리', Lv3 승인·Pi 설치. 9ffda98c 이전 내용: aec3f922 + 「VLA 261210 1」 BIN-NEAR-FIT-01 — 기준 scan에 수거함 점이 모자라면 운반하고 정렬점에서 라이다로 수거함 ㄷ자를 직접 맞춤(c9e04ce3) + 「VLA 261210 2」 AUTO-TEACH-CUTLOOK-01 — 화면 위 가장자리에 잘린 물품을 보기 자세로 다시 확인(9ffda98c), 둘 다 Lv3 승인·Pi 설치. 아래 nav_seen 0587b29c는 이전 판. aec3f922 = 「VLA 261210 2」 Lv3 AUTO-TEACH-SNAPHOME-01 승인·설치: 66da2854 + 찾기 직전 정면 설계 자세로 다시 맞춤·집기 뒤 복귀 목표 = 설계 자세. 66da2854 = 6f93b2dc에 VLA 교사 단계 기록 — 찾기·접근·운반 — 만 더함, 판단·동작은 같음. 6f93b2dc는 따로 설치하지 않음)·nav_seen 0587b29c·auto_teach bdc13a7a·bin_tags 5ad27081·C2 orbit_auto_roi 1d2875a6·camera_scale 230a8bdd(이 폴더 ~/p3_demo_search에 복사, v13l의 d8ca79a9는 그대로)·make_demo_launch 89822576·make_demo_launch_360 8a132d4f, 설치 스크립트 c30d248d(바꾸는 파일 backup_<시각>/에 먼저 복사, 480 launch는 Pi 카메라 relay 줄만 바뀌는지 확인). 승인 뒤 Pi를 켜면 Claude가 설치한다. 아래 37872659 판 줄은 이전 기록.**
> **12-10 저녁 판(search_spin 37872659·nav_seen 121b6474·auto_teach f2ca7ff5·make_demo_launch 89822576)은 Pi를 켠 뒤 Claude가 직접 설치한다(launch 꺼진 상태, 이전본 `search_spin.py.2a88005c`·`nav_seen.py.cafca121`·`pi_pick_demo.launch.py.relay` 보관). 사용자는 이 단계를 건너뛰고, 설치 끝 알림 뒤 Pi 터미널에서 `sha256sum ~/p3_demo_search/search_spin.py ~/p3_demo_search/nav_seen.py` 앞 8자리가 `37872659`·`121b6474`인지만 본다.**
> **launch를 켠 채 팔이 수거함 보기 자세에 남았을 때 복구(Lv3 12-10 14:4x)**: `unfold_only.sh`는 쓰지 않는다(launch가 켜져 있으면 거부, launch를 끄면 팔 토크 OFF). `search_spin.py --bin-probe 1`(또는 `--bin`)을 실행하면 보기 자세에서 팔을 안 움직이고 시작해 끝에 정면으로 돌아온다.
```bash
P3_PI=pa23@pa23.local bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/install_grip_table_to_pi.sh
```
- Pi 줄이 **`37872659…` search_spin.py / `121b6474…` nav_seen.py / `f2ca7ff5…` auto_teach.py(12-10 17시, 이전본 Pi `.2a88005c`·`.cafca121`·`.e5286d98`·`.aef1c9a9`·`.4b7bff39`·`.6abbad2d`·`.f0d05b88`·`.44e18262`·`.8ebca21a`·`.97d30aba`·`.8b6fdffb`·`.6cc6b29e`·`.ce72d214`·`.f6775f71`·`.d4de2aa8` 보관) / `8a361a05d759` gripper_tip_table_v1.json**이고, 마지막 줄이 **"표 SHA = search_spin 상수: 일치"**여야 한다.
- 다르거나 멈추면 실행하지 않고 그대로 보고한다. 다시 돌리지 않는다.
- Pi v13l의 orbit_auto_roi(d8ca79a9)는 바꾸지 않는다.

0-1. import 확인 (Pi, 1회):
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && python3 search_spin.py --help >/dev/null && echo "import 성공"
```
- `import 성공`이 나와야 한다. 오류(ModuleNotFoundError 등)가 나면 실행하지 않고 보고한다. (PC에서 v13l 모듈 d8ca79a9 사본으로 같은 확인을 통과했다.)

## 1. 펴기 (Pi T1, launch 꺼진 상태, 팔은 접힘)
1-0. 디스크 확인(Lv3 P2, 사진이 Pi `/`에 쌓임):
```bash
df -m / | tail -1
```
- 넷째 칸(남은 MB)이 **1000 이상**이어야 한다(12-10 낮 1145). 모자라면 펴지 않고 보고한다. Pi에서 아무것도 지우지 않는다.

```bash
sha256sum ~/p3_demo_search/smooth_arm_move.py
```
- 앞자리가 **`ebd87cfe`**여야 한다(12-10 밤 「VLA 261210 1」 Lv3 UNFOLD-NOBATT-01: 250a0110 + `--no-battery-check` — 시작 전압 거부·이동 중 11.5 V hold 없음, 전압은 기록만. unfold_only.sh **e16988d5**만 이 옵션을 넘김. 이전본 Pi `smooth_arm_move.py.250a0110`·`unfold_only.sh.ac9c8bb7`로 보관. 아래는 250a0110 설명: 12-10 밤 「VLA 261210 2」 설치: 8a22eac8 + 접기 fold_stop(Lv3 FOLD-UNBAN-01) + 잠금 파일 없앰(Lv3, 사용자 '쓸데없는 조건이나 제약 만들지말라고'). `--min-start-v` 옵션은 이 명령서에서 쓰지 않는다 = 기본 12.0. 이전본 Pi `smooth_arm_move.py.8a22eac8`·`.fa4717b3`·`.63bd2844`로 보관).
- 펴기 전에 팔 주변(브래킷·케이블·Pi 카메라)이 팔에 닿거나 눌려 있지 않은지 눈으로 본다.
```bash
bash ~/p3_capture_runtime_v13l/unfold_only.sh
```
- 끝의 `요약:` 줄을 기록한다. **battery_v ≥ 12.0**이어야 하고, 기록 파일 이름(`smooth_front_YYYYMMDDTHHMMSS.json`)이 그 시각이다.
- stopped·hold가 나면 팔 토크를 유지한 채 받쳐서 보고한다(250a0110부터 잠금 파일은 생기지 않고, stopped는 보고서에만 남는다). v13m으로 바꿔 펴지 않는다.

## 2. 집기 launch (Pi T1, 640×360 — 사용자 12-11 "무조건 640*360")
```bash
bash ~/p3_demo_search/start_pick_demo_360.sh
```
- D435 컬러 640×360·깊이 424×240@30. 화면 글 `[카메라] 640x360 fx 454.4 배율 0.750`이 보여야 한다. `640x480`이 보이면 Ctrl+C로 끄고 360 launch로 다시 켠다(실행하지 않는다).
- `start_pick_demo.sh`(480)는 쓰지 않는다.
- "subscriber is inactive"가 뜨면 실행하지 않고 보고한다.

## 3. 감시 (PC T3) — 실행 내내 켜 둔다
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py
```
- arm_watch에 '값 안 옴'·전류·처짐 경고가 없어야 한다.
  - (f9e77a42부터) 보기·집기·운반 이동만으로는 처짐 경고가 뜨지 않는다. '정상' 줄에 **'처짐 기준 명령'**이 보여야 한다. '시작 자세'로 나오면 팔 컨트롤러 명령이 안 오는 것이다. '전압 감시 안 됨'은 정상 표시다(launch에 전압 값이 없음, 저전압 경보 없음 = 전압 정상의 근거 아님).

## 4-L. (선택, 12-10 밤) 4번 실행을 LLM 대화로 하기 — Lv3 BIN-LOOK-LLM 승인(llm_pick_item_test 31f3b0c4)
- 4번과 같은 search_spin 명령을 PC의 LLM 대화 도구가 만들어 Pi에서 실행한다. 안전 조건(설치본 79a45a38 묶음, 펴기 전압 조건 없음(기록만), arm_watch 경고 없음, 정면 자세에서 시작)·흐름·종료 코드는 4번과 같다. 원하면 다시 말해 반복할 수 있고, 회전·이동("왼쪽으로 90도 돌아", "30 cm 앞으로")도 말할 수 있다. 사진·로그는 실행마다 남는다.
- **LLM이 만든 명령이 화면에 나오고 묻지 않고 바로 실행된다 → Ctrl+C를 준비한다.**
- 이 흐름은 "LLM이 말을 알아듣고 물품·수거함 여부를 정함 → 계산으로 움직이는 search_spin"이다. 학습한 VLA 모형은 아직 제어에 들어 있지 않다.
- PC T4에서(Ollama가 켜져 있어야 함, GPU에 다른 학습·Isaac 없음):
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207 && python3 llm_pick_item_test.py
```
- `나>`에 이렇게 말한다: `콜라 찾아서 수거함에 버려`
- LLM이 만든 명령 끝에는 4번과 같은 기록 인자(`--approach-frames …/run_<날짜>/ep_<시각>/approach --frames-ready`)가 붙는다(Lv3 TEACH-V2-01, llm_pick_item_test adc7b6f8). PC 기록 받기(아래 4번 앞 줄)를 켜 둔다.
- `[ssh …] … --bin --bin-max-carry 1.5 --approach-frames …`가 보이면 Pi에서 4번과 같은 동작이 시작된다. 멈추려면 이 창에서 Ctrl+C(팔은 그 자리, 받친다).
- 끝나면 `[Pi 종료 코드 N]`이 나온다. `q`로 끝내고 4번 표대로 보고한다.

## 4. 실행 1회 (Pi T2)
실행 직전 확인(하나라도 아니면 실행하지 않고 보고):
- 1-0 디스크 1000 MB 이상(펴기 뒤 다시 `df -m / | tail -1`).
- 1번 요약 전압을 적었다(하한 없음, 12-10 밤 사용자 결정), 그 뒤 전원을 끄지 않았다.
- arm_watch 경고가 없다.
- 팔이 정면 자세다(정면이 아니면 search_spin이 팔을 안 움직이고 종료 2).
- 배치표대로 놓았다.
- (12-10 밤 TEACH-V2) PC T4에서 기록 받기를 켜 둔다. 실행이 끝나면 Pi `/dev/shm/auto_teach/run_<날짜>/ep_<시각>/`을 sha256을 맞춰 `~/waffle-mpx-lyrical/artifacts/auto_teach_data/`로 가져오고, Pi 쪽은 지운다. **안 켜 두면 Pi RAM(/dev/shm)이 차서 여유 300 MB 미만부터 기록이 꺼진다(동작은 계속).**
```bash
python3 ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/auto_teach_pull.py
```
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py --pick --item coke250 --orientation standing --bin --bin-max-carry 1.5 --approach-frames /dev/shm/auto_teach/run_$(date +%m%d)/ep_$(date +%H%M%S)/approach --frames-ready; echo "종료 코드 $?"
```
- 끝에 `[접근 장면] N장 저장 끝(…, 단계 bin_search✓ search✓ …) … 최대 간격 js·scan·odom`과 `PC로 옮길 준비 READY` 줄이 나온다.
**(12-10 밤 BIN-RESET-01, Lv3 승인·Pi 설치 search_spin 4dc5b195·nav_seen fcdedd09) 다시 놓지 않고 반복하기:** 위 명령 끝에 `--reset`을 붙인다.
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py --pick --item coke250 --orientation standing --bin --bin-max-carry 1.5 --reset --approach-frames /dev/shm/auto_teach/run_$(date +%m%d)/ep_$(date +%H%M%S)/approach --frames-ready; echo "종료 코드 $?"
```
- 지금 자리에 내려놓았을 때(종료 11·12·13):
  1. 바퀴를 안 움직인 채 같은 관절로 다시 잡는다.
  2. 출발점에서 .5~1.0 m 안 무작위 본 바닥 자리로 옮겨 놓는다(`--reset-rmin`/`--reset-rmax`, 씨앗 `--reset-seed`).
  3. 출발 자리·방향으로 돌아와 끝난다.
  - 자리를 못 고르면 그 자리에 다시 놓고 돌아온다.
- **수거함에 넣었을 때(0)는 물품을 꺼내지 않는다. 다음 실행 전에 사람이 꺼낸다.** 빈손(9)이면 출발 자리로만 돌아온다.
- 사진: `resetgrab`·`resetplace`·`resetend`. 기록: `reset`(seed·held·자리)·`reset_return`(출발 자리와의 거리·방향 차).
- 한계:
  - 출발 자리로 돌아오는 마지막 회전은 라이다(.132 m 높이)로만 검사한다. 출발 자리 둘레에 낮은 물체를 두지 않는다.
  - 다시 잡기에 실패해도 그대로 진행한다. 그러면 물품은 원래 자리에 남는다.
- LLM 대화(§4-L)에는 넣지 않는다(LLM은 실제 구동 때만).
 **첫 --bin 실행은 이 최대 간격(js·scan·odom, 운반 단계 포함)을 보고한다(Lv3 TEACH-V2-01).**
흐름:
1. 팔이 손목을 든다(`수거함 보기 자세`). **눈으로 본다.**
2. 왼쪽으로 돌며 수거함을 찾는다. 한 바퀴는 odom 400°다.
3. 손목을 내린다(`정면 자세로`). **눈으로 본다.**
4. 같은 자리에서 콜라를 찾아 다가가 집는다.
5. 운반 자세를 잡고, 서서 라이다로 확인한다.
6. 지나온 길을 되짚어 정렬점으로 간다.
7. 정렬점에서 라이다로 수거함을 맞춰 넣는다(종료 0). 못 맞추면 .30 m까지 다가가 한 번 더 맞추고, 그래도 안 되면 그 자리에 내려놓고 시작 자세로 돌아간다(종료 13). (12-11 05dfc64d부터. 예전 줄 '13이 예상'은 BIN-LOOK-V1 첫 실행 때 기준이었다.)

| 종료 코드 | 뜻 | 할 일 |
|---|---|---|
| 13 | 정렬점에서 수거함 맞춤 실패 → 그 자리에 내려놓음(05dfc64d는 .30 m까지 다가가 한 번 더 맞춘 뒤) | 5번 |
| 0 | 넣음 | 5번, 그대로 보고 |
| 3 | 수거함이나 콜라를 못 찾음(팔은 정면으로 돌아옴) | 5번. 배치를 바꿔 다시 하지 않는다 |
| 8·14·9·11·12 | IK 범위 밖·측정 실패·빈손·운반 못 함 | 5번(9는 그리퍼를 명령으로 열지 않는다) |
| **4** | Abort: 회전 guard 정지(손목이 든 채일 수 있음) 또는 운반 중 든 채 정지 | **즉시 팔 아래를 받친다.** launch는 끄지 않고 보고한다 |
| **2** | 시작 거부: 센서 없음, **팔 전류(effort) 못 받음**, **팔이 정면 자세가 아님** | 팔을 받치고 보고한다. 다시 실행하지 않는다 |
| 130 | Ctrl+C·끊김 | 팔을 받치고 보고한다 |
| 5·6·7·255·그 밖 | 회전/전진 거부·재관측 실패·팔 자세 미허용·상태 모름 | 팔을 받치고 보고한다 |
| 10 (05dfc64d부터) | 회전·이동 시간 초과(명령 각·거리 못 채움, 원인 모름) — `--turn`·`--move`(LLM 대화의 회전·이동 포함) | 팔을 받치고 보고한다 |

- 결과가 0이 아니어도 '실패'로 바꿔 적지 않는다.

## 5. 기록 가져오기 (PC T4, launch를 끄기 전, 복사만) — 사진(photos)·실행 기록 json·화면 글 log 세 가지
```bash
mkdir -p ~/waffle-mpx-lyrical/artifacts/bin_look_run_20261210 && rsync -a pa23@pa23.local:p3_demo_search/reports/ ~/waffle-mpx-lyrical/artifacts/bin_look_run_20261210/reports/
```
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/pull_photos.sh
```

## 6. 끄기 (팔을 편 채라서 받치고 끈다)
1. **팔뚝과 손목 아래를 먼저 받친다**(12-10 밤 순서 정정: launch를 끄기 전에 받친다, 끝까지 받친 채).
2. T1에서 Ctrl+C로 launch를 끈다.
3. `sudo poweroff`를 한 뒤 초록 LED가 멈출 때까지 기다린다.
4. 받친 채 로봇 전원을 끈다.
5. 팔을 천천히 쉬는 자리로 내려놓는다. Pi 카메라에 닿지 않게 본다.

## 7. 보고 (I3: Lv3 확인 전 2회째 없음)
- 0번 설치 출력의 마지막 세 줄과 0-1 결과
- 1번 `요약:` 줄(전압)과 그 기록 파일 이름(시각)
- 4번 종료 코드와 마지막 20줄
- 눈으로 본 것:
  - 손목 들기·내리기 때 닿은 곳·멈칫
  - 집었는지, 운반 중 닿은 곳
  - 내려놓은 자리(수거함 앞 몇 cm)
- 배치: 실제 거리(범퍼–수거함, 범퍼–콜라, 콜라–수거함), 바닥
- Claude가 읽는 것:
  - `artifacts/bin_look_run_20261210/reports/pick_<run>.json`(bin_look·search_round odom·exit_code·abort·photo 이름)
  - 같은 run의 `console_<run>.log`(화면 글 전부)
  - `artifacts/demo_photos/launch_*`의 사진: binlook·binsuspect·binfound로 화면 안 범위 확인, end로 끝난 장면 확인

## 운반·들기 자세에 팔이 남았을 때(12-10, Lv3 승인 4b7bff39 --home)
launch는 그대로 두고, 팔 아래를 받칠 수 있게 한 뒤 Pi 3번 터미널에서 실행한다. 팔만 움직이며, 운반 자세면 들기 자세를 거쳐 정면으로 간다. 바퀴 0.
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py --home; echo "종료 코드 $?"
```
