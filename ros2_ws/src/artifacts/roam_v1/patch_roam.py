#!/usr/bin/env python3
"""ROAM-SEARCH-01 (a) 패치: search_spin bc5148fa → 기억 표·먼 의심 다가가기. 사용: python3 patch_roam.py <입력> <출력>
Lv3 12-11 조건부 승인(설계 21df8d92). 기본 꺼짐: --mem 경로를 줄 때만 동작(mission_run이 줌). 빠진 덩어리 요약 기록(3 제안)은 항상(기록만)."""
import hashlib
import sys

src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()
assert hashlib.sha256(s.encode()).hexdigest().startswith('bc5148fa'), '입력은 search_spin bc5148fa여야 함'


def rep(a, b, n=1):
    global s
    assert s.count(a) == n, (s.count(a), a[:90])
    s = s.replace(a, b)


# 1) import
rep("import nav_seen as NS  # noqa: E402  12-10 SEEN-FLOOR-V1(라이다 위치 보정·본 바닥 격자)\n",
    "import nav_seen as NS  # noqa: E402  12-10 SEEN-FLOOR-V1(라이다 위치 보정·본 바닥 격자)\n"
    "import roam_mem as RM  # noqa: E402  ROAM-SEARCH-01 (a)(12-11 Lv3 조건부 승인): 기억 표·먼 의심 다가가기(--mem일 때만)\n")

# 2) 인자
rep("    ap.add_argument('--frames-ready', action='store_true',\n",
    "    ap.add_argument('--mem', default=None,\n"
    "                    help='ROAM-SEARCH-01 (a)(12-11): 기억 표 파일(같은 launch의 다음 물품 실행으로 넘김). 주면 ① 수거함 찾기(보기 자세) 회전 중 '\n"
    "                         '물품 기준 덩어리(.50~2.0 m)·본 태그를 기억 ② 물품 찾기 회전 중 1.40 m 밖 먼 의심을 기억 ③ 물품 찾기 바퀴 앞·뒤에 '\n"
    "                         '힌트로 본 바닥 길을 따라 다가가 다시 찾기(집기는 도착 뒤 다시 본 값·YOLO로만) ④ 기억한 수거함 태그 쪽으로 먼저 돌기. '\n"
    "                         '안 주면 지금과 같음')\n"
    "    ap.add_argument('--frames-ready', action='store_true',\n")

# 3) 상태
rep("    SEEN = [None]       # --bin: NS.SeenFloor\n",
    "    SEEN = [None]       # --bin: NS.SeenFloor\n"
    "    MEM = [None]        # ROAM-SEARCH-01 (a): RM.Mem(--mem일 때만)\n"
    "    ITEM_DEF = {}       # 물품 찾기 OAR 한계(BIN_LIM 키) — --mem 읽을 때 저장, 수거함 찾기 장에서 물품 덩어리를 볼 때 씀\n"
    "    MEM_KEY = [None]    # 기억 파일의 launch 표시(사진 폴더 CURRENT) — 다른 launch면 odom 원점이 달라 안 씀\n"
    "    ROAM = dict(bin_frames=0, bin_item_frames=0, visits=[], tag_turn=None)   # 기록\n"
    "    ROAM_BIN_EVERY = 3  # 수거함 찾기 장 중 물품 덩어리를 더 보는 간격(Pi CPU — 태그 찾기 장 수를 크게 줄이지 않게, CPU-GUARD-01)\n"
    "    ROAM_FAR = (1e9, 1e9)   # 빈손 이동 막힘 재계획에서 수거함 둘레 점을 빼지 않음(BIN-RESET-01 FAR와 같은 뜻)\n")

# 4) LO 보정 G를 기억에도(Lv3 Q4)
rep("        if SEEN[0] is not None:\n            SEEN[0].drift(G)\n",
    "        if SEEN[0] is not None:\n            SEEN[0].drift(G)\n"
    "        if getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-01 (a) Lv3 Q4: 기억 위치도 같은 G로(--mem 없으면 새 이름을 안 거침)\n"
    "            MEM[0].drift(lambda p: NS.apply_pt(G, p))\n")

# 5) 수거함 찾기 장에서 물품 덩어리도 봄(ROAM_BIN_EVERY장마다, --mem일 때만)
rep("        f['tags'] = [dict(id=t['tag_id'], side_px=t['side_px'], depth=t['depth'], xy=[round(v, 3) for v in t['xy']]) for t in tags]\n",
    "        if BIN_CUT[0] and getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-01 (a): 보기 자세 회전 중 물품 기준 덩어리(.50~2.0 m)를 기억\n"
    "            ROAM['bin_frames'] += 1\n"
    "            if ROAM['bin_frames'] % ROAM_BIN_EVERY == 1:\n"
    "                ROAM['bin_item_frames'] += 1\n"
    "                f['item_like'] = roam_bin_items(c, dep, T, base, tags)\n"
    "        f['tags'] = [dict(id=t['tag_id'], side_px=t['side_px'], depth=t['depth'], xy=[round(v, 3) for v in t['xy']]) for t in tags]\n")

rep("    def gather(kind, n=10, timeout=8.0, done=None):\n",
    "    def roam_bin_items(c, dep, T, base, tags):\n"
    "        \"\"\"ROAM-SEARCH-01 (a): 수거함 찾기 한 장(보기 자세)에서 이 실행 물품 기준(꼭대기 범위·폭·색, 거리 BIN_LIM R_MIN~RM.HINT_MAX) 덩어리.\n"
    "        OAR 한계를 물품 값(시작 때 저장한 ITEM_DEF + item_top_lim)으로 잠시 바꿈. 실패하면 빈 목록(기록용 힌트라 판단은 그대로).\"\"\"\n"
    "        saved = {k: getattr(OAR, k) for k in ITEM_DEF}\n"
    "        try:\n"
    "            for k, v in ITEM_DEF.items():\n"
    "                setattr(OAR, k, v)\n"
    "            lim = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)\n"
    "            if lim is not None:\n"
    "                OAR.TOP_MIN, OAR.TOP_MAX = lim\n"
    "            OAR.R_MAX = RM.HINT_MAX\n"
    "            fi = drop_near_bins(find_roi_split(cut_range_edges(dep, S['info'].k, T) if ITEM_CUT else dep, S['info'].k, T, base), tags)\n"
    "            if a.item in ITEM_COLOR:\n"
    "                col = img_array(c) if c is not None and getattr(c, 'encoding', '') in ('rgb8', 'bgr8') else None\n"
    "                fi = drop_wrong_color(fi, col, a.item)\n"
    "            return [dict(xy=cc['xy'], dist=cc['dist'], width=cc['width'], top=cc['top'])\n"
    "                    for cc in RM.item_like(fi, BIN_LIM['R_MIN'], RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,\n"
    "                                           (OAR.WIDTH_MIN, OAR.WIDTH_MAX))]\n"
    "        except Exception as e:   # noqa: BLE001\n"
    "            print(f'[기억] 수거함 찾기 장 물품 덩어리 계산 실패 {e.__class__.__name__} → 이 장은 건너뜀', flush=True)\n"
    "            return []\n"
    "        finally:\n"
    "            for k, v in saved.items():\n"
    "                setattr(OAR, k, v)\n"
    "\n"
    "    def roam_collect(kind, f, turned_deg):\n"
    "        \"\"\"ROAM-SEARCH-01 (a): 한 장에서 본 태그·물품 기준 덩어리를 기억 표에. kind='item'은 정면 자세라 1.40 m 밖(먼 의심)만\n"
    "        (그 안은 회전 찾기·FAR-LOOK이 바로 확인). with_limits(kind) 안에서 부름.\"\"\"\n"
    "        m = MEM[0]\n"
    "        t = round(mono(), 1)\n"
    "        for tg in f.get('tags') or []:\n"
    "            m.add_tag(tg['id'], tg['xy'], t)\n"
    "        if kind == 'bin':\n"
    "            for cc in f.get('item_like') or []:\n"
    "                m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'bin_look', t)\n"
    "        else:\n"
    "            for cc in RM.item_like(f, ITEM_R_FAR, RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,\n"
    "                                   (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):\n"
    "                if cc['dist'] > ITEM_R_FAR:\n"
    "                    m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'item_far', t)\n"
    "\n"
    "    def roam_visit(kind, dismissed, avoid, far_only=False):\n"
    "        \"\"\"ROAM-SEARCH-01 (a): 기억 힌트(가까운 순)마다 본 바닥 길(SEEN.plan, 운반·원위치와 같은 follow_route)로 힌트 앞 STANDOFF까지 가서\n"
    "        힌트를 보고 confirm(near=힌트, ±ARRIVE_R). 찾으면 res. 없으면 그 힌트를 지움(Lv3 Q4)·dismissed에 넣음.\n"
    "        물품 찾기 한 바퀴 뒤에만 부름(그 자리 둘레 바닥을 정면 자세로 .27 m부터 봐야 나가는 길이 생김 — 보기 자세만으론 .26~.37 띠가 안 보임).\n"
    "        far_only면 지금 자리에서 1.40 m 밖 힌트만(시험용). 길이 없으면 그 힌트는 이번 실행에서 건너뜀(기억은 둠). .90 안 힌트는 서서 돌아 봄.\n"
    "        → (res 또는 None, 움직였나).\"\"\"\n"
    "        if MEM[0] is None or SEEN[0] is None or kind != 'item':\n"
    "            return None, False\n"
    "        moved = False\n"
    "        tried = set()\n"
    "        while True:\n"
    "            here = pose()[:2]\n"
    "            hs = [h for h in MEM[0].hints(here, avoid, dismissed, min_dist=ITEM_R_FAR if far_only else None)\n"
    "                  if (round(h['xy'][0], 2), round(h['xy'][1], 2)) not in tried]\n"
    "            if not hs:\n"
    "                return None, moved\n"
    "            h = hs[0]\n"
    "            hk = (round(h['xy'][0], 2), round(h['xy'][1], 2)); tried.add(hk)\n"
    "            hxy = tuple(h['xy'])\n"
    "            rec = dict(hint=[round(v, 3) for v in hxy], n=h['n'], src=list(h['src']), from_xy=[round(v, 3) for v in here],\n"
    "                       dist=round(math.dist(here, hxy), 3), far_only=far_only)\n"
    "            sps = RM.view_spots(here, hxy)\n"
    "            if sps:\n"
    "                route, ln, sp, whys = None, None, None, []\n"
    "                for cand in sps:   # 직선 쪽 자리부터, 막히면 힌트 둘레 옆 자리(30° 간격)\n"
    "                    route, ln = SEEN[0].plan(here, cand[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=cand[2])\n"
    "                    if route is not None:\n"
    "                        sp = cand; break\n"
    "                    whys.append(str(ln))\n"
    "                rec.update(spot=None if sp is None else [round(v, 3) for v in sp], route=None if route is None else len(route),\n"
    "                           route_len=None if route is None else round(float(ln), 3), tried_spots=len(whys) + (sp is not None),\n"
    "                           why=None if route is not None else '; '.join(sorted(set(whys))))\n"
    "                if route is None:\n"
    "                    print(f'[기억] 힌트 ({hxy[0]:.2f},{hxy[1]:.2f}) 둘레 설 자리 {len(sps)}곳 모두 본 바닥 길 없음({rec[\"why\"]}) → 이 힌트는 건너뜀', flush=True)\n"
    "                    ROAM['visits'].append(rec); continue\n"
    "                print(f'[기억] 힌트 ({hxy[0]:.2f},{hxy[1]:.2f})(본 장 {h[\"n\"]}, {\"/\".join(h[\"src\"])}) → 본 바닥 길 {len(route)}점 '\n"
    "                      f'{float(ln):.2f} m로 앞 {RM.STANDOFF:.2f} m 자리까지 감', flush=True)\n"
    "                save_photo('roamgo', kind, dict(hint=rec['hint'], spot=rec['spot']))\n"
    "                if route:\n"
    "                    follow_route(route, '힌트 보러', (lambda: ROUTE[-1], sp[2], ROAM_FAR))\n"
    "                moved = True\n"
    "            x, y, yaw = pose()\n"
    "            turn = math.degrees(math.remainder(math.atan2(hxy[1] - y, hxy[0] - x) - yaw, 2 * math.pi))\n"
    "            if abs(turn) > 5:\n"
    "                try:\n"
    "                    rotate(turn); moved = True\n"
    "                except Blocked as e:   # 회전 전 검사 거부 → 이 힌트는 건너뜀(기억은 둠)\n"
    "                    rec.update(why=f'회전 거부: {e}')\n"
    "                    print(f'[기억] 힌트 쪽 회전 거부({e}) → 이 힌트는 건너뜀', flush=True)\n"
    "                    ROAM['visits'].append(rec); continue\n"
    "            res, why, _ = confirm(kind, near=hxy, near_r=RM.ARRIVE_R, avoid=avoid)\n"
    "            rec.update(arrived=[round(v, 3) for v in pose()[:2]], confirmed=bool(res), why=why)\n"
    "            if res:\n"
    "                print(f'[기억] 힌트 자리에서 찾음: {why}', flush=True)\n"
    "                save_photo('found', kind, dict(why=why, target=target_of(res), via='roam_hint'))\n"
    "                ROAM['visits'].append(rec)\n"
    "                return res, moved\n"
    "            rec['dropped'] = MEM[0].drop_near(hxy)\n"
    "            dismissed.append(hxy)\n"
    "            print(f'[기억] 힌트 자리에서 다시 봤는데 없음({why}) → 기억에서 지움({rec[\"dropped\"]}개)', flush=True)\n"
    "            save_photo('roamnone', kind, dict(hint=rec['hint'], why=why))\n"
    "            ROAM['visits'].append(rec)\n"
    "\n"
    "    def gather(kind, n=10, timeout=8.0, done=None):\n")

# 6) search_cont: 바퀴 앞 먼 힌트 → 장마다 기억·빠진 덩어리 요약 → 바퀴 뒤 모든 힌트
rep("            tr = Turn(); last = None; t0 = mono(); frames = 0\n            turn = math.radians(a.search_turn_deg)\n",
    "            tr = Turn(); last = None; t0 = mono(); frames = 0\n"
    "            rs = RM.RejStats() if getattr(a, 'mem', None) else None   # 3 제안(12-11): 이 바퀴에서 빠진 덩어리 이유별 수·가까운 5개(기록만, --mem일 때)\n"
    "            turn = math.radians(a.search_turn_deg)\n")
rep("                f, last = r; frames += 1\n                sus = [c for c in f.get('candidates') or []",
    "                f, last = r; frames += 1\n"
    "                if rs is not None:\n"
    "                    rs.add(f)\n"
    "                if rs is not None and MEM[0] is not None:\n"
    "                    with_limits(kind, lambda: roam_collect(kind, f, math.degrees(tr.done())))\n"
    "                sus = [c for c in f.get('candidates') or []")
rep("                               frames=frames, dismissed=len(dismissed), imu='없음(12-10 launch에 /imu 토픽 없음 → odom만, Lv3 V3 대체안)'))\n",
    "                               frames=frames, dismissed=len(dismissed), imu='없음(12-10 launch에 /imu 토픽 없음 → odom만, Lv3 V3 대체안)',\n"
    "                               **({} if rs is None else dict(rejected=rs.summary(), mem=None if MEM[0] is None else MEM[0].summary()))))\n")
rep("            save_photo('notfound', kind, dict(round=rnd + 1, odom_turn_deg=round(math.degrees(tr.done()), 1), frames=frames, dismissed=len(dismissed)))\n            if rnd + 1 < a.rounds:\n                relocate(a.fwd)   # 12-10 사용자: 막히면 후진·회전 확인, 안 되면 종료 코드 5\n        return None\n",
    "            save_photo('notfound', kind, dict(round=rnd + 1, odom_turn_deg=round(math.degrees(tr.done()), 1), frames=frames, dismissed=len(dismissed)))\n"
    "            res, moved = roam_visit(kind, dismissed, avoid, far_only=False) if getattr(a, 'mem', None) else (None, False)   # ROAM-SEARCH-01 (a): 한 바퀴 없으면 남은 힌트(가까운 순)\n"
    "            if res:\n"
    "                return res\n"
    "            if rnd + 1 < a.rounds and not moved:   # 힌트 보러 움직였으면 그 자리에서 다음 바퀴(앞으로 더 안 감)\n"
    "                relocate(a.fwd)   # 12-10 사용자: 막히면 후진·회전 확인, 안 되면 종료 코드 5\n"
    "        return None\n")

# 7) 기억 읽기(센서 준비 뒤)·수거함 태그 쪽 먼저 돌기·저장
rep("        ARM0[0] = arm()\n        if not a.no_lo and (a.bin or a.turn is not None or a.move is not None or (a.guard and a.guard_map)):\n",
    "        if a.mem:   # ROAM-SEARCH-01 (a)(ARM0 앞: YOLO-LINK S4가 'ARM0[0] = arm()' 바로 뒤 LO 시작을 확인)\n"
    "            ITEM_DEF.update({k: getattr(OAR, k) for k in BIN_LIM})\n"
    "            try:\n"
    "                MEM_KEY[0] = open(os.path.join(PHOTO_ROOT, 'CURRENT')).read().strip() or None\n"
    "            except OSError:\n"
    "                MEM_KEY[0] = None\n"
    "            if MEM_KEY[0] is None:\n"
    "                MEM[0], why_m = RM.Mem(), 'launch 표시(사진 폴더 CURRENT) 없음 → 빈 표, 저장 안 함'\n"
    "            else:\n"
    "                MEM[0], why_m = RM.Mem.load(os.path.expanduser(a.mem), MEM_KEY[0])\n"
    "            print(f'[기억] {why_m}', flush=True)\n"
    "            RUNLOG.append(dict(roam_load=dict(path=a.mem, launch=MEM_KEY[0], why=why_m, **MEM[0].summary())))\n"
    "        ARM0[0] = arm()\n"
    "        if not a.no_lo and (a.bin or a.turn is not None or a.move is not None or (a.guard and a.guard_map)):\n")
rep("            af_begin('bin_search')   # V2: 수거함 보기 자세·회전~태그 찾음\n            bres, code = find_bin_with_look()\n",
    "            af_begin('bin_search')   # V2: 수거함 보기 자세·회전~태그 찾음\n"
    "            if getattr(a, 'mem', None):\n"
    "                roam_tag_turn()   # ROAM-SEARCH-01 (a): 기억한 수거함 태그 쪽으로 먼저(힌트만, 찾기는 그대로)\n"
    "            bres, code = find_bin_with_look()\n")
rep("    def find_bin_with_look():\n",
    "    def roam_tag_turn():\n"
    "        \"\"\"ROAM-SEARCH-01 (a): 이 물품 수거함 태그(BIN_ACCEPT)를 기억하면 그쪽으로 먼저 서서 돎. 회전 전 검사로 거부되면 돌지 않고\n"
    "        평소처럼 찾음(힌트라 실패해도 실행은 그대로). 찾기 결과는 기억과 비교하지 않고 새로 본 값만 씀(Q1).\"\"\"\n"
    "        if MEM[0] is None:\n"
    "            return\n"
    "        want = [k for k in MEM[0].tags if k in BIN_ACCEPT[0]]\n"
    "        if not want:\n"
    "            return\n"
    "        k = want[0]; txy = MEM[0].tags[k]['xy']\n"
    "        x, y, yaw = pose()\n"
    "        turn = math.degrees(math.remainder(math.atan2(txy[1] - y, txy[0] - x) - yaw, 2 * math.pi))\n"
    "        ROAM['tag_turn'] = dict(tag=k, xy=[round(v, 3) for v in txy], turn_deg=round(turn, 1))\n"
    "        if abs(turn) <= 10:\n"
    "            return\n"
    "        print(f'[기억] 수거함 태그 {k}를 ({txy[0]:.2f},{txy[1]:.2f})에서 본 기억 → 그쪽으로 {turn:+.0f}° 먼저 돎', flush=True)\n"
    "        try:\n"
    "            rotate(turn)\n"
    "            ROAM['tag_turn']['done'] = True\n"
    "        except Blocked as e:\n"
    "            ROAM['tag_turn']['done'] = False; ROAM['tag_turn']['why'] = str(e)\n"
    "            print(f'[기억] 태그 쪽 회전 전 거부({e}) → 평소처럼 찾음', flush=True)\n"
    "\n"
    "    def find_bin_with_look():\n")
rep("        guard_map_save()\n        RUNLOG.append(dict(thin_lidar=dict(THIN,",
    "        guard_map_save()\n"
    "        if getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-01 (a): 다음 물품 실행으로 넘김(같은 launch에서만 읽힘)\n"
    "            try:\n"
    "                if MEM_KEY[0] is not None:\n"
    "                    MEM[0].save(os.path.expanduser(a.mem), MEM_KEY[0])\n"
    "                RUNLOG.append(dict(roam=dict(ROAM, saved=MEM_KEY[0] is not None, **MEM[0].summary())))\n"
    "                print(f'[기억] 덩어리 {len(MEM[0].items)}개(힌트 {len(MEM[0].hints())})·태그 {sorted(MEM[0].tags)} '\n"
    "                      f'{\"저장\" if MEM_KEY[0] else \"저장 안 함(launch 표시 없음)\"}, 힌트 보러 {len(ROAM[\"visits\"])}번', flush=True)\n"
    "            except Exception as e:   # noqa: BLE001\n"
    "                print(f'[기억] 저장 실패 {e!r}', flush=True)\n"
    "        RUNLOG.append(dict(thin_lidar=dict(THIN,")

open(dst, 'w').write(s)
print('ok', hashlib.sha256(s.encode()).hexdigest()[:8])
