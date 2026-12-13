"""TF-WAIT-01(12-13 회차 11, run 233650): --move(처음 보기 전진) 시작에서 link1 TF를 0.5 s 한 번만 조회 → Pi 막 켠 뒤 부하 높을 때
LookupException으로 종료 1(바퀴·팔 0). 그 줄만 5 s까지 다시 조회(spin 0.1)하고, 그래도 없으면 종료 2(센서 없음과 같은 뜻, done(2) — 다른 --move 종료와 같은 정리)로 끝냄.
5 s는 Claude 제안값. 입력 artifacts/align_look_v2/search_spin.py(f5fe6508) → 출력."""
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()
old = """                mv_l1x = float(tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0])
"""
new = """                mv_l1x, t_tf = None, mono()   # TF-WAIT-01: 막 켠 뒤 link1 TF가 늦게 오면 5 s(Claude 제안값)까지 다시 조회
                while mv_l1x is None:
                    try:
                        mv_l1x = float(tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0])
                    except Exception as e_tf:   # noqa: BLE001  tf2 LookupException 등
                        if mono() - t_tf > 5.0:
                            print(f'TF link1 없음(5 s 기다림) — 촬영 launch·robot_state_publisher 확인: {e_tf!r}', flush=True)
                            RUNLOG.append(dict(move_tf_wait=dict(ok=False, s=round(mono() - t_tf, 2), err=repr(e_tf)[:200])))
                            return done(2)
                        spin(0.1)
                if mono() - t_tf > 0.6:
                    RUNLOG.append(dict(move_tf_wait=dict(ok=True, s=round(mono() - t_tf, 2))))
"""
assert s.count(old) == 1, s.count(old)
s = s.replace(old, new)
open(dst, 'w').write(s)
print('ok')
