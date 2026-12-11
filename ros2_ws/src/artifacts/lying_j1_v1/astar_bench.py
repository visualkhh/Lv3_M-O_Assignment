"""J1 조건 (2): 본 바닥 A*가 길을 못 찾을 때 최악 시간(칸 전체 훑기). 6×6 m 본 바닥(5.76만 칸), 도착은 장애물 고리 안(원 검사는 통과, 길 없음)."""
import sys, time, math
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else '.')
import nav_seen as NS
sf = NS.SeenFloor()
c = sf.cell
n = int(6.0 / c)
sf.F = {(i, j) for i in range(n) for j in range(n)}
g = (4.5, 4.5)
gk = (math.floor(g[0] / c), math.floor(g[1] / c))
R = int(0.45 / c)   # 도착 둘레 고리(반지름 .45 m, 원 검사 반경보다 바깥)
sf.O = {(gk[0] + i, gk[1] + j) for i in range(-R, R + 1) for j in range(-R, R + 1) if R - 1 <= math.hypot(i, j) <= R}
out = []
for k in range(3):
    t = time.perf_counter()
    r, why = sf.plan((0.5, 0.5), g, r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=0.0)
    out.append((time.perf_counter() - t) * 1000)
print(f'cells {len(sf.F)} 결과 {r is None} {why} ms {[round(x) for x in out]}')
