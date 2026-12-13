"""Visual gallery of simulated student (or teacher) trials: wrist-camera frames, success, reason, v6 vs v7.

  python3 tools/student_gallery.py                      # v7 eval + damaged, v6 for comparison
  python3 tools/student_gallery.py v7=p3-student-v7-eval v6=p3-student-v6-eval --out my.html

Runs are folders under ~/waffle_mpx/learning_runs written by sim/project3_teacher.py (passed/, failed/, each trial
with episode.json, frames.jsonl and the wrist JPEGs). The page is written next to them (default
learning_runs/p3-student-gallery.html) and refers to the frames by relative path, so nothing is copied. Trials that
are still running are skipped; rerun the script to refresh.

In the page: filter by run / result / item / pose, click a card to play the trial (10 Hz, slider, arrow keys); the
same trial of the comparison run plays alongside, with the gripper and joint1 commands plotted under the frames.
"""
import argparse
import html
import json
import math
from pathlib import Path

RUNS = Path.home()/'waffle_mpx/learning_runs'
DEFAULT = ['v7=p3-student-v7-eval', 'v7 손상=p3-student-v7-eval-damaged',
           'v6=p3-student-v6-eval', 'v6 손상=p3-student-v6-eval-damaged']
CLOSING = .005
KO = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩', 'upright': '세움', 'lying': '누움'}


def trial(folder, base):
    ep = folder/'episode.json'
    fr = folder/'frames.jsonl'
    if not ep.exists() or not fr.exists():
        return None
    e = json.loads(ep.read_text())
    t = e.get('teacher', {})
    rows = [json.loads(line) for line in fr.read_text().splitlines() if line.strip()]
    if not rows:
        return None
    grip = [r['action'][6] for r in rows]
    j1 = [r['action'][2] for r in rows]
    close = next((i for i, g in enumerate(grip) if g < CLOSING), None)
    rel = folder.relative_to(base).as_posix()
    return dict(name=folder.name, dir=rel, frames=[r['image'] for r in rows], seed=t.get('seed'),
                item=t.get('item'), pose=t.get('pose'), ok=bool(t.get('success')), reason=t.get('reason') or '',
                instruction=e.get('instruction', ''), lift=round(1000*(t.get('final_lift_m') or 0.)),
                close=close, grip=[round(g*1000, 1) for g in grip], j1=[round(math.degrees(a), 1) for a in j1],
                floor=t.get('domain_floor') or e.get('domain', {}).get('floor_texture', ''),
                carton=e.get('domain', {}).get('carton_colors', ''), label=e.get('domain', {}).get('pet_label'))


def load(spec, base):
    label, _, name = spec.partition('=')
    folder = base/name
    trials = []
    for sub in ('passed', 'demos', 'failed'):   # student runs: passed/; teacher (blind) runs: demos/
        for d in sorted((folder/sub).glob('*')) if (folder/sub).is_dir() else []:
            t = trial(d, base)
            if t:
                t['run'] = label
                trials.append(t)
    log = base/f'{name}.log'
    res = folder/'results.json'
    total = None
    if res.exists():
        d = json.loads(res.read_text())
        total = [d['successes'], d['trials']]
    return dict(label=label, folder=name, finished=res.exists(), total=total, trials=trials,
                exists=folder.is_dir() or log.exists())


PAGE = r'''<!DOCTYPE html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>학생 시뮬 테스트 갤러리</title>
<style>
:root{--bg:#fbfaf7;--fg:#1f2328;--muted:#5f6670;--line:#e3e0d8;--card:#fff;--ok:#1f7a4d;--bad:#b42a2a;--acc:#b4532a;--chip:#f1eee7}
@media (prefers-color-scheme:dark){:root{--bg:#17181a;--fg:#e8e6e1;--muted:#a0a39f;--line:#2f3236;--card:#1e2023;--ok:#5cc28f;--bad:#ec7b7b;--acc:#e08a5c;--chip:#26292d}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 "Pretendard","Noto Sans KR",system-ui,sans-serif}
header{padding:22px 28px 6px}h1{font-size:24px;margin:0 0 4px}.sub{color:var(--muted);margin:0}
.sum{display:flex;flex-wrap:wrap;gap:14px;padding:12px 28px}
.box{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px 16px;min-width:280px}
.box h3{margin:0 0 6px;font-size:15px}.big{font-size:26px;font-weight:700;font-variant-numeric:tabular-nums}
table{border-collapse:collapse;font-size:13.5px;margin-top:6px}td,th{padding:3px 8px;border-bottom:1px solid var(--line);text-align:right;font-variant-numeric:tabular-nums}
th:first-child,td:first-child{text-align:left}th{color:var(--muted);font-weight:600}
.bar{display:inline-block;height:8px;border-radius:4px;background:var(--ok);vertical-align:middle;margin-left:6px}
.filters{position:sticky;top:0;z-index:5;background:var(--bg);display:flex;flex-wrap:wrap;gap:8px;padding:10px 28px;border-bottom:1px solid var(--line)}
.filters button{border:1px solid var(--line);background:var(--chip);color:var(--fg);border-radius:14px;padding:3px 11px;font:inherit;font-size:13.5px;cursor:pointer}
.filters button.on{background:var(--acc);border-color:var(--acc);color:#fff}.filters span{color:var(--muted);font-size:13px;align-self:center;margin-left:6px}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(220px,1fr));gap:12px;padding:16px 28px 60px}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;overflow:hidden;cursor:pointer;border-top:4px solid var(--ok)}
.card.bad{border-top-color:var(--bad)}.card img{width:100%;aspect-ratio:4/3;object-fit:cover;display:block;background:#0003}
.card .t{padding:7px 10px 9px;font-size:13px}.card .t b{font-size:14px}.card .r{color:var(--bad);font-size:12.5px}
.tag{display:inline-block;font-size:11.5px;font-weight:600;padding:0 6px;border-radius:9px;border:1px solid currentColor;margin-right:4px}
.ok{color:var(--ok)}.badc{color:var(--bad)}
#modal{position:fixed;inset:0;background:#000c;display:none;z-index:20;overflow:auto}#modal.on{display:block}
.mwrap{max-width:1300px;margin:24px auto;background:var(--bg);border-radius:12px;padding:16px 20px}
.mhead{display:flex;justify-content:space-between;align-items:baseline;gap:12px}.mhead h2{margin:0;font-size:19px}
.close{font-size:22px;cursor:pointer;border:0;background:none;color:var(--fg)}
.views{display:grid;grid-template-columns:repeat(auto-fit,minmax(400px,1fr));gap:14px;margin-top:10px}
.view h4{margin:0 0 4px;font-size:14px}.view img{width:100%;border-radius:8px;display:block;background:#000}
.view .info{font-size:13px;color:var(--muted);margin-top:4px}
.ctrl{display:flex;align-items:center;gap:10px;margin:12px 0 4px}.ctrl input{flex:1}
.ctrl button{font:inherit;padding:4px 12px;border-radius:8px;border:1px solid var(--line);background:var(--chip);color:var(--fg);cursor:pointer}
svg{width:100%;height:120px;display:block}svg text{font-size:11px;fill:var(--muted)}
.empty{color:var(--muted);padding:30px 28px}
</style></head><body>
<header><h1>학생 시뮬 테스트 갤러리</h1>
<p class="sub">손목 카메라 프레임으로 본 시도별 결과. 카드를 누르면 재생 (스페이스: 재생/정지, ←/→: 프레임, Esc: 닫기). 생성 __WHEN__</p></header>
<div class="sum" id="sum"></div>
<div class="filters" id="filters"></div>
<div class="grid" id="grid"></div>
<div id="modal"><div class="mwrap" id="mbody"></div></div>
<script>
const DATA = __DATA__;
const KO = __KO__;
const runs = DATA.map(r => r.label);
const all = DATA.flatMap(r => r.trials);
const byKey = {}; all.forEach(t => byKey[t.run + '|' + t.name] = t);
const pairOf = {}; // v7 <-> v6 comparison label
runs.forEach(l => { const other = l.startsWith('v7') ? l.replace('v7', 'v6') : l.replace('v6', 'v7'); if (runs.includes(other) && other !== l) pairOf[l] = other; });

function pct(a, b) { return b ? Math.round(100 * a / b) + '%' : '—'; }
function summary() {
  const el = document.getElementById('sum');
  el.innerHTML = DATA.map(r => {
    const n = r.trials.length, ok = r.trials.filter(t => t.ok).length;
    const groups = {};
    r.trials.forEach(t => { const k = KO[t.item] + ' ' + KO[t.pose]; (groups[k] = groups[k] || [0, 0]); groups[k][0] += t.ok; groups[k][1]++; });
    const rows = Object.keys(groups).sort().map(k => `<tr><td>${k}</td><td>${groups[k][0]} / ${groups[k][1]}</td><td>${pct(...groups[k])}<span class="bar" style="width:${Math.round(60 * groups[k][0] / groups[k][1])}px"></span></td></tr>`).join('');
    const reasons = {};
    r.trials.filter(t => !t.ok).forEach(t => { const k = t.reason.split(/[;(]/)[0].trim() || '?'; reasons[k] = (reasons[k] || 0) + 1; });
    const rs = Object.entries(reasons).sort((a, b) => b[1] - a[1]).map(([k, v]) => `${k} ${v}`).join(', ');
    return `<div class="box"><h3>${r.label} <span class="sub">${r.folder}${r.finished ? '' : ' · 진행 중'}</span></h3>
      <div class="big">${r.total ? r.total[0] + ' / ' + r.total[1] : ok + ' / ' + n} <span style="font-size:16px;color:var(--muted)">${r.total ? pct(...r.total) : pct(ok, n)}</span></div>
      ${r.total && r.total[1] > n ? `<div class="sub" style="font-size:12.5px">프레임이 없는 시도 ${r.total[1] - n}개 (잡기 전에 끝남, 예: 도킹 건너뜀)는 아래에 안 보임</div>` : ''}
      ${n ? `<table><tr><th>물체 자세</th><th>성공</th><th></th></tr>${rows}</table>` : '<div class="sub">아직 결과 없음</div>'}
      ${rs ? `<div class="sub" style="font-size:12.5px;margin-top:6px">실패: ${rs}</div>` : ''}</div>`;
  }).join('');
}

const F = { run: new Set([runs[0]]), res: 'all', item: 'all', pose: 'all' };
function filters() {
  const el = document.getElementById('filters');
  const btn = (grp, val, txt, on) => `<button data-g="${grp}" data-v="${val}" class="${on ? 'on' : ''}">${txt}</button>`;
  el.innerHTML = runs.map(l => btn('run', l, l, F.run.has(l))).join('') + '<span>|</span>' +
    [['all', '전체'], ['ok', '성공'], ['bad', '실패']].map(([v, t]) => btn('res', v, t, F.res === v)).join('') + '<span>|</span>' +
    [['all', '모든 물체'], ['can_slim', '캔'], ['pet_bottle', '페트병'], ['paper_pack', '종이팩']].map(([v, t]) => btn('item', v, t, F.item === v)).join('') + '<span>|</span>' +
    [['all', '모든 자세'], ['upright', '세움'], ['lying', '누움']].map(([v, t]) => btn('pose', v, t, F.pose === v)).join('');
  el.querySelectorAll('button').forEach(b => b.onclick = () => {
    const g = b.dataset.g, v = b.dataset.v;
    if (g === 'run') { F.run.has(v) && F.run.size > 1 ? F.run.delete(v) : F.run.add(v); } else F[g] = v;
    filters(); grid();
  });
}
function thumb(t) { const i = t.close != null ? Math.min(t.frames.length - 1, t.close + 3) : t.frames.length - 1; return t.dir + '/' + t.frames[i]; }
function grid() {
  const list = all.filter(t => F.run.has(t.run) && (F.res === 'all' || (F.res === 'ok') === t.ok) &&
    (F.item === 'all' || t.item === F.item) && (F.pose === 'all' || t.pose === F.pose));
  const el = document.getElementById('grid');
  if (!list.length) { el.innerHTML = '<div class="empty">조건에 맞는 시도가 없습니다.</div>'; return; }
  el.innerHTML = list.map(t => `<div class="card ${t.ok ? '' : 'bad'}" data-k="${t.run}|${t.name}">
    <img loading="lazy" src="${thumb(t)}" alt="">
    <div class="t"><span class="tag ${t.ok ? 'ok' : 'badc'}">${t.ok ? '성공' : '실패'}</span><b>${KO[t.item]} ${KO[t.pose]}</b>
    <span class="sub"> · 시드 ${t.seed} · ${t.run}</span><br>
    ${t.ok ? `<span class="sub">들어 올림 ${t.lift} mm</span>` : `<span class="r">${esc(t.reason)}</span>`}</div></div>`).join('');
  el.querySelectorAll('.card').forEach(c => c.onclick = () => openTrial(c.dataset.k));
}
function esc(s) { return s.replace(/[&<>]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' })[c]); }

let P = null;
function plot(t, i) {
  const W = 400, H = 120, n = t.grip.length, x = k => 30 + (W - 40) * k / Math.max(1, n - 1);
  const line = (arr, lo, hi, col) => arr.map((v, k) => `${k ? 'L' : 'M'}${x(k).toFixed(1)},${(H - 18 - (H - 30) * (v - lo) / (hi - lo || 1)).toFixed(1)}`).join('');
  const jlo = Math.min(...t.j1, -5), jhi = Math.max(...t.j1, 5);
  return `<svg viewBox="0 0 ${W} ${H}" preserveAspectRatio="none">
    <path d="${line(t.grip, -10, 20)}" fill="none" stroke="var(--acc)" stroke-width="1.8"/>
    <path d="${line(t.j1, jlo, jhi)}" fill="none" stroke="var(--muted)" stroke-width="1.2" stroke-dasharray="3 2"/>
    ${t.close != null ? `<line x1="${x(t.close)}" x2="${x(t.close)}" y1="6" y2="${H - 16}" stroke="var(--bad)" stroke-width="1"/>` : ''}
    <line class="cur" x1="${x(i)}" x2="${x(i)}" y1="0" y2="${H - 14}" stroke="var(--fg)" stroke-width="1.2"/>
    <text x="30" y="${H - 2}">그리퍼 명령 (주황, −10…20 mm) · joint1 명령 (점선, ${jlo.toFixed(0)}…${jhi.toFixed(0)}°) · 빨간 선 = 닫기 시작</text></svg>`;
}
function openTrial(key) {
  const t = byKey[key];
  const other = pairOf[t.run] && byKey[pairOf[t.run] + '|' + t.name];
  const views = [t, other].filter(Boolean);
  views.forEach(v => v.frames.forEach(f => { const im = new Image(); im.src = v.dir + '/' + f; }));
  const n = Math.max(...views.map(v => v.frames.length));
  document.getElementById('mbody').innerHTML = `<div class="mhead"><h2>${KO[t.item]} ${KO[t.pose]} · 시드 ${t.seed}</h2>
    <button class="close" onclick="shut()">✕</button></div>
    <div class="sub">지시문: “${esc(t.instruction)}” · 바닥 ${esc(t.floor)}${t.item === 'paper_pack' ? ' · 종이팩 ' + t.carton : ''}${t.item === 'pet_bottle' ? (t.label ? ' · 라벨 있음' : ' · 라벨 없음') : ''}</div>
    <div class="ctrl"><button id="pp">⏸ 정지</button><input type="range" id="sl" min="0" max="${n - 1}" value="0"><span id="tm">0.0 s</span>
    <button onclick="speed()" id="sp">1×</button></div>
    <div class="views">${views.map((v, j) => `<div class="view"><h4><span class="tag ${v.ok ? 'ok' : 'badc'}">${v.ok ? '성공' : '실패'}</span>${v.run}
      <span class="sub">${v.ok ? '들어 올림 ' + v.lift + ' mm' : esc(v.reason)}</span></h4>
      <img id="im${j}" src="${v.dir}/${v.frames[0]}"><div id="pl${j}">${plot(v, 0)}</div></div>`).join('')}</div>
    ${other ? '' : '<div class="sub" style="margin-top:8px">비교 실행에 같은 시도가 없습니다.</div>'}`;
  P = { views, i: 0, n, play: true, rate: 1 };
  document.getElementById('modal').classList.add('on');
  document.getElementById('sl').oninput = e => { P.i = +e.target.value; draw(); };
  document.getElementById('pp').onclick = toggle;
  draw(); tick();
}
function draw() {
  P.views.forEach((v, j) => { const k = Math.min(P.i, v.frames.length - 1);
    document.getElementById('im' + j).src = v.dir + '/' + v.frames[k];
    document.getElementById('pl' + j).innerHTML = plot(v, k); });
  document.getElementById('sl').value = P.i; document.getElementById('tm').textContent = (P.i / 10).toFixed(1) + ' s';
}
function tick() {
  clearTimeout(P.timer);
  if (!P.play) return;
  P.timer = setTimeout(() => { P.i = (P.i + 1) % P.n; draw(); tick(); }, 100 / P.rate);
}
function toggle() { P.play = !P.play; document.getElementById('pp').textContent = P.play ? '⏸ 정지' : '▶ 재생'; tick(); }
function speed() { P.rate = P.rate === 1 ? 2 : P.rate === 2 ? 0.5 : 1; document.getElementById('sp').textContent = P.rate + '×'; tick(); }
function shut() { if (P) clearTimeout(P.timer); P = null; document.getElementById('modal').classList.remove('on'); }
document.getElementById('modal').onclick = e => { if (e.target.id === 'modal') shut(); };
document.onkeydown = e => {
  if (!P) return;
  if (e.key === 'Escape') shut();
  else if (e.key === ' ') { e.preventDefault(); toggle(); }
  else if (e.key === 'ArrowRight' || e.key === 'ArrowLeft') { if (P.play) toggle(); P.i = (P.i + (e.key === 'ArrowRight' ? 1 : P.n - 1)) % P.n; draw(); }
};
summary(); filters(); grid();
</script></body></html>
'''


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='*', default=DEFAULT, help='label=folder under learning_runs')
    p.add_argument('--base', type=Path, default=RUNS)
    p.add_argument('--out', type=Path, help='HTML file (default: <base>/p3-student-gallery.html)')
    args = p.parse_args()
    out = args.out or args.base/'p3-student-gallery.html'
    data = [r for r in (load(s, args.base) for s in args.runs) if r['exists']]
    from datetime import datetime
    page = (PAGE.replace('__DATA__', json.dumps(data, ensure_ascii=False))
            .replace('__KO__', json.dumps(KO, ensure_ascii=False))
            .replace('__WHEN__', html.escape(datetime.now().strftime('%m-%d %H:%M'))))
    out.write_text(page)
    for r in data:
        ok = sum(t['ok'] for t in r['trials'])
        print(f"{r['label']}: {ok}/{len(r['trials'])}{'' if r['finished'] else ' (진행 중)'}")
    print(out)


if __name__ == '__main__':
    main()
