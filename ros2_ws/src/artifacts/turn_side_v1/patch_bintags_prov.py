"""BINTAGS-PROV-01 패치(12-11 「VLA 261210 1」, Lv3 M3 판정 후속·「VLA 261210 4」 알림): bin_tags 파일에 provisional=true면
화면·RUNLOG 문구가 '태그 대응 확인됨'이 아니라 '임시 대응표(실제 대응 아님)'로 나오게. 받는 태그 번호(판정)는 그대로.
배경: 사용자 "내가 알려주기전까지 그거(임시 대응표) 쓰고 알려주면 바꿔" → 미션이 confirmed=true·provisional=true 표를 넘김.
provisional은 정확히 true일 때만 임시로 봄(없거나 다른 값이면 지금과 같음, 모양 검사·시작 거부 조건은 안 늘림).
사용: python3 patch_bintags_prov.py <search_spin.py>"""
import sys
from pathlib import Path

p = Path(sys.argv[1])
s = p.read_text()


def rep(old, new):
    global s
    n = s.count(old)
    assert n == 1, f'기준 줄 {n}번: {old[:70]!r}'
    s = s.replace(old, new)


rep("    return dict(confirmed=d['confirmed'], tags={int(k): v for k, v in tg.items()}, item_category=dict(ic), source=src)\n",
    "    return dict(confirmed=d['confirmed'], tags={int(k): v for k, v in tg.items()}, item_category=dict(ic), source=src,\n"
    "                provisional=d.get('provisional') is True)   # BINTAGS-PROV-01: 문구·기록에만 씀(받는 번호는 confirmed로만)\n")
rep("""    if not want:
        return set(), f'태그 대응 확인됨, 그러나 물품 {item}의 종류를 표에서 못 찾음 → 수거함 인정 안 함'
    return set(want), f'태그 대응 확인됨: 물품 {item} = {cat} → 태그 {want}만 수거함으로 받음'
""", """    head = '임시 대응표(실제 대응 아님)' if cfg.get('provisional') else '태그 대응 확인됨'   # BINTAGS-PROV-01(Lv3): 받는 번호는 같음, 문구만
    if not want:
        return set(), f'{head}, 그러나 물품 {item}의 종류를 표에서 못 찾음 → 수거함 인정 안 함'
    return set(want), f'{head}: 물품 {item} = {cat} → 태그 {want}만 수거함으로 받음'
""")
rep("            RUNLOG.append(dict(bin_tags=dict(source=BIN_TAGS[0]['source'], confirmed=BIN_TAGS[0]['confirmed'],\n",
    "            RUNLOG.append(dict(bin_tags=dict(source=BIN_TAGS[0]['source'], confirmed=BIN_TAGS[0]['confirmed'], provisional=BIN_TAGS[0].get('provisional', False),\n")
p.write_text(s)
print('patched', p)
