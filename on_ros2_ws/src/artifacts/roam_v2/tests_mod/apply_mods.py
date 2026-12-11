"""ROAM-SEARCH-02 공유 시험 수정(「VLA 261211 4 - 미션」): 지금 공유 tests 폴더에 그대로 얹는다(다른 세션이 넣은 이름은 보존).
사용: python3 apply_mods.py <tests 폴더>
- test_bin_reloc2 ROAM_FNS·test_sensor_wait 허용 함수 집합: 'roam_tag_turn' 뒤에 새 5개 함수 이름을 넣음.
- test_roam: ROAM (a) 판(shared_backup과 같은 바이트)일 때만 ROAM-02 판(tests_mod/test_roam.py)으로 바꿈, 아니면 멈춤."""
import hashlib, pathlib, re, shutil, sys
HERE = pathlib.Path(__file__).resolve().parent
NEW = ['roam_approach', 'roam_mark', 'roam_seen_now', 'roam_free', 'roam_explore']
T = pathlib.Path(sys.argv[1])
for fn in ('test_bin_reloc2.py', 'test_sensor_wait.py'):
    p = T / fn; s = p.read_text(encoding='utf-8')
    if all(f"'{n}'" in s for n in NEW):
        print(fn, '이미 있음'); continue
    hits = [m for m in re.finditer(r"'roam_tag_turn'", s)]
    if len(hits) != 1:
        sys.exit(f'{fn}: roam_tag_turn {len(hits)}곳 → 멈춤')
    i = hits[0].end()
    s = s[:i] + ', ' + ', '.join(f"'{n}'" for n in NEW) + s[i:]
    p.write_text(s, encoding='utf-8'); print(fn, '이름 5개 넣음')
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
cur, old, new = T / 'test_roam.py', HERE.parent / 'shared_backup/test_roam.py', HERE / 'test_roam.py'
if sha(cur) == sha(new):
    print('test_roam 이미 ROAM-02 판')
elif sha(cur) == sha(old):
    shutil.copy2(new, cur); print('test_roam → ROAM-02 판')
else:
    sys.exit('test_roam이 ROAM (a) 판과 다름 → 멈춤(다른 세션이 바꿈, 손으로 합쳐야 함)')
