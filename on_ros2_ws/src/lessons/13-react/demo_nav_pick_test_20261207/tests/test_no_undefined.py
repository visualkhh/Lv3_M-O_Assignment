"""R3-FIX(12-11): search_spin에 정의 안 된 이름이 없어야 함(pyflakes). 실물 093358 NameError(r3)를 가짜 시험이 못 잡은 것을 막음.
사용: python3 test_no_undefined.py [search_spin.py]"""
import subprocess, sys
from pathlib import Path
p = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / 'pi' / 'search_spin.py'
out = subprocess.run([sys.executable, '-m', 'pyflakes', str(p)], capture_output=True, text=True).stdout
bad = [l for l in out.splitlines() if 'undefined name' in l]
print(('PASS' if not bad else 'FAIL') + f' N1 정의 안 된 이름 {len(bad)}개', *bad[:10], sep='\n  ')
print(f'FAILS {1 if bad else 0}')
sys.exit(1 if bad else 0)
