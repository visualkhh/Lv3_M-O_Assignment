"""콤보 시험: YOLO 검출 -> 정밀 접근(precise_dock) -> VLA 집기. Nav2 없이 물품 하나를 앞에 두고 mission.grasp_at의 단계만 돈다.

precise_dock --detector: 손목 컬러 화면의 YOLO-seg가 물품 이름과 자세를 정하고, 마스크 안의 깊이 점으로 위치와 축을 잰다.

  --student v9, v11  인계 거리 하나(기본 mission.V9_SHORT 20 cm). 그보다 가까우면 VLA 회전 한도를 8도로 줄인다
                 (VLA는 남은 접근만 한다. 12-10 v11은 8도로 눕힌 PET 2/2를 잡았다).
  --student v12  인계 거리를 YOLO가 본 자세로 고른다(precise_dock --stop-short-lying):
                 눕힘 mission.V12_SHORT_LYING(5 cm, v12 교사 3-8 cm), 세움 mission.V12_SHORT_UPRIGHT(0).
                 전진·회전 한도는 mission.student_forward, student_turn과 같다.

원래 12-10, 12-11 실물 시험 때 /tmp 스크래치패드의 combo.py, combo_v12.py로 돌렸다. 기록은 ~/waffle_mpx/real_runs/combo-*.
사용법은 tools/real_combo.sh 참고.
"""
import argparse
import os
import subprocess
import sys
import time
from argparse import Namespace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'learning'))
import mission as M  # noqa: E402
import item_detector as DT  # noqa: E402

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument('--student', choices=('v9', 'v11', 'v12'), default='v12')
p.add_argument('item', nargs='?', default='auto', choices=('auto', *DT.ITEM_LONG), help='이 물품만 찾는다(기본 auto)')
p.add_argument('short', nargs='?', type=float, default=None,
               help='v9·v11 인계 거리(m, 기본 mission.V9_SHORT). v12에서는 쓰지 않는다')
a = p.parse_args()

item = DT.ITEM_LONG.get(a.item, 'auto')
os.environ.setdefault('PYTORCH_CUDA_ALLOC_CONF', 'expandable_segments:True')
args = Namespace(student=a.student, guard_map=None, checkpoint=M.CKPT[a.student], joint_speed=.6)
stop = []
if a.student in ('v9', 'v11'):
    short = M.V9_SHORT if a.short is None else a.short
    if short < M.V9_SHORT:
        M.V9_TURN = 8.     # VLA는 남은 접근만 한다: 회전 한도도 같이 줄인다
    stop = ['--stop-short', f'{short:.2f}']
    print(f'인계 거리 {short*100:.0f} cm, VLA 회전 한도 +-{M.V9_TURN:.0f} deg', flush=True)
else:
    lying, upright = M.V12_SHORT_LYING, M.V12_SHORT_UPRIGHT
    stop = ['--stop-short', f'{upright:.2f}', '--stop-short-lying', f'{lying:.2f}']
    print(f'인계 거리: YOLO가 눕힘이면 {lying*100:.0f} cm, 세움이면 {upright*100:.0f} cm', flush=True)

out = Path.home()/'waffle_mpx/real_runs'/time.strftime(f'combo-{a.student}-%H%M%S')
out.mkdir(parents=True)
print(f'log: {out}\n물품은 로봇 정면 약 45 cm. Enter = 시작 (Ctrl-C = 취소)', flush=True)
input()
cmd = [sys.executable, str(M.HERE/'precise_dock.py'), '--detector', '--item', item, '--arm', '--execute', '--yes',
       '--expect-distance', '0.45', '--log', str(out/'dock'), *stop]
print('  [code] YOLO + 정밀 접근: ' + ' '.join(cmd[2:]), flush=True)
code = subprocess.call(cmd, stdin=subprocess.DEVNULL)
record = M.docked_record(out/'dock')
if code != 0 or record is None:
    sys.exit(f'정밀 접근 실패 (종료 코드 {code}). YOLO 그림: {out}/dock/look*_det.jpg')
print(f"  접근 끝: {record.get('item')} / 지시문 \"{record['instruction']}\" / "
      f"전진 한도 {M.student_forward(args, record)*100:.0f} cm, 회전 한도 +-{M.student_turn(args, record):.0f} deg",
      flush=True)
code = M.run_student(args, out/a.student, out/'dock', record)
print(f'VLA 종료 코드 {code}. 기록: {out}', flush=True)
