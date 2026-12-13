"""버전별 대표 에피소드 3개를 손목 카메라 영상 하나(GIF + MP4)로 묶는다. 저장소 문서와 노션에 올리는 용도.

전체 갤러리(tools/student_gallery.py)는 프레임 6 GB를 상대 경로로 가리켜 이 PC에서만 열린다. 여기서는 실행마다 물품별
(캔, PET, 종이팩) 1개씩 3개를 골라 256×144로 줄이고 나란히 붙인다.
  - 교사 시연: 성공한 시연. 자세는 캔 누움, PET 세움, 종이팩 누움을 먼저 고른다.
  - 학생 평가: 실패율이 가장 높은 물품은 실패 판을, 나머지 둘은 성공 판을 고른다(실패가 없으면 셋 다 성공).
  - 같은 조건이면 가장 앞 시드. 원래 10 Hz 프레임을 세 장마다 한 장씩 써서 7 fps(약 2배속)로 만든다.

  python3 tools/episode_clips.py "v12 학생=p3-student-v12-eval" "v12 교사=p3-v12/seeds-100-109" --out docs/episodes
  출력: <out>/<파일 이름>.gif, .mp4, 고른 에피소드 목록 clips.json
"""
import argparse
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import student_gallery as G  # noqa: E402

ITEMS = ('can_slim', 'pet_bottle', 'paper_pack')
POSE_FIRST = {'can_slim': 'lying', 'pet_bottle': 'upright', 'paper_pack': 'lying'}
KO = {'can_slim': '캔', 'pet_bottle': 'PET', 'paper_pack': '종이팩', 'upright': '세움', 'lying': '누움'}
W, H, BAR, TITLE = 256, 144, 24, 28
STRIDE, FPS = 3, 7   # 원래 10 Hz에서 세 장마다 한 장, 7 fps로 재생(약 2배속)
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


def pick(trials, teacher):
    by = {i: [t for t in trials if t['item'] == i] for i in ITEMS}
    if teacher:
        want = dict.fromkeys(ITEMS, True)
    else:
        rate = {i: sum(not t['ok'] for t in by[i]) / max(1, len(by[i])) for i in ITEMS}
        worst = max(ITEMS, key=rate.get) if any(rate.values()) else None
        want = {i: i != worst for i in ITEMS}
    out = []
    for i in ITEMS:
        c = [t for t in by[i] if t['ok'] == want[i]] or by[i]
        c.sort(key=lambda t: (t['pose'] != POSE_FIRST[i], t['seed'] or 0))
        if c:
            out.append(c[0])
    return out


def tile(path, label, ok, font):
    im = Image.open(path).convert('RGB').resize((W, H))
    t = Image.new('RGB', (W, H + BAR), (24, 24, 24))
    t.paste(im, (0, BAR))
    d = ImageDraw.Draw(t)
    d.rectangle((0, 0, W, BAR - 1), fill=(31, 122, 77) if ok else (180, 42, 42))
    d.text((8, 2), label, font=font, fill=(255, 255, 255))
    return t


def render(title, picks, base, out_stem, font, small):
    eps = [[base/t['dir']/f for f in t['frames'][::STRIDE]] for t in picks]
    n = max(len(e) for e in eps)
    labels = []
    for t in picks:
        res = '성공' if t['ok'] else '실패' + (f" ({t['reason'].split(' (')[0][:22]})" if t['reason'] else '')
        labels.append(f"{KO.get(t['item'], t['item'])} {KO.get(t['pose'], t['pose'])} · {res}")
    with tempfile.TemporaryDirectory() as tmp:
        for k in range(n):
            frame = Image.new('RGB', (W*len(eps), H + BAR + TITLE), (24, 24, 24))
            d = ImageDraw.Draw(frame)
            d.text((8, 4), title, font=font, fill=(255, 255, 255))
            d.text((W*len(eps) - 60, 7), f'{k*STRIDE/10:4.1f} s', font=small, fill=(200, 200, 200))
            for j, (e, t) in enumerate(zip(eps, picks)):
                frame.paste(tile(e[min(k, len(e) - 1)], labels[j], t['ok'], small), (W*j, TITLE))
            frame.save(f'{tmp}/{k:04d}.png')
        src = ['-framerate', str(FPS), '-i', f'{tmp}/%04d.png']
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *src, '-vf',
                        'split[a][b];[a]palettegen=max_colors=48:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle',
                        f'{out_stem}.gif'], check=True)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *src, '-c:v', 'libx264', '-crf', '28',
                        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', f'{out_stem}.mp4'], check=True)
    return labels


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='+', help='label=folder under learning_runs (label에 "교사"가 있으면 교사 시연)')
    p.add_argument('--base', type=Path, default=G.RUNS)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    font, small = ImageFont.truetype(FONT, 15), ImageFont.truetype(FONT, 12)
    index = []
    for spec in a.runs:
        run = G.load(spec, a.base)
        teacher = '교사' in run['label']
        picks = pick(run['trials'], teacher)
        if not picks:
            print(f"{run['label']}: 에피소드 없음, 건너뜀")
            continue
        stem = re.sub(r'[^0-9a-z]+', '-', run['label'].replace('학생', 'student').replace('교사', 'teacher').lower()).strip('-')
        title = f"{run['label']} ({'시연' if teacher else '시뮬 평가'}, {run['folder']})"
        labels = render(title, picks, a.base, a.out/stem, font, small)
        index.append(dict(label=run['label'], folder=run['folder'], file=stem, teacher=teacher,
                          episodes=[dict(dir=t['dir'], item=t['item'], pose=t['pose'], ok=t['ok'], reason=t['reason'],
                                         instruction=t['instruction'], frames=len(t['frames'])) for t in picks]))
        size = sum((a.out/f'{stem}.{x}').stat().st_size for x in ('gif', 'mp4'))
        print(f"{run['label']}: {' | '.join(labels)} -> {stem}.gif/.mp4 {size/1e6:.1f} MB")
    (a.out/'clips.json').write_text(json.dumps(index, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
