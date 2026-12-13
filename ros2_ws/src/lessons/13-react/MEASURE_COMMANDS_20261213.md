# 추가 측정 명령서 (2026-12-13, PR7-FILL — Lv3·Codex 조건부 승인)

## 0. 시작 자세 정면 확인 (맨 먼저)

찾기 측정(1·2번)은 **팔을 편 직후 정면 자세**일 때만 시작한다.
- B 자세나 다른 자세에서는 시작하지 않는다.
- 이 명령서는 새 영점, 펴기, 자세 조작 권한을 주지 않는다.
- 미션이나 집기를 한 뒤 팔이 정면이 아니면 측정하지 않는다.

허용 범위:
- 판: search_spin 98d913fa까지. Pi 임시 폴더 SHA가 미션 승인표와 다르면 도구가 종료 2로 거부한다.
- 동작: 최대 한 바퀴 제자리 회전(odom 약 400°), 정면 자세 미세 정렬, 잘린·먼 물체 의심 때 j4 −0.20 보기와 복귀.
- 하지 않는 동작: 전후진, 집기, 그리퍼.

첫 회는 사람이 차체와 팔이 도는 공간을 지켜본다. 실패나 미관측은 0 mm로 채우지 않고 빈칸으로 둔다.

## 시작 (PC에서 실행)

```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh measure
```
- 1번 탭에서 펴기를 하고 launch를 띄운다.
- 측정은 4번 '측정' 탭에서 한다.
- 평가 회차(4번)는 `measure` 대신 `bag`으로 시작한다.

## 1. 위치 오차 5자리 (경기장 아니어도 됨)
- 두 바퀴 축 가운데에서 물품 중심까지 앞(x)·왼쪽(y) 거리를 줄자로 잰다. 단위는 m이고, 오른쪽이면 y는 음수다.
- --x --y에는 실제로 놓은 자리를 줄자로 잰 값을 넣는다. 아래 0.60·0.10은 예시다.
- 결과는 평면(x·y) 오차다. 높이나 카메라 3D 오차가 아니다.
```bash
python3 find_check.py --scene pos --item coke250 --x 0.60 --y 0.10
```

## 2. 대상 판단 9장면 (장면마다 3번)
- 콜라 1개를 놓는다.
```bash
python3 find_check.py --scene normal --item coke250
```
- 콜라 2개를 놓는다. 코드에 보류 동작이 없어서 늘 오답으로 기록된다.
```bash
python3 find_check.py --scene ambiguous --item coke250
```
- 콜라를 놓지 않는다.
```bash
python3 find_check.py --scene absent --item coke250
```

## 3. SLAM 기준점 줄자 (로봇 없음)
- W, H: 바깥 벽 안쪽 면 사이의 가로, 세로 거리
- L2: 왼쪽 벽 ↔ 위쪽 칸막이 두께 가운데
- L1: 왼쪽 벽 ↔ 아래쪽 칸막이 두께 가운데
- 아래 <…> 자리는 줄자로 잰 값(m)으로 바꿔서 실행한다. 예: W=2.27
```bash
python3 ~/waffle-mpx-lyrical/lessons/13-react/measure_v1/slam_compare.py --tape W=<W실측>,H=<H실측>,L2=<L2실측>,L1=<L1실측>
```

## 4. 평가 회차 5번 (경기장, 회차마다)
```bash
python3 ~/waffle-mpx-lyrical/lessons/13-react/measure_v1/round_draw.py 1
```
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh bag
```
- 회차 영상은 휴대폰으로 처음부터 끝까지 끊지 않고 찍는다.
- 배치 오차는 회차가 끝나면 수거함 안 물품 위치를 줄자로 잰다. bag 회차에서만 잰다.

## 5. 그리퍼 놓기 판정·배치 오차 기록 (회차가 끝날 때마다)
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/pull_photos.sh
```
```bash
python3 ~/waffle-mpx-lyrical/lessons/13-react/measure_v1/release_check.py
```

결과는 `artifacts/measure_20261212/`에 쌓인다. find_check 첫 결과(CSV 빈칸 여부 포함)와 첫 bag 회차 결과는 Lv3에 보고한다.
