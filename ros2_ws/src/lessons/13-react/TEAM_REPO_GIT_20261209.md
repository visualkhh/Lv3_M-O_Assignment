# 팀 저장소 첫 설정과 기능별 커밋 명령 (2026-12-09)

- 팀 저장소: `visualkhh/Lv3_M-O_Assignment`, 내 작업 브랜치 `feature/on_ros2_ws`, 내 폴더 `on_ros2_ws/src/`(팀 공용 `ros2_ws/src/`와 따로).
- **push는 사용자가 직접 한다. main에는 바로 올리지 않는다.**
- 가져올 것: 개인 저장소 `~/git/Lv3_M-O_Assignment`(Onbeom, 최신 89e40c7)의 추적 파일 1,196개 + 그 뒤 원본 작업 폴더에만 있는 작업분 15개(K3·L3-52~54·grasp_try·시연 시험 수정·orbit_share_export).
- 빼는 것: `.claude/`, AI 인수인계 문서, 사진·depth, `*.npy`·`*.npz`·`*.zip`, `grasp_try_plan_v1/run1/plan.json`(15 MB), `opencr_fw/`, `ref/`, 비밀값.
- 스크립트 `lessons/13-react/team_repo_import_20261209.sh`가 복사와 **기능별 커밋 15개**를 한다(push 안 함). main 브랜치에서는 실행을 거부하고, 두 번 실행도 거부한다. 가짜 저장소로 시험해 15개 커밋이 만들어지는 것을 확인했다.

## 1. 클론과 브랜치 (한 번만)
```bash
git clone git@github.com:visualkhh/Lv3_M-O_Assignment.git ~/git/team/Lv3_M-O_Assignment
```
(SSH 권한이 없으면 `https://github.com/visualkhh/Lv3_M-O_Assignment.git`로 클론)

```bash
cd ~/git/team/Lv3_M-O_Assignment && git switch main && git pull --ff-only && git switch -c feature/on_ros2_ws
```
(이미 팀 저장소에 `feature/on_ros2_ws`가 있으면 대신 `git switch feature/on_ros2_ws`)

main으로 push하는 실수를 막는 장치(선택, 이 클론에만 적용):
```bash
printf '#!/bin/sh\nwhile read l ls r rs; do case "$r" in refs/heads/main|refs/heads/master) echo "거부: main에 push 금지"; exit 1;; esac; done\n' > ~/git/team/Lv3_M-O_Assignment/.git/hooks/pre-push && chmod +x ~/git/team/Lv3_M-O_Assignment/.git/hooks/pre-push
```

## 2. 가져와서 기능별 커밋 (push 안 함)
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/team_repo_import_20261209.sh ~/git/team/Lv3_M-O_Assignment
```
마지막에 "커밋되지 않은 파일 N개"가 나오면 팀 저장소의 `.gitignore`에 걸린 것이다(예: `*.log`). 목록을 보고 필요하면 알려 달라.

## 3. 확인
```bash
cd ~/git/team/Lv3_M-O_Assignment && git log --oneline origin/main..HEAD && git diff --stat origin/main..HEAD | tail -1
```
`on_ros2_ws/` 밖이 바뀌지 않았는지(아무것도 안 나와야 정상):
```bash
cd ~/git/team/Lv3_M-O_Assignment && git diff --name-only origin/main..HEAD | grep -v '^on_ros2_ws/'
```

## 4. push (사용자)
```bash
cd ~/git/team/Lv3_M-O_Assignment && git push -u origin feature/on_ros2_ws
```

## 5. 다음부터 — 기능 하나 = 기능 브랜치 하나
- 이름은 `feature/on_ros2_ws-<기능>`(예 `feature/on_ros2_ws-crushed-eval`). `feature/on_ros2_ws`가 있으면 git이 `feature/on_ros2_ws/<기능>` 이름을 만들 수 없어서 `-`로 잇는다.
- Claude는 작업 단위가 끝날 때마다 아래 모양의 명령을 채워서 준다.
```bash
cd ~/git/team/Lv3_M-O_Assignment && git switch feature/on_ros2_ws && git pull --ff-only && git switch -c feature/on_ros2_ws-<기능>
```
```bash
cd ~/waffle-mpx-lyrical && cp --parents <파일들> ~/git/team/Lv3_M-O_Assignment/on_ros2_ws/src/
```
```bash
cd ~/git/team/Lv3_M-O_Assignment && git add on_ros2_ws/src && git commit -m "<type(scope): 한국어 요약>" && git push -u origin feature/on_ros2_ws-<기능>
```
- 기능 브랜치는 GitHub에서 **base = `feature/on_ros2_ws`** 로 PR을 열어 합친다(main 아님).
- 개인 저장소 `~/git/Lv3_M-O_Assignment`는 지우지 않고 기록으로 둔다(사용자가 정할 일).
