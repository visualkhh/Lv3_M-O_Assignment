#!/bin/bash
# 12-11 사용자: "내 로봇과 정책이 팀 정책으로 채택" → 팀 저장소 feature/on_ros2_ws에서
#   (1) 자동 교사 팀원용 명령서·PC 설정 파일 2개 추가  (2) on_ros2_ws/src → ros2_ws/src, 기존 ros2_ws/src(팀 패키지 7개) 삭제.
# (3) 12-11 Lv3 Q3: 새 ros2_ws/src/artifacts에 COLCON_IGNORE(스냅숏·overlay 사본 package.xml이 colcon build에서 원본과 이름 겹침 방지).
# 커밋 3개만 쌓는다. push·PR은 하지 않는다(사용자가 따로). 실패하면 그 자리에서 멈춘다.
# 먼저 「VLA 261211 4 - 미션」의 commit_all.sh(다시 만든 판)를 돌려 기존 파일이 지금 판으로 올라가 있어야 한다(아래 확인 1이 막음).
T=${T:-$HOME/git/team/Lv3_M-O_Assignment}; W=$HOME/waffle-mpx-lyrical; L=$W/lessons/13-react
stop() { echo "멈춤: $*"; exit 1; }
cd "$T" || stop "팀 저장소 없음 $T"
git switch feature/on_ros2_ws || stop "브랜치 바꾸기 실패"
git pull --ff-only || stop "pull 실패"
[ -z "$(git status --porcelain)" ] || stop "팀 저장소에 커밋 안 된 변경·추적 안 된 파일이 있음(git status 확인)"
[ -d on_ros2_ws/src ] || stop "on_ros2_ws/src 없음(이미 바꿨나? git log 확인)"

echo "== 확인 1: 자동 교사가 쓰는 파일이 팀 저장소에 지금 판으로 올라가 있는지(4의 commit_all이 먼저)"
for f in lessons/13-react/demo_nav_pick_test_20261207/pi/{search_spin.py,auto_teach.py,nav_seen.py,roam_mem.py,lying_j1.py,lying_grasp.py,lying_pick.py,yolo_check.py,gripper_tip_table_v1.json,bin_tags.json,install_grip_table_to_pi.sh,make_demo_launch.py,make_demo_launch_360.py,smooth_arm_move.py,unfold_only.sh,pi_exec_cont.py,auto_teach_pull.py,pull_photos.sh} \
         lessons/13-react/{arm_watch.py,AUTO_TEACH_COMMANDS_20261210.md,yolo_item/run_node.sh,yolo_item/yolo_item_node.py,team_repo_20261210b/CLONE_SETUP.md}; do
  a=$(sha256sum "$W/$f" | cut -c1-64); b=$(sha256sum "on_ros2_ws/src/$f" 2>/dev/null | cut -c1-64)
  [ "$a" = "$b" ] || stop "$f: 팀 저장소 판(${b:0:8}) ≠ waffle 판(${a:0:8}) → 4의 commit_all을 먼저(다시 만든 판으로) 돌린다"
done
echo "   모두 같음"

echo "== 커밋 1: 팀원용 명령서·PC 설정 파일"
cp "$L/AUTO_TEACH_COMMANDS_TEAM.md" on_ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md
cp "$L/team_repo_20261211/lyrical_env.bash" on_ros2_ws/src/tools/lyrical_env.bash
cp "$L/team_repo_20261211/cyclonedds_rx.xml" on_ros2_ws/src/tools/cyclonedds_rx.xml
(cd on_ros2_ws/src && LC_ALL=C sha256sum -c --quiet <<EOF
a7860ec6ca53c757cd1862ca85e7c4f95fed07e17e4bd1ff635367bec8375b4e  lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md
2ae624b939de4288a79ec9aa55fa4ecc83ccf991a86ace1de9c7aa352f06776c  tools/lyrical_env.bash
e4820555013da6286c77f34f6898a8f668db236d1aa358adae99c7919065f9da  tools/cyclonedds_rx.xml
EOF
) || stop "새 파일 SHA 다름(Claude에게 다시 만들어 달라고)"
git add -f on_ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md on_ros2_ws/src/tools/lyrical_env.bash on_ros2_ws/src/tools/cyclonedds_rx.xml
git status --porcelain | grep -q "^??" && stop "추적 안 되는 파일(??)이 남음"
git commit -q -F - <<'MSG' || stop "커밋 1 실패"
docs(auto-teach): 팀원용 자동 교사 명령서와 PC 설정 파일 추가

- lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md: clone한 ros2_ws/src 기준 경로, Pi에 복사할 것, 로봇마다 바꿀 값(도메인·영점), 받는 자료 설명
- tools/lyrical_env.bash(수업 기본 저장소 것과 같음)·tools/cyclonedds_rx.xml(받기 버퍼 16 MB): YOLO 노드·팔 감시가 상대 경로로 부름

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
MSG
echo "   $(git log --oneline -1)"

echo "== 커밋 2: on_ros2_ws/src → ros2_ws/src (기존 ros2_ws/src 삭제)"
git rm -r -q ros2_ws/src || stop "기존 ros2_ws/src 지우기 실패"
rm -rf ros2_ws/src   # 추적 안 되던 찌꺼기(빌드 결과 등)까지 비움 — 위 status 확인에서 ?? 0이었음
mkdir -p ros2_ws
git mv on_ros2_ws/src ros2_ws/src || stop "이름 바꾸기 실패"
rmdir on_ros2_ws 2>/dev/null || true
[ -e on_ros2_ws ] && stop "on_ros2_ws 폴더가 남음(안에 추적 안 된 파일?)"
git status --porcelain | grep -q "^??" && stop "추적 안 되는 파일(??)이 남음"
git commit -q -F - <<'MSG' || stop "커밋 2 실패"
refactor(workspace)!: on_ros2_ws/src를 ros2_ws/src로 바꾸고 기존 ros2_ws/src 삭제

팀 정책으로 채택된 워크스페이스를 메인 워크스페이스로 쓴다.
- 기존 ros2_ws/src의 패키지 7개(manipulation·mission_manager·navigation·perception·project3_interfaces·project3_sim·vla_bridge)는 지운다(git 기록에는 남음).
- 루트 README·docker·docs는 아직 옛 ros2_ws/src 패키지를 가리킨다(따로 정리).

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
MSG
echo "   $(git log --oneline -1)"
echo "== 커밋 3: ros2_ws/src/artifacts/COLCON_IGNORE (Lv3 Q3)"
: > ros2_ws/src/artifacts/COLCON_IGNORE
git add -f ros2_ws/src/artifacts/COLCON_IGNORE
left=$(git ls-files 'ros2_ws/src/**/package.xml' | grep -v '^ros2_ws/src/artifacts/' | while read x; do d=$(dirname "$x"); [ -e "$d/COLCON_IGNORE" ] || echo "$d"; done)
[ -z "$left" ] || echo "   참고: 무시 안 되는 패키지 $left"
git commit -q -F - <<'MSG' || stop "커밋 3 실패"
chore(workspace): ros2_ws/src/artifacts를 colcon 빌드에서 빼기(COLCON_IGNORE)

artifacts 아래 Pi 스냅숏·드라이버 overlay 사본의 package.xml(turtlebot3_manipulation_* 등)이
colcon build에서 원본 패키지와 이름이 겹치지 않게 한다. Pi에 복사하는 폴더 안에는 넣지 않았다.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
MSG
echo "   $(git log --oneline -1)"
if command -v colcon >/dev/null; then echo "   colcon list(ros2_ws): $( (cd ros2_ws && colcon list 2>/dev/null | wc -l) )개 패키지"; fi
echo "== 끝. 남은 것: push와 PR(명령서 PR_COMMANDS 참고)"
git log --oneline -3
