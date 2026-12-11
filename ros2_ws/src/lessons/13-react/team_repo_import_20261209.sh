#!/usr/bin/env bash
# 팀 저장소(visualkhh/Lv3_M-O_Assignment) feature/on_ros2_ws 브랜치에
# 개인 저장소(~/git/Lv3_M-O_Assignment) 작업물을 on_ros2_ws/src 아래로 옮겨 기능별로 커밋한다.
# push는 하지 않는다(사용자가 직접). main 브랜치에서는 실행을 거부한다.
#
# 사용: bash team_repo_import_20261209.sh <팀 저장소 클론 경로> [개인 저장소 경로] [원본 작업 폴더]
set -euo pipefail

TEAM=${1:?팀 저장소 클론 경로를 주세요}
PERS=${2:-$HOME/git/Lv3_M-O_Assignment}
WORK=${3:-$HOME/waffle-mpx-lyrical}
DST=on_ros2_ws/src
L=$DST/lessons/13-react
CO=$'\n\nCo-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>'

cd "$TEAM"
br=$(git rev-parse --abbrev-ref HEAD)
case "$br" in
  feature/on_ros2_ws|feature/on_ros2_ws-*) ;;
  *) echo "거부: 지금 브랜치가 '$br'입니다. feature/on_ros2_ws(또는 feature/on_ros2_ws-*)에서만 실행합니다." >&2; exit 1;;
esac
[ -z "$(git status --porcelain)" ] || { echo "거부: 팀 저장소에 커밋 안 된 변경이 있습니다." >&2; exit 1; }
[ -d "$PERS/.git" ] || { echo "거부: 개인 저장소 $PERS 없음" >&2; exit 1; }
[ -z "$(git -C "$PERS" status --porcelain)" ] || { echo "거부: 개인 저장소에 커밋 안 된 변경이 있습니다." >&2; exit 1; }
if [ -e "$DST" ] && [ -n "$(ls -A "$DST" 2>/dev/null)" ]; then
  echo "거부: $DST 가 이미 비어 있지 않습니다(두 번 실행 방지)." >&2; exit 1
fi

# 1) 개인 저장소에서 git이 추적하는 파일만 복사(사진·.npy 등 무시 파일은 원래 없음)
mkdir -p "$DST"
git -C "$PERS" archive --format=tar HEAD | tar -x -C "$DST"
echo "복사: $(git -C "$PERS" ls-files | wc -l)개 (개인 저장소 $(git -C "$PERS" rev-parse --short HEAD))"

commit() {  # commit "<메시지>" pathspec...
  local msg=$1; shift
  # 맞는 파일이 없는 패턴도 멈추지 않게 ls-files로 고른다(새 파일·바뀐 파일)
  git ls-files -z -o -m --exclude-standard -- "$@" | xargs -0 -r git add --
  if git diff --cached --quiet; then echo "건너뜀(변경 없음): $msg"; return; fi
  git commit -q -m "$msg$CO"
  echo "커밋 $(git rev-parse --short HEAD): $msg ($(git show --stat --format= HEAD | tail -1))"
}

commit "docs(on_ros2_ws): 프로젝트 3 개인 워크스페이스 소개·무시 규칙" \
  "$DST/README.md" "$DST/.gitignore"
commit "chore(tools): R6 overlay·FCL 탐침·양자화 도구와 hardware 변경 diff" \
  "$DST/tools/*" "$DST/patches/*"
commit "feat(data): 외부 폐기물 데이터셋(TACO·WaRP) 색인·기준선과 인식·잡기 후보 연결" \
  "$DST/sim/*" "$DST/artifacts/external_waste_*" "$L/recycle_*" "$L/test_recycle_*"
commit "feat(crushed-eval): 찌그러진 물품 평가 사전고정·E0 합성 참고표·촬영 명령서" \
  "$L/crushed_*" "$L/test_crushed_*" "$L/CRUSHED_*" "$DST/artifacts/crushed_eval_v1/*"
commit "feat(camera): 손목 D435 640×360 통일(C2·C4)과 Pi 카메라 확인·센서 flip" \
  "$L/CAMERA_*" "$L/camera_*" "$L/test_camera_*" "$DST/artifacts/camera_c*" "$DST/artifacts/picam_check_*"
commit "feat(demo): 중간 시연 정면 펴기·찾기·집기·기록 사진 도구" \
  "$L/demo_nav_pick_test_20261207/*" "$DST/artifacts/demo_*"
commit "feat(arm-smooth): 팔 끊김 대책 v13n~v13o·overlay v3/v3r4 복구 절차와 검토 기록" \
  "$L/ARM_SMOOTH_*" "$DST/artifacts/r6_capture_overlay_*" "$DST/artifacts/codex_review_*" \
  "$DST/artifacts/comp_sweep_*" "$DST/artifacts/ros2_control_mock_v1/*"
commit "feat(orbit): 촬영 자세·Pi 배포 묶음·원주 촬영·여러 시점 촬영·실물 사진 학습" \
  "$L/orbit_*" "$L/test_orbit_*" "$L/ORBIT_*" "$L/run_orbit_*" "$L/capture_*" "$L/test_capture_*" \
  "$L/CAPTURE_*" "$L/r6_capture*" "$L/test_r6_capture*" "$L/make_release*" "$L/make_capture*" \
  "$L/test_make_capture*" "$L/test_release*" "$L/opencr_*" "$L/test_opencr_*" "$L/STAGE*" \
  "$DST/artifacts/orbit_*" "$DST/artifacts/pi_capture_release_*" "$DST/artifacts/scope_*" \
  "$DST/artifacts/capture_*"
commit "feat(manip): 놓기 계약 D5·세움 잡기 h0·그리퍼 모형·차체 이동 게이트·운반·통합 모의" \
  "$L/d5_*" "$L/test_d5_*" "$L/D5_*" "$L/standing_h0*" "$L/test_standing_h0*" "$L/H0_*" "$L/STANDING_*" \
  "$L/grasp_*" "$L/test_grasp_*" "$L/grip*" "$L/test_grip*" "$L/q5_*" "$L/Q5_*" \
  "$L/base_motion_gate*" "$L/test_base_motion_gate*" "$L/start_zone*" "$L/test_start_zone*" \
  "$L/carry_*" "$L/test_carry_*" "$L/verified_carry*" "$L/test_verified_carry*" \
  "$L/mission_*" "$L/test_mission_*" "$L/drive_*" "$L/test_drive_*" "$L/test_k2a_*" \
  "$DST/artifacts/d5_*" "$DST/artifacts/h0_*" "$DST/artifacts/k2a_*" "$DST/artifacts/gripper_model_v2/*" \
  "$DST/artifacts/choco_*" "$DST/artifacts/codex_mission_*"
commit "feat(vla): VLA·주행·지도·LLM 경량화·음성 연결" \
  "$L/vla_*" "$L/test_vla_*" "$L/nav_*" "$L/nav_cfg/*" "$L/carto_*" "$L/llm_*" "$L/test_llm_*" \
  "$L/voice_*" "$L/VLA_*" "$L/router_*" "$L/test_router_*" "$L/eval/*" "$L/pc_all*" "$L/test_pc_all*" \
  "$L/real_vla*" "$L/lidar_explore*" "$L/chat_drive.py" "$DST/artifacts/llm_light_v1/*"
commit "feat(r6): R6 팔 기구·좌표·한계·자세 감사·Pi 실행 노드와 설계·검토 문서" \
  "$DST"

# 2) 개인 저장소 이후(12-08) 원본 작업 폴더에만 있는 작업분
cp_new() { for f in "$@"; do mkdir -p "$DST/$(dirname "$f")"; cp "$WORK/$f" "$DST/$f"; done; }
cp_new lessons/13-react/base_motion_gate.py lessons/13-react/mission_sim_adapter.py lessons/13-react/test_mission_sim.py \
       lessons/13-react/look_waypoint_planner_v1.py lessons/13-react/look_waypoint_planner_v2.py \
       lessons/13-react/test_look_waypoint_planner_v1.py lessons/13-react/test_look_waypoint_planner_v2.py \
       lessons/13-react/L3-52_REPORT.md lessons/13-react/L3-53_REPORT.md
commit "feat(base-gate): K3 둘러보기 지점 계획 v1·v2, 회전 원 거부 칸 표식(L3-52·53)" \
  "$L/base_motion_gate.py" "$L/mission_sim_adapter.py" "$L/test_mission_sim.py" "$L/look_waypoint_planner_v*" \
  "$L/test_look_waypoint_planner_v*" "$L/L3-52_REPORT.md" "$L/L3-53_REPORT.md"
cp_new lessons/13-react/R3_GRASP_TRY_DESIGN.md lessons/13-react/grasp_try_plan_v1.py lessons/13-react/L3-54_REPORT.md \
       artifacts/grasp_try_plan_v1/PRE_RUN_NOTE.md artifacts/grasp_try_plan_v1/run1/prereg.json \
       artifacts/grasp_try_plan_v1/run1/report.json artifacts/grasp_try_plan_v1/run1/plan_stdout.txt \
       artifacts/grasp_try_plan_v1/run1/CORRECTION_scale_diag.md
commit "feat(grasp): R3 세운 초코에몽 잡기 계획 grasp_try_plan_v1 사전고정·결과(후보 0, L3-54)" \
  "$L/R3_GRASP_TRY_DESIGN.md" "$L/grasp_try_plan_v1.py" "$L/L3-54_REPORT.md" "$DST/artifacts/grasp_try_plan_v1/*"
cp_new lessons/13-react/demo_nav_pick_test_20261207/tests/test_smooth_fake_opencr.py \
       lessons/13-react/demo_nav_pick_test_20261207/tests/test_smooth_servo_model.py
commit "test(demo): 펴기 가짜 OpenCR·서보 모형 시험을 마지막 펴기 도구에 맞춤" \
  "$L/demo_nav_pick_test_20261207/tests/*"
cp_new lessons/13-react/orbit_share_export.py
commit "feat(orbit-share): 검토 상자 공유 묶음 내보내기 도구" "$L/orbit_share_export.py"

left=$(git ls-files -o -- "$DST" | wc -l)
if [ "$left" -gt 0 ]; then
  echo "주의: $DST 안에 커밋되지 않은 파일 ${left}개(팀 저장소 .gitignore에 걸렸을 수 있음):"
  git ls-files -o -- "$DST" | head -20
fi
echo
echo "완료. 브랜치 $br, 커밋 $(git rev-list --count HEAD ^origin/main 2>/dev/null || echo '?')개(origin/main 이후). push는 하지 않았습니다."
git status --short | head
