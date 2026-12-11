#!/usr/bin/env bash
# PC에서 실행: 여러 물품 미션 전용 태그 표 bin_tags_mission.json을 Pi ~/p3_demo_search/에 복사한다(Lv3 승인본만).
# 공유 bin_tags.json(confirmed=false)은 건드리지 않는다 → 다른 세션의 단독 --bin은 그대로(어느 수거함이든 받음).
# 사용자 12-11: "내가 알려주기전까지 그거(임시 대응표) 쓰고 알려주면 바꿔" — 실제 대응을 받으면 이 파일 tags를 고치고 다시 설치.
# 사용: bash lessons/13-react/mission_run_v2/install_mission_tags_to_pi.sh   (Pi 주소 P3_PI, 기본 pa23@pa23.local)
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
HERE="$(cd "$(dirname "$0")" && pwd)"
F="$HERE/bin_tags_mission.json"
WANT="$(python3 -c "import sys;sys.path.insert(0,'$HERE');import mission_run as M;print(M.APPROVED_PI_SHA['bin_tags_mission.json'])")"
GOT="$(sha256sum "$F" | cut -d' ' -f1)"
[ "$GOT" = "$WANT" ] || { echo "PC 파일 SHA ${GOT:0:8} ≠ 승인값 ${WANT:0:8} → 설치 안 함"; exit 1; }
if ssh "$PI" 'pgrep -f "[s]earch_spin\.py" >/dev/null'; then echo "Pi에서 search_spin 실행 중 → 설치 안 함"; exit 1; fi
ssh "$PI" 'cd ~/p3_demo_search && [ -e bin_tags_mission.json ] && cp -p bin_tags_mission.json bin_tags_mission.json.bak_$(date +%Y%m%d_%H%M%S) || true'
scp -q "$F" "$PI:p3_demo_search/bin_tags_mission.json"
PISHA="$(ssh "$PI" 'sha256sum ~/p3_demo_search/bin_tags_mission.json' | cut -d' ' -f1)"
echo "Pi bin_tags_mission.json ${PISHA:0:8} (승인 ${WANT:0:8})"
[ "$PISHA" = "$WANT" ] || { echo "Pi SHA 불일치"; exit 1; }
echo "설치 끝 — 공유 bin_tags.json은 그대로"
