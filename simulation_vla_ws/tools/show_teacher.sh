#!/usr/bin/env bash
# Isaac 창을 열고 교사 시연(학습 데이터 생성 환경)을 눈으로 확인합니다.
#   tools/show_teacher.sh [SEED ...]     기본: 7(누운 물품) 4(세운 물품) 1(섞인 회차)
# 마지막 데이터 묶음과 같은 조건: 도메인 랜덤화, 손상 물품 40%, 도킹 오차 후 정렬.
# 결과는 ~/waffle_mpx/learning_runs/p3-view-<시각>/ 에 저장됩니다 (demos/, failed/).
set -eo pipefail
ASSETS=$(cd "$(dirname "$0")/.." && pwd)
SEEDS=("$@"); [ ${#SEEDS[@]} -eq 0 ] && SEEDS=(7 4 1)
source ~/waffle_mpx/src/tools/lyrical_env.bash >/dev/null 2>&1 || true
OUT=~/waffle_mpx/learning_runs/p3-view-$(date +%Y%m%d-%H%M%S)
echo "seeds ${SEEDS[*]} -> $OUT"
~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_teacher.py" ~/waffle_mpx/simulation/project3_fixed/scene.usda "$OUT" \
  --seeds "${SEEDS[@]}" --randomize --damage 0.4 --align-noise .03 .015 6 --show
