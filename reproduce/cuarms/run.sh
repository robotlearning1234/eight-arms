#!/usr/bin/env bash
# run.sh OUT : run cuArms' own 8-arm, 40-target benchmark at the commit we used. Needs an NVIDIA GPU (we used an
# RTX PRO 6000; about two minutes per episode) and uv. Then compare with the plans in bench/cuarms/plans.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); root=$(cd "$here/../.." && pwd)
mkdir -p "$1"; out=$(cd "$1" && pwd)
[ -d "$out/cuarms" ] || git clone https://github.com/NVlabs/cuarms.git "$out/cuarms"
cd "$out/cuarms"
git checkout -q 6589fad0
UV_PYTHON=3.11 uv sync --frozen --extra cu12 --extra render
cd applications
for episode in 0 1 2 3 4 5 6 7 8 9; do
  ../.venv/bin/python roboballet.py --num-arms 8 --targets 40 --episode $episode --seed 0 --headless --out "$out/runs"
done
"$root/.venv/bin/python" "$here/pack.py" "$out/runs" "$out/plans"
echo "now: $root/.venv/bin/python $root/bench/run.py baseline --plans $out/plans"
