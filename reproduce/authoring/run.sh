#!/usr/bin/env bash
# run.sh STAGE OUT : give a coding agent the same task, start programs and simulator, and let it write a planner.
#   STAGE   1-from-scratch | 2-repair | 3-short
#   AGENT   command that reads the prompt on standard input (default: codex exec with the model we used)
# An agent session is not repeatable: another run gives another program. Ours took hours and ran in a sandbox
# without web access that showed only the workspace. Run it in a container or virtual machine: it executes what it writes.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); root=$(cd "$here/../.." && pwd)
stage=$1; out=$2
[ -d "$here/$stage/given" ] || { echo "no stage $stage" >&2; exit 2; }
[ -e "$out" ] && { echo "$out exists" >&2; exit 2; }
mkdir -p "$out"
cp -r "$root/bench/arena.py" "$root/bench/cells" "$root/bench/sim" "$here/$stage/given/." "$out/"
export PATH="$root/.venv/bin:$PATH" PYTHONHASHSEED=0
cd "$out"
exec ${AGENT:-codex exec --skip-git-repo-check -m gpt-6.3-astra -c model_reasoning_effort=max --sandbox workspace-write -} < PROMPT.txt
