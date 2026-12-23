#!/usr/bin/env bash
# Host orchestration only. The official builder and the two simulator images
# use their own Python installations. Run from any directory with uv on PATH.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
bench="${HEXASHELL_EMBODIEDSWE_ROOT:-$root/../EmbodiedSWE}"
venv="${1:-$root/../envs/bench-embodiedswe}"
if [[ ! -f "$bench/eval/harbor_support/requirements.txt" ]]; then
    echo "Set HEXASHELL_EMBODIEDSWE_ROOT to the official checkout (tested at 67f44e8)" >&2
    exit 1
fi
if [[ ! -x "$venv/bin/python" ]]; then
    uv venv --python 3.12 "$venv"
fi
uv pip install --python "$venv/bin/python" -r "$bench/eval/harbor_support/requirements.txt" \
    -r "$root/scripts/setup/embodiedswe-requirements.txt"
export HEXASHELL_EMBODIEDSWE_ROOT="$(cd "$bench" && pwd)"
export HEXASHELL_EMBODIEDSWE_PYTHON="$(cd "$venv" && pwd)/bin/python"
cd "$root"
"$HEXASHELL_EMBODIEDSWE_PYTHON" -m hexashell.benches.run --bench embodiedswe --task all --check
"$HEXASHELL_EMBODIEDSWE_PYTHON" -m pytest -q tests/test_embodiedswe.py
