#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd "$ROOT"
[[ ! -f .venv-linux/bin/activate ]] || source .venv-linux/bin/activate
model="${ELF3_MODEL:-$ROOT/models/elf3_dof31_head1/elf3_dof31_head1.urdf}"
[[ -f "$model" ]] || python3 scripts/fetch_model.py
exec python3 scripts/replay_test.py --model "$model" "$@"
