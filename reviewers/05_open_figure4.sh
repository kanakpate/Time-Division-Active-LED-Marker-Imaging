#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/_common.sh"
if [[ ! -f analysis/regenerated/figure4_trial_abs_errors.svg ]]; then
  "${PY}" analysis/regenerate_manuscript_outputs.py
fi
TARGET="${REPO_ROOT}/analysis/regenerated/figure4_trial_abs_errors.svg"
if command -v xdg-open >/dev/null 2>&1; then xdg-open "${TARGET}"
elif command -v open >/dev/null 2>&1; then open "${TARGET}"
else echo "${TARGET}"; fi
