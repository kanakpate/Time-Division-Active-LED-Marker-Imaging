#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/_common.sh"
if [[ ! -f analysis/regenerated/manuscript_metrics_summary.json ]]; then
  "${PY}" analysis/regenerate_manuscript_outputs.py
fi
for f in \
  analysis/regenerated/manuscript_metrics_summary.json \
  analysis/regenerated/table5_panel_b.md \
  analysis/regenerated/README_regenerated.md
do
  if command -v xdg-open >/dev/null 2>&1; then xdg-open "${REPO_ROOT}/${f}"
  elif command -v open >/dev/null 2>&1; then open "${REPO_ROOT}/${f}"
  else echo "${REPO_ROOT}/${f}"; fi
done
