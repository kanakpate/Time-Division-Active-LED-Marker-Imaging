#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/_common.sh"
echo "=== Reviewer suite: tests + regenerate ==="
"${PY}" -m unittest discover -s tests -v
"${PY}" analysis/regenerate_manuscript_outputs.py
echo
echo "PASS: tests and regeneration completed."
echo "Checklist: reviewers/REVIEWER_CHECKLIST.md"
echo "Claims map: docs/CLAIMS.md"
