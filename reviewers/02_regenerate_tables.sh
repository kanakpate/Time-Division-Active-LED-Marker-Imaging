#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/_common.sh"
echo "=== Reviewer check: regenerate Tables 2-5 / Fig. 4 ==="
echo "Repo: ${REPO_ROOT}"
"${PY}" analysis/regenerate_manuscript_outputs.py
echo "Outputs: analysis/regenerated/"
