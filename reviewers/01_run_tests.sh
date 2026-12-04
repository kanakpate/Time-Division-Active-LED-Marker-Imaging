#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/_common.sh"
echo "=== Reviewer check: unit tests (no hardware) ==="
echo "Repo: ${REPO_ROOT}"
"${PY}" -m unittest discover -s tests -v
