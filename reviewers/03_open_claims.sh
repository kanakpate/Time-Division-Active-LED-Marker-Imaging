#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/_common.sh"
TARGET="${REPO_ROOT}/docs/CLAIMS.md"
if command -v xdg-open >/dev/null 2>&1; then xdg-open "${TARGET}"
elif command -v open >/dev/null 2>&1; then open "${TARGET}"
else echo "${TARGET}"; fi
