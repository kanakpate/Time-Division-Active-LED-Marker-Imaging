#!/usr/bin/env python3
"""Cross-platform interactive launcher for manuscript reviewers."""

from __future__ import annotations

import os
import subprocess
import sys
import webbrowser
from pathlib import Path


def repo_root() -> Path:
    here = Path(__file__).resolve().parent
    for candidate in (here.parent, here.parent.parent):
        if (candidate / "analysis" / "regenerate_manuscript_outputs.py").is_file():
            return candidate
        if (candidate / "GitHub_mirror" / "analysis" / "regenerate_manuscript_outputs.py").is_file():
            return candidate / "GitHub_mirror"
    return here.parent


def run_python(*args: str) -> int:
    root = repo_root()
    cmd = [sys.executable, *args]
    print(">", " ".join(cmd))
    print("cwd:", root)
    return subprocess.call(cmd, cwd=str(root))


def open_path(rel: str) -> None:
    root = repo_root()
    path = root / rel
    if not path.exists():
        print(f"Missing: {path}")
        return
    print(f"Opening: {path}")
    if path.suffix.lower() in {".html", ".htm", ".md", ".txt", ".json", ".csv", ".svg"}:
        webbrowser.open(path.as_uri())
    if sys.platform.startswith("win"):
        os.startfile(path)  # type: ignore[attr-defined]
    elif sys.platform == "darwin":
        subprocess.call(["open", str(path)])
    else:
        subprocess.call(["xdg-open", str(path)])


ACTIONS = [
    ("1", "Run unit tests (20 tests, no hardware)", lambda: run_python("-m", "unittest", "discover", "-s", "tests", "-v")),
    ("2", "Regenerate Tables 2–5 and Fig. 4 from immutable logs", lambda: run_python("analysis/regenerate_manuscript_outputs.py")),
    ("3", "Open claim → evidence map (docs/CLAIMS.md)", lambda: open_path("docs/CLAIMS.md")),
    ("4", "Open regenerated metric summary JSON", lambda: open_path("analysis/regenerated/manuscript_metrics_summary.json")),
    ("5", "Open regenerated Table 5b summary", lambda: open_path("analysis/regenerated/table5_panel_b.md")),
    ("6", "Open regenerated Fig. 4 SVG", lambda: open_path("analysis/regenerated/figure4_trial_abs_errors.svg")),
    ("7", "Open reviewer checklist", lambda: open_path("reviewers/REVIEWER_CHECKLIST.md")),
    ("8", "Open repository README", lambda: open_path("README.md")),
]


def main() -> int:
    root = repo_root()
    print("=" * 72)
    print("REVIEWER LAUNCHER — Time-Division Active LED Marker Imaging")
    print("=" * 72)
    print(f"Repository root: {root}")
    print("Hardware is NOT required for these checks.\n")
    for key, label, _ in ACTIONS:
        print(f"  [{key}] {label}")
    print("  [Q] Quit")
    print()
    while True:
        choice = input("Select option: ").strip().upper()
        if choice in {"Q", "QUIT", "EXIT", ""}:
            print("Done.")
            return 0
        for key, _label, fn in ACTIONS:
            if choice == key:
                code = fn()
                if isinstance(code, int) and code != 0:
                    print(f"(exit code {code})")
                print()
                break
        else:
            print("Unknown option.")


if __name__ == "__main__":
    raise SystemExit(main())
