#!/usr/bin/env python3
"""Run a command with this project's isolated native dependencies."""
import os
from pathlib import Path
import sys

project_root = Path(__file__).resolve().parents[2]
prefix = project_root / ".deps" / "env"
if len(sys.argv) < 2:
    raise SystemExit("Usage: python3 dev/dependencies/run.py <command> [arguments...]")
if not (prefix / "conda-meta" / "history").exists():
    raise SystemExit("Dependencies are absent; run dev/dependencies/install_macos.py first.")

environment = os.environ.copy()
environment["PATH"] = str(prefix / "bin") + os.pathsep + environment.get("PATH", "")
environment["CMAKE_PREFIX_PATH"] = str(prefix) + (
    os.pathsep + environment["CMAKE_PREFIX_PATH"] if environment.get("CMAKE_PREFIX_PATH") else ""
)
pkg_paths = [str(prefix / "lib" / "pkgconfig"), str(prefix / "share" / "pkgconfig")]
if environment.get("PKG_CONFIG_PATH"):
    pkg_paths.append(environment["PKG_CONFIG_PATH"])
environment["PKG_CONFIG_PATH"] = os.pathsep.join(pkg_paths)
os.execvpe(sys.argv[1], sys.argv[1:], environment)
