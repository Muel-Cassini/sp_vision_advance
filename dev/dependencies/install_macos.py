#!/usr/bin/env python3
"""Install the reviewed lock into .deps/env, without global shell changes."""
from pathlib import Path
import platform
import subprocess
import tarfile
from urllib.request import urlretrieve

if platform.system() != "Darwin" or platform.machine() != "arm64":
    raise SystemExit("This lock is for native Apple Silicon macOS only.")

project_root = Path(__file__).resolve().parents[2]
directory = project_root / ".deps"
directory.mkdir(exist_ok=True)
binary = directory / "bin" / "micromamba"
if not binary.exists():
    archive = directory / "micromamba-osx-arm64.tar.bz2"
    urlretrieve("https://micro.mamba.pm/api/micromamba/osx-arm64/latest", archive)
    with tarfile.open(archive, "r:bz2") as package:
        payload = package.extractfile("bin/micromamba")
        if payload is None:
            raise SystemExit("Downloaded package does not contain micromamba.")
        binary.parent.mkdir(exist_ok=True)
        binary.write_bytes(payload.read())
        binary.chmod(0o755)

prefix = directory / "env"
operation = "install" if (prefix / "conda-meta" / "history").exists() else "create"
subprocess.run(
    [str(binary), "--no-rc", "--root-prefix", str(directory / "mamba"), operation,
     "--prefix", str(prefix), "--file", str(Path(__file__).with_name("macos-arm64.explicit.txt")),
     "--yes"], check=True,
)
