#!/usr/bin/env python3
"""Rebuild the frozen-V4 patch and verify its application and every file hash."""
from pathlib import Path
import hashlib
import json
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
baseline = root / 'build/predictive_roi/m00-frozen'
out = root / 'deliverables/predictive_roi/integration'
if not baseline.is_dir():
    raise SystemExit('Missing frozen V4 snapshot; refusing to substitute Git HEAD')
roots = ['io', 'src', 'tasks/auto_aim', 'tasks/omniperception',
         'tests/predictive_roi', 'docs/predictive_roi', 'dev/predictive_roi']
paths = {'configs/predictive_roi.review.yaml', 'configs/sentry.yaml', 'tests/topic_loop_test.cpp',
         'deliverables/predictive_roi/m00/REMAINING_SKIPPED.json',
         'deliverables/predictive_roi/integration/INTEGRATION_CHECK.md'}
for tree in (root, baseline):
    for folder in roots:
        for p in (tree / folder).rglob('*'):
            if p.is_file() and p.name != '.DS_Store' and '__pycache__' not in p.parts:
                paths.add(p.relative_to(tree).as_posix())

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None

files = []
with tempfile.TemporaryDirectory(prefix='roi-package-') as tmp:
    stage = Path(tmp)
    for name in sorted(paths):
        old, new = baseline / name, root / name
        before, after = digest(old), digest(new)
        if before == after:
            continue
        files.append(dict(path=name, before_sha256=before, after_sha256=after))
        for source, side in ((old, 'a'), (new, 'b')):
            if source.is_file():
                dest = stage / side / name
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, dest)
    diff = subprocess.run(['git', 'diff', '--no-index', '--src-prefix=',
                           '--dst-prefix=', 'a', 'b'], cwd=stage, capture_output=True)
    if diff.returncode not in (0, 1):
        raise RuntimeError(diff.stderr.decode())
    patch = out / 'frozen-v4-to-current.patch'
    patch.write_bytes(diff.stdout)
    check = stage / 'verify'
    shutil.copytree(stage / 'a', check)
    subprocess.run(['git', 'apply', '--check', str(patch)], cwd=check, check=True)
    subprocess.run(['git', 'apply', str(patch)], cwd=check, check=True)
    for entry in files:
        if digest(check / entry['path']) != entry['after_sha256']:
            raise RuntimeError('Applied hash mismatch: ' + entry['path'])
manifest = dict(date='2026-12-05', baseline=str(baseline.relative_to(root)),
                files=files, patch_sha256=digest(patch), patch_apply_check_exit=0,
                patch_apply_and_all_file_hash_verify_exit=0,
                evidence=[dict(path=p.relative_to(root).as_posix(), sha256=digest(p))
                          for p in sorted(out.glob('*.log'))])
(out / 'change_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
print(f'Verified patch application and SHA256 for {len(files)} changed files')
print('patch SHA256: ' + manifest['patch_sha256'])
