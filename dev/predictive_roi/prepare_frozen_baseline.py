#!/usr/bin/env python3
"""Restore the immutable historical test input without publishing build caches."""
from pathlib import Path, PurePosixPath
import hashlib
import json
import shutil
import tarfile

SNAPSHOT_ID = 'f334523db462d8f2cebb110e6c5363327e486fb46561e59252295e033993c181'
ROOT = Path(__file__).resolve().parents[2]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def relative(name):
    path = PurePosixPath(name)
    if path.is_absolute() or '..' in path.parts or not path.parts:
        raise ValueError('Unsafe historical path: ' + name)
    return path


def inputs(root=ROOT):
    fixture = root / 'tests/fixtures/predictive_roi'
    metadata = json.loads((fixture / 'overlay.json').read_text())
    snapshot = json.loads((root / 'docs/predictive_roi/implementation_prompts/SOURCE_SNAPSHOT.json').read_text())
    canonical = json.dumps({key: snapshot[key] for key in ('files', 'reference_documents')},
                           sort_keys=True, ensure_ascii=False, separators=(',', ':')).encode()
    if snapshot['snapshot_id'] != SNAPSHOT_ID or hashlib.sha256(canonical).hexdigest() != SNAPSHOT_ID:
        raise ValueError('Historical snapshot identity differs; refusing to rewrite expectations')
    archive = fixture / metadata['archive']
    if archive.parent != fixture or digest(archive) != metadata['sha256']:
        raise ValueError('Frozen overlay archive SHA256 differs')
    if metadata['snapshot_id'] != SNAPSHOT_ID:
        raise ValueError('Overlay is for a different historical snapshot')
    overlay = {}
    with tarfile.open(archive, 'r:gz') as tar:
        for item in tar:
            relative(item.name)
            if not item.isfile() or item.name in overlay or item.name not in snapshot['files']:
                raise ValueError('Unexpected historical archive entry: ' + item.name)
            expected = snapshot['files'][item.name]
            if item.size != expected['bytes']:
                raise ValueError('Historical archive entry size differs: ' + item.name)
            data = tar.extractfile(item).read()
            if hashlib.sha256(data).hexdigest() != expected['sha256']:
                raise ValueError('Historical archive entry hash differs: ' + item.name)
            overlay[item.name] = data
    if sorted(overlay) != sorted(metadata['overrides']):
        raise ValueError('Overlay entry list differs')
    for name, expected in snapshot['reference_documents'].items():
        relative(name)
        if not (root / name).is_file() or digest(root / name) != expected:
            raise ValueError('Frozen reference document differs: ' + name)
    return snapshot, overlay


def restore(root=ROOT):
    snapshot, overlay = inputs(root)
    # Legacy configuration tests write YAML into this ignored scratch directory.
    (root / 'build/implementation-m00').mkdir(parents=True, exist_ok=True)
    target = root / 'build/predictive_roi/m00-frozen'
    for name, expected in snapshot['files'].items():
        relative(name)
        output = target / name
        if output.is_file() and digest(output) == expected['sha256']:
            continue
        if output.exists():
            raise ValueError('Existing frozen input differs; inspect it before replacing: ' + str(output))
        output.parent.mkdir(parents=True, exist_ok=True)
        if name in overlay:
            output.write_bytes(overlay[name])
        else:
            source = root / name
            if not source.is_file() or digest(source) != expected['sha256']:
                raise ValueError('No matching current file or historical override: ' + name)
            shutil.copyfile(source, output)
        if output.stat().st_size != expected['bytes'] or digest(output) != expected['sha256']:
            raise ValueError('Restored input verification failed: ' + name)
    print('Restored and verified', len(snapshot['files']), 'files; snapshot_id=' + SNAPSHOT_ID)


if __name__ == '__main__':
    restore()
