#!/usr/bin/env python3
"""Check portable handoff documents and release fixture; no hardware claims."""
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import re
import shutil
import tempfile
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[2]
DOCS = ['README.md', 'NOTICE.md', 'CONTRIBUTING.md', 'docs/HANDOFF.md',
        'docs/ARCHITECTURE.md', 'docs/BUILD_AND_TEST.md', 'docs/RUNTIME.md',
        'docs/NEXT_STEPS.md', 'docs/CHANGELOG.md',
        'docs/validation/2026-12-05.md', 'docs/validation/2026-12-10.md',
        'docs/deployment/ROUND1_LEGACY_GESTALT.md',
        'docs/deployment/ROUND1_ACCEPTANCE.md',
        'docs/deployment/ROUND1_HANDOFF.md',
        'docs/analysis/2026-12-09_upstream_backlog.md',
        'docs/analysis/2026-12-09_upstream_review_and_v4_assessment.md']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify-import', action='store_true', help='also compare source files to the first-publication snapshot')
    parser.add_argument('--fresh-restore', action='store_true', help='restore historical inputs in an empty temporary directory')
    args = parser.parse_args()
    count = 0
    for name in DOCS:
        document = ROOT / name
        for match in re.finditer(r'!?\[[^\]]*\]\(([^)\n]+)\)', document.read_text()):
            target = match.group(1).split()[0].strip('<>')
            if not target or target.startswith('#') or re.match(r'[A-Za-z][A-Za-z0-9+.-]*:', target):
                continue
            path = unquote(target.split('#', 1)[0])
            if path and not (document.parent / path).exists():
                raise SystemExit('Broken handoff link: ' + name + ' -> ' + target)
            count += 1
    module_path = ROOT / 'dev/predictive_roi/prepare_frozen_baseline.py'
    spec = importlib.util.spec_from_file_location('frozen_inputs', module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    snapshot, overlay = module.inputs(ROOT)
    # A valid cached frozen tree can hide a missing override after later source edits.
    # Check that a clean checkout has every historical byte before trusting the cache.
    for name, expected in snapshot['files'].items():
        if name not in overlay:
            source = ROOT / name
            if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest() != expected['sha256']:
                raise SystemExit('Missing historical override for changed source: ' + name)
    if args.fresh_restore:
        with tempfile.TemporaryDirectory(prefix='sp-vision-frozen-check-') as directory:
            fresh = Path(directory)
            names = set(snapshot['files']) | set(snapshot['reference_documents'])
            names.update({'docs/predictive_roi/implementation_prompts/SOURCE_SNAPSHOT.json',
                          'tests/fixtures/predictive_roi/overlay.json',
                          'tests/fixtures/predictive_roi/frozen-v4-overlay.tar.gz'})
            for name in names:
                module.relative(name)
                source = ROOT / name
                if source.is_file():
                    target = fresh / name
                    target.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(source, target)
            module.restore(fresh)
            print('Fresh restore verified: no pre-existing build cache used')
    if args.verify_import:
        manifest = json.loads((ROOT / 'SOURCE_PROVENANCE.json').read_text())
        for name, expected in manifest['imported_files'].items():
            source = ROOT / name
            if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest() != expected:
                raise SystemExit('First-publication source differs: ' + name)
        print('First-publication import verified:', len(manifest['imported_files']), 'files')
    print('Handoff links:', count, '; historical inputs:', len(snapshot['files']),
          '; overlay entries:', len(overlay), '; no algorithm/hardware test implied')


if __name__ == '__main__':
    main()
