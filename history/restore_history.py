"""Reassemble private Release assets and restore verified historical backups.

Usage: python history/restore_history.py --parts DIR --output NEW_DIRECTORY
No robot connection, Docker loading or motion is performed.
"""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import tempfile
import zipfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--parts', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
index = json.loads(Path(__file__).with_name('8771-history-assets.json').read_text())
args.output.mkdir(parents=True, exist_ok=False)
with tempfile.TemporaryFile() as bundle:
    total = hashlib.sha256()
    for part in index['parts']:
        data = (args.parts/part['name']).read_bytes()
        assert len(data) == part['size'] and hashlib.sha256(data).hexdigest() == part['sha256']
        bundle.write(data)
        total.update(data)
    assert total.hexdigest() == index['bundle_sha256']
    bundle.seek(0)
    with zipfile.ZipFile(bundle) as z:
        manifest = json.loads(z.read('manifest.json'))
        for row in manifest['files']:
            name = PurePosixPath(row['path'])
            assert not name.is_absolute() and '..' not in name.parts
            dest = args.output.joinpath(*name.parts)
            dest.parent.mkdir(parents=True, exist_ok=True)
            h = hashlib.sha256()
            with dest.open('wb') as f:
                for obj in row['objects']:
                    data = z.read('objects/'+obj)
                    assert hashlib.sha256(data).hexdigest() == obj
                    f.write(data)
                    h.update(data)
            assert dest.stat().st_size == row['size'] and h.hexdigest() == row['sha256']
            dest.chmod(row['mode'])
    print('Restored and verified', len(manifest['files']), 'historical files')
