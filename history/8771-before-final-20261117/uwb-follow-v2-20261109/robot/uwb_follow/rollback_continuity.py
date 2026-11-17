#!/usr/bin/env python3
"""Restore the exact pre-continuity automatic-follow release; run on the dog as cat."""
import hashlib
import json
import subprocess
import tarfile
from pathlib import Path

backup = Path('/home/cat/uwb8771-releases/before-continuity-20261112')
manifest = json.loads((backup/'manifest.json').read_text())
base = Path(manifest['base'])
tag = manifest['image_tag']
def run(*args):
    return subprocess.run(args, check=True, cwd=base)

image = subprocess.run(['docker', 'image', 'inspect', tag, '--format', '{{.Id}}'],
                       capture_output=True, text=True)
if image.returncode or image.stdout.strip() != manifest['image_id']:
    expected = (backup/'image.sha256').read_text().split()[0]
    with (backup/'image.tar').open('rb') as stream:
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            digest.update(chunk)
    if digest.hexdigest() != expected:
        raise RuntimeError('Backup image checksum mismatch')
    run('docker', 'image', 'load', '-i', str(backup/'image.tar'))
    actual = subprocess.check_output(['docker', 'image', 'inspect', tag, '--format', '{{.Id}}'], text=True).strip()
    if actual != manifest['image_id']:
        raise RuntimeError('Restored image ID mismatch')

run('docker', 'compose', '-f', 'compose.ros.yaml', 'stop')
with tarfile.open(backup/'sources-config.tar.gz') as archive:
    for member in archive.getmembers():
        target = (base/member.name).resolve()
        if base.resolve() not in target.parents and target != base.resolve():
            raise RuntimeError('Invalid backup path')
        if member.issym() or member.islnk():
            raise RuntimeError('Unexpected backup link')
    members = [m for m in archive.getmembers() if not (m.name.startswith('auto_state') and (base/'auto_state/stop.json').exists())]
    archive.extractall(base, members=members)
compose = base/'compose.ros.yaml'
compose.write_text(compose.read_text().replace('image: m20-uwb-humble:auto-20261112', 'image: '+tag))
run('docker', 'compose', '-f', 'compose.ros.yaml', 'config', '--quiet')
run('docker', 'compose', '-f', 'compose.ros.yaml', 'up', '-d', '--no-build')
print('Restored previous automatic-follow release. Existing stop inhibition is preserved.')
