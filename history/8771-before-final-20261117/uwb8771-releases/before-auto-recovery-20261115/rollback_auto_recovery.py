#!/usr/bin/env python3
"""Restore the exact 8771 release saved before automatic-recovery changes."""
import hashlib, json, subprocess, tarfile
from pathlib import Path

backup = Path('/home/cat/uwb8771-releases/before-auto-recovery-20261115')
manifest = json.loads((backup/'manifest.json').read_text())
base = Path(manifest['base'])
tag = manifest['image_tag']

def run(*args):
    return subprocess.run(args, check=True, cwd=base)

image = subprocess.run(['docker','image','inspect',tag,'--format','{{.Id}}'],capture_output=True,text=True)
if image.returncode or image.stdout.strip() != manifest['image_id']:
    expected=(backup/'image.sha256').read_text().split()[0]
    digest=hashlib.sha256()
    with (backup/'image.tar').open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''): digest.update(chunk)
    if digest.hexdigest()!=expected: raise RuntimeError('Backup image checksum mismatch')
    run('docker','image','load','-i',str(backup/'image.tar'))
    actual=subprocess.check_output(['docker','image','inspect',tag,'--format','{{.Id}}'],text=True).strip()
    if actual!=manifest['image_id']: raise RuntimeError('Restored image ID mismatch')

run('docker','compose','-f','compose.ros.yaml','stop')
with tarfile.open(backup/'sources-config.tar.gz') as archive:
    for member in archive.getmembers():
        target=(base/member.name).resolve()
        if base.resolve() not in target.parents and target != base.resolve(): raise RuntimeError('Invalid backup path')
        if member.issym() or member.islnk(): raise RuntimeError('Unexpected backup link')
    archive.extractall(base)
run('docker','compose','-f','compose.ros.yaml','config','--quiet')
run('docker','compose','-f','compose.ros.yaml','up','-d','--no-build')
print('Restored before-auto-recovery release.')
