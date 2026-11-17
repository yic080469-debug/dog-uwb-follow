#!/usr/bin/env python3
"""Deploy automatic recovery after verifying the reviewed continuity release."""
import hashlib, json, shutil, subprocess, time
from pathlib import Path

base = Path('/home/cat/uwb-follow-v2-20261109/robot/uwb_follow')
stage = Path('/home/cat/uwb8771-releases/auto-recovery-20261115/robot/uwb_follow')
candidate = 'm20-uwb-humble:auto-recovery-20261115'
expected_previous = 'sha256:f906502636b041134226a3e271eda4eed3f7b54347c2116917e9fec67c3fe567'
recoverable = {'test_rear_turn_stalled', 'test_rear_alignment_limit',
               'test_side_search_limit', 'test_side_search_stalled'}

def run(*args):
    return subprocess.run(args, cwd=base, check=True)

def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for c in iter(lambda: f.read(1024*1024), b''): h.update(c)
    return h.hexdigest()

current = subprocess.check_output(['docker','inspect','m20-uwb-humble','--format','{{.Image}}'], text=True).strip()
if current != expected_previous:
    raise RuntimeError('Running image differs from reviewed continuity release: '+current)
candidate_id = subprocess.check_output(['docker','image','inspect',candidate,'--format','{{.Id}}'], text=True).strip()
state_file = base/'auto_state/stop.json'
state_before = json.loads(state_file.read_text()) if state_file.exists() else {'inhibited':False}
if state_before.get('inhibited') and state_before.get('reason') not in recoverable:
    raise RuntimeError('Current lock is an operator/safety lock; deployment will not clear it')
preserve = ['auto_follow.json','execution.json','config.json','dds_udp.xml','auto_state/stop.json']
before = {p: sha(base/p) if (base/p).exists() else None for p in preserve}
files = ['m20_follow/auto_follow.py','m20_follow/ros_node.py','m20_follow/web.html']
run('docker','compose','-f','compose.ros.yaml','stop')
for rel in files:
    target = base/rel
    temp = target.with_name(target.name+'.auto-recovery.tmp')
    shutil.copyfile(stage/rel, temp)
    temp.replace(target)
compose = base/'compose.ros.yaml'
compose.write_text(compose.read_text().replace(
    'image: m20-uwb-humble:continuity-20261112',
    'image: m20-uwb-humble:auto-recovery-20261115'))
if state_before.get('inhibited') and state_before.get('reason') in recoverable:
    tmp = state_file.with_suffix('.tmp')
    tmp.write_text(json.dumps({'inhibited':False,'reason':'waiting_tag'}))
    tmp.replace(state_file)
run('docker','compose','-f','compose.ros.yaml','config','--quiet')
run('docker','compose','-f','compose.ros.yaml','up','-d','--no-build')
time.sleep(3)
after = {p: sha(base/p) if (base/p).exists() else None for p in preserve}
for p in preserve[:-1]:
    if before[p] != after[p]: raise RuntimeError('Unexpected runtime configuration change: '+p)
actual = subprocess.check_output(['docker','inspect','m20-uwb-humble','--format','{{.Image}}'], text=True).strip()
if actual != candidate_id:
    raise RuntimeError('Container image mismatch after deploy')
record = {'candidate_image':actual, 'previous_image':current, 'state_before':state_before,
          'state_after':json.loads(state_file.read_text()), 'preserved':after, 'deployed_files':files}
(Path('/home/cat/uwb8771-releases/auto-recovery-20261115')/'deployed.json').write_text(json.dumps(record,indent=2))
print(json.dumps(record,indent=2))
