#!/usr/bin/env python3
"""Deploy reviewed follow-chain release to the 8771 runtime."""
import hashlib, json, shutil, subprocess, time
from pathlib import Path
BASE=Path('/home/cat/uwb-follow-v2-20261109/robot/uwb_follow')
STAGE=Path('/home/cat/uwb8771-releases/follow-chain-20261115/robot/uwb_follow')
RELEASE=Path('/home/cat/uwb8771-releases/follow-chain-20261115')
CANDIDATE='m20-uwb-humble:follow-chain-20261115'
EXPECTED_RUNNING='sha256:9d45baba3e5456011052a83fe11ff980e764c8cd5c01a8c204d85ff47a1d6168'
FILES=['m20_follow/auto_follow.py','m20_follow/ros_node.py','m20_follow/transport.py','m20_follow/tracking_continuity.py','m20_follow/straight_test.py','m20_follow/web.html']
PRESERVE=['auto_follow.json','execution.json','config.json','dds_udp.xml']
def run(*args,check=True,capture=False): return subprocess.run(args,cwd=BASE,check=check,text=True,capture_output=capture)
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''): h.update(chunk)
    return h.hexdigest()
def image_id(ref): return subprocess.check_output(['docker','image','inspect',ref,'--format','{{.Id}}'],text=True).strip()
def status():
    raw=subprocess.check_output(['curl','-fsS','--max-time','3','http://127.0.0.1:8771/api/status'],text=True)
    return json.loads(raw)
running=subprocess.check_output(['docker','inspect','m20-uwb-humble','--format','{{.Image}}'],text=True).strip()
if running!=EXPECTED_RUNNING: raise RuntimeError(f'Unexpected running image: {running}')
candidate_id=image_id(CANDIDATE)
state_path=BASE/'auto_state'/'stop.json'
state_before=json.loads(state_path.read_text()) if state_path.exists() else {'inhibited':False}
live_before=status(); live_mode=live_before.get('status',{}).get('mode')
if state_before.get('inhibited') and (state_before.get('reason')!='control_taken_over' or live_mode!=0):
    raise RuntimeError(f'Refusing to clear non-stale safety lock: {state_before!r}, live mode={live_mode!r}')
before={p:sha(BASE/p) for p in PRESERVE}
compose_path=BASE/'compose.ros.yaml'; compose_before=compose_path.read_text()
if 'm20-uwb-humble:auto-recovery-20261115' not in compose_before: raise RuntimeError('Compose is not expected auto-recovery release')
run('docker','compose','-f','compose.ros.yaml','stop')
try:
    for rel in FILES:
        target=BASE/rel; temp=target.with_name(target.name+'.follow-chain.tmp')
        shutil.copy2(STAGE/rel,temp); temp.replace(target)
    compose_path.write_text(compose_before.replace('m20-uwb-humble:auto-recovery-20261115',CANDIDATE))
    if state_before.get('inhibited'):
        tmp=state_path.with_suffix('.tmp'); tmp.write_text(json.dumps({'inhibited':False,'reason':'waiting_tag','mode_owned':False})); tmp.replace(state_path)
    run('docker','compose','-f','compose.ros.yaml','config','--quiet')
    run('docker','compose','-f','compose.ros.yaml','up','-d','--no-build')
except Exception:
    compose_path.write_text(compose_before)
    raise
actual=subprocess.check_output(['docker','inspect','m20-uwb-humble','--format','{{.Image}}'],text=True).strip()
if actual!=candidate_id: raise RuntimeError(f'Container image mismatch: {actual} != {candidate_id}')
last=None
for _ in range(10):
    time.sleep(1)
    try:
        last=status(); af=last.get('status',{}).get('auto_follow',{})
        if af.get('enabled') and not af.get('inhibited') and af.get('phase')=='waiting_tag': break
    except Exception: pass
else: raise RuntimeError(f'Unexpected post-deploy status: {last!r}')
after={p:sha(BASE/p) for p in PRESERVE}
if before!=after: raise RuntimeError(f'Runtime config changed unexpectedly: {before} -> {after}')
record={'candidate_image':actual,'previous_image':running,'state_before':state_before,'state_after':json.loads(state_path.read_text()),'live_before':live_before,'live_after':last,'preserved':after,'deployed_files':FILES,'restart_policy':'unless-stopped'}
(RELEASE/'deployed.json').write_text(json.dumps(record,indent=2,ensure_ascii=False)); print(json.dumps(record,indent=2,ensure_ascii=False))

