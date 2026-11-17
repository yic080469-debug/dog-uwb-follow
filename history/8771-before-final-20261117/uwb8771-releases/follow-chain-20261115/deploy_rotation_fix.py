#!/usr/bin/env python3
import hashlib,json,shutil,subprocess,time
from pathlib import Path
BASE=Path('/home/cat/uwb-follow-v2-20261109/robot/uwb_follow')
STAGE=Path('/home/cat/uwb8771-releases/follow-chain-20261115/robot/uwb_follow')
RELEASE=Path('/home/cat/uwb8771-releases/follow-chain-20261115')
CANDIDATE='m20-uwb-humble:rotation-fix-20261115'
EXPECTED='sha256:4fd2029d9453a79c51663e7aeff56995fdbe7f3ad6465cf940d6fb11e0a1db7b'
FILES=['m20_follow/auto_follow.py','m20_follow/ros_node.py','m20_follow/side_search.py']
PRESERVE=['auto_follow.json','execution.json','config.json','dds_udp.xml']
def run(*args): return subprocess.run(args,cwd=BASE,check=True,text=True)
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for c in iter(lambda:f.read(1048576),b''): h.update(c)
 return h.hexdigest()
def status():
 return json.loads(subprocess.check_output(['curl','-fsS','--max-time','3','http://127.0.0.1:8771/api/status'],text=True))
running=subprocess.check_output(['docker','inspect','m20-uwb-humble','--format','{{.Image}}'],text=True).strip()
if running!=EXPECTED: raise RuntimeError('unexpected running image '+running)
candidate_id=subprocess.check_output(['docker','image','inspect',CANDIDATE,'--format','{{.Id}}'],text=True).strip()
before={p:sha(BASE/p) for p in PRESERVE}; compose=BASE/'compose.ros.yaml'; old=compose.read_text()
if 'm20-uwb-humble:follow-chain-20261115' not in old: raise RuntimeError('unexpected compose image')
state=BASE/'auto_state/stop.json'; before_state=json.loads(state.read_text()) if state.exists() else {}
run('docker','compose','-f','compose.ros.yaml','stop')
for rel in FILES:
 target=BASE/rel; tmp=target.with_name(target.name+'.rotation-fix.tmp'); shutil.copy2(STAGE/rel,tmp); tmp.replace(target)
compose.write_text(old.replace('m20-uwb-humble:follow-chain-20261115',CANDIDATE))
# The pre-deploy state was explicitly returned to waiting_tag; preserve that safe state.
if before_state.get('inhibited'):
 tmp=state.with_suffix('.tmp'); tmp.write_text(json.dumps({'inhibited':False,'reason':'waiting_tag','mode_owned':False})); tmp.replace(state)
run('docker','compose','-f','compose.ros.yaml','config','--quiet')
run('docker','compose','-f','compose.ros.yaml','up','-d','--no-build')
actual=subprocess.check_output(['docker','inspect','m20-uwb-humble','--format','{{.Image}}'],text=True).strip()
if actual!=candidate_id: raise RuntimeError('image mismatch')
last=None
for _ in range(15):
 time.sleep(1)
 try:
  last=status()['status']; af=last.get('auto_follow',{})
  if af.get('enabled') and not af.get('inhibited') and af.get('phase')=='waiting_tag': break
 except Exception: pass
else: raise RuntimeError('post status '+repr(last))
after={p:sha(BASE/p) for p in PRESERVE}
if before!=after: raise RuntimeError('config changed')
rec={'candidate_image':actual,'previous_image':running,'backup':'/home/cat/uwb8771-releases/before-rotation-fix-20261115','state_before':before_state,'state_after':json.loads(state.read_text()),'live_after':last,'deployed_files':FILES,'restart_policy':'unless-stopped'}
(RELEASE/'rotation-fix-deployed.json').write_text(json.dumps(rec,indent=2,ensure_ascii=False)); print(json.dumps(rec,indent=2,ensure_ascii=False))
