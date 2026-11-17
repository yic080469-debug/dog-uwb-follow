import json, pathlib, secrets, shutil, subprocess, urllib.request
base=pathlib.Path('/home/cat/uwb-api-20261110-185610')
live=pathlib.Path('/home/cat/uwb-follow-v2-20261109')
module=live/'robot/uwb_follow'
def idle():
    with urllib.request.urlopen('http://127.0.0.1:8771/api/status',timeout=3) as r: s=json.load(r)
    assert s['fresh'] and not s['status']['test']['active'] and not s['status']['armed'], 'deployment requires fresh inactive and unarmed state'
idle()
backup=base/'previous-live-source'
for rel in ['m20_follow/ros_node.py','m20_follow/web.py','compose.ros.yaml']:
    dest=backup/rel; dest.parent.mkdir(parents=True,exist_ok=True); shutil.copy2(module/rel,dest)
subprocess.run(['docker','tag','m20-uwb-humble:0.1.0','m20-uwb-humble:before-api-20261110'],check=True)
for rel in ['m20_follow/ros_node.py','m20_follow/web.py','compose.ros.yaml','API.md']:
    shutil.copy2(base/'robot/uwb_follow'/rel,module/rel)
secret_dir=module/'.secrets'; secret_dir.mkdir(mode=0o700,exist_ok=True); secret_dir.chmod(0o700)
secret=secret_dir/'token'
if not secret.exists():
    with secret.open('x') as f: f.write(secrets.token_urlsafe(32)+'\n')
secret.chmod(0o600)
subprocess.run(['docker','compose','-f',str(module/'compose.ros.yaml'),'config','--quiet'],check=True)
idle()
subprocess.run(['docker','tag','m20-uwb-humble:api-20261110-185610','m20-uwb-humble:0.1.0'],check=True)
subprocess.run(['docker','compose','-f',str(module/'compose.ros.yaml'),'up','-d','--no-build','--force-recreate','follow','web'],check=True)
print('DEPLOYED','m20-uwb-humble:api-20261110-185610','secret configured; value not printed')
