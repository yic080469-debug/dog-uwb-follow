import pathlib,json,urllib.request,subprocess,shutil
base=pathlib.Path('/home/cat/uwb-start45-20261110-192341');tag='m20-uwb-humble:start45-20261110-192341'
root=pathlib.Path('/home/cat/uwb-follow-v2-20261109/robot/uwb_follow')
def idle():
 s=json.load(urllib.request.urlopen('http://127.0.0.1:8771/api/status',timeout=3))
 assert s['fresh'] and s['status']['test']['active'] is False and s['status']['armed'] is False,'deployment blocked: not confirmed inactive'
idle()
backup=base/'previous-live-source';backup.mkdir(exist_ok=True)
for name in ('adaptive_forward.py','ros_node.py','web.html'):
 shutil.copy2(root/'m20_follow'/name,backup/name)
 shutil.copy2(base/'robot/uwb_follow/m20_follow'/name,root/'m20_follow'/name)
subprocess.run(['docker','tag','m20-uwb-humble:0.1.0','m20-uwb-humble:before-start45-20261110'],check=True)
idle()
subprocess.run(['docker','tag',tag,'m20-uwb-humble:0.1.0'],check=True)
subprocess.run(['docker','compose','-f',str(root/'compose.ros.yaml'),'up','-d','--no-build','--force-recreate','follow','web'],check=True)
print('DEPLOYED',tag)
