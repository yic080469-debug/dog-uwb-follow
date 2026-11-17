import subprocess,pathlib
base='/home/cat/uwb-turn15-20261110-192930';tag='m20-uwb-humble:turn15-20261110-192930'
subprocess.run(['docker','build','-t',tag,base],check=True)
r=subprocess.run(['docker','run','--rm','--network','none','--ipc','private','-e','ROS_DOMAIN_ID=95','-e','PYTHONPATH=/app:/repo/robot/uwb_follow/tests','-v',base+':/repo:ro',tag,'bash','-c','python3 -B -m unittest discover -s /repo/robot/uwb_follow/tests -q && python3 -B /repo/robot/uwb_follow/tests/integration_straight.py'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
pathlib.Path(base+'/validation.log').write_text(r.stdout)
for line in r.stdout.splitlines():
 if not line.startswith('[INFO]'):print(line)
raise SystemExit(r.returncode)
