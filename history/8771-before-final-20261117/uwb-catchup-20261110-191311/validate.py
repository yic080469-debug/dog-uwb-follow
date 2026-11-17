import subprocess,pathlib
base='/home/cat/uwb-catchup-20261110-191311';tag='m20-uwb-humble:catchup-20261110-191311'
subprocess.run(['tar','-xf',base+'/source.tar','-C',base],check=True)
subprocess.run(['docker','build','-t',tag,base],check=True)
cmd=['docker','run','--rm','--network','none','--ipc','private','-e','ROS_DOMAIN_ID=95','-e','PYTHONPATH=/app:/repo/robot/uwb_follow/tests','-v',base+':/repo:ro',tag,'bash','-c','python3 -B -m unittest discover -s /repo/robot/uwb_follow/tests -q && python3 -B /repo/robot/uwb_follow/tests/integration_straight.py']
r=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
pathlib.Path(base+'/validation.log').write_text(r.stdout)
for line in r.stdout.splitlines():
 if not line.startswith('[INFO]'): print(line)
raise SystemExit(r.returncode)
