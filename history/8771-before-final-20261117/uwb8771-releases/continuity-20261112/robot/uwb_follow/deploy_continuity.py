"""Deploy the staged 8771 release on the dog without changing runtime permissions."""
import hashlib
import json
import shutil
import subprocess
import urllib.request
from pathlib import Path

release = Path('/home/cat/uwb8771-releases/continuity-20261112')
source = release/'robot/uwb_follow'
backup = Path('/home/cat/uwb8771-releases/before-continuity-20261112')
manifest = json.loads((backup/'manifest.json').read_text())
base = Path(manifest['base'])
old_image = subprocess.check_output(['docker', 'inspect', 'm20-uwb-humble', '--format', '{{.Image}}'], text=True).strip()
if old_image != manifest['image_id']:
    raise RuntimeError('Running release differs from reviewed backup')
state = json.load(urllib.request.urlopen('http://127.0.0.1:8771/api/status', timeout=4))
if not state.get('fresh') or state['status']['test']['active']:
    raise RuntimeError('Require fresh inactive follower before deployment')

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None

preserved = ['auto_follow.json', 'execution.json', 'config.json', 'auto_state/stop.json', 'dds_udp.xml']
before = {name: digest(base/name) for name in preserved}
files = ['m20_follow/tracking_continuity.py', 'm20_follow/ros_node.py',
         'm20_follow/straight_test.py', 'm20_follow/side_search.py', 'm20_follow/front_rear.py',
         'm20_follow/web.py', 'm20_follow/web.html', 'compose.ros.yaml', 'Dockerfile.continuity',
         'tests/test_tracking_continuity.py', 'tests/test_tracking_tick.py',
         'CONTINUITY_DEPLOYMENT.md', 'rollback_continuity.py']
for name in files:
    target = base/name
    temporary = target.with_name(target.name+'.continuity.tmp')
    shutil.copyfile(source/name, temporary)
    temporary.replace(target)

subprocess.run(['docker', 'compose', '-f', 'compose.ros.yaml', 'config', '--quiet'], cwd=base, check=True)
subprocess.run(['docker', 'compose', '-f', 'compose.ros.yaml', 'up', '-d', '--no-build'], cwd=base, check=True)
after = {name: digest(base/name) for name in preserved}
if before != after:
    raise RuntimeError('Runtime permission/config changed during deploy; inspect immediately')
image_id = subprocess.check_output(['docker', 'image', 'inspect', 'm20-uwb-humble:continuity-20261112', '--format', '{{.Id}}'], text=True).strip()
(release/'deployed.json').write_text(json.dumps({'image_id': image_id, 'base': str(base),
    'previous_image_id': old_image, 'files': {name: digest(base/name) for name in files},
    'preserved': after, 'before_auto_state': state['status']['auto_follow']}, indent=2))
print('DEPLOYED', image_id, 'runtime configuration and stop permission preserved')
