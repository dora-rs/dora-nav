"""Pin the offline cross-repository test inputs. Hashes are provenance, not trust."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid
ROOT=Path(__file__).resolve().parents[2]

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def environment():
    keys=['DORA_SDK_ROOT','DORA_SDK_PYTHON','DORA_HUNTER_ROOT','DORA_HUNTER_PYTHON','DORA_EXEC_V2_ARTIFACT','DORA_EXEC_V2_MANIFEST']
    values={k:Path(os.environ[k]).resolve() for k in keys}
    for key in keys[:4]:
        if not values[key].exists():raise ValueError('missing '+key)
    return values

def git(root,*args):return subprocess.check_output(['git','-C',str(root),*args],text=True).strip()
def create():
    env=environment();sys.path[:0]=[str(ROOT/'tools/profile'),str(ROOT/'tests/execution_v2')]
    from profile_fixture import fixture
    from profile_lib.render_configs import render_execution_configs
    p,r,d,m=fixture(env['DORA_HUNTER_ROOT']);overlay=render_execution_configs(p,robot=r,drivers=d,modules=m)
    folder=env['DORA_EXEC_V2_ARTIFACT'];folder.mkdir(parents=True,exist_ok=True)
    fixture_file=folder/'rendered-overlay.json';fixture_file.write_text(json.dumps(overlay,sort_keys=True,separators=(',',':')))
    files=[fixture_file,ROOT/'contracts/test_vectors/execution_v2.json',ROOT/'contracts/execution_v2.schema.json',ROOT/'build-execution-v2/gate_probe',ROOT/'tests/execution_v2/composed.py',ROOT/'tests/execution_v2/profile_fixture.py',env['DORA_HUNTER_ROOT']/'tests/execution_v2_peer.py',env['DORA_SDK_ROOT']/'services/robot-gateway/integration/execution_v2/test_pipeline.py']
    repos={name:dict(root=str(root),head=git(root,'rev-parse','HEAD'),dirty=git(root,'status','--porcelain'),diff_sha256=hashlib.sha256(git(root,'diff','HEAD').encode()).hexdigest()) for name,root in [('nav',ROOT),('sdk',env['DORA_SDK_ROOT']),('hunter',env['DORA_HUNTER_ROOT'])]}
    manifest=dict(schema='offline-execution-v2/1',run_uuid=str(uuid.uuid4()),hardware_used=False,dora_runtime_started=False,clock='virtual local boot-monotonic; synthetic sensor observations; actual production authority state machines',repos=repos,files={str(path):sha(path) for path in files},environment={k:str(v) for k,v in env.items()})
    env['DORA_EXEC_V2_MANIFEST'].write_text(json.dumps(manifest,indent=2)+'\n')
    return manifest

def validate():
    env=environment();manifest=json.loads(env['DORA_EXEC_V2_MANIFEST'].read_text())
    if manifest['schema']!='offline-execution-v2/1' or manifest['hardware_used'] is not False or manifest['dora_runtime_started'] is not False:raise ValueError('offline manifest')
    uuid.UUID(manifest['run_uuid'])
    if manifest['environment']!={k:str(v) for k,v in env.items()}:raise ValueError('manifest environment mismatch')
    for path,digest in manifest['files'].items():
        if sha(path)!=digest:raise ValueError('artifact hash mismatch: '+path)
    return manifest
if __name__=='__main__':
    if sys.argv[1:] == ['--create']:create()
    elif sys.argv[1:] != ['--check']:raise SystemExit('use --create or --check')
    m=validate();print('offline execution manifest verified:',m['run_uuid'])
