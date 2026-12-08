"""Finalize native fixture through real navcmd journal, then pin this run."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'modules/interface/nav_command'))
from execution_journal import ExecutionJournal

artifact=root/'build-source-provenance/artifacts/sensor_to_state.json'
started=int(os.environ['DORA_NAV_SOURCE_STARTED_NS']);run_id=os.environ['DORA_NAV_SOURCE_RUN_ID']
assert run_id and artifact.stat().st_mtime_ns>=started,'native artifact is not from this run'
data=json.loads(artifact.read_text())
for case in data['cases']:
    state=case['read_state'];gate=state['gate']
    journal=ExecutionJournal(robot_id=gate['robot_id'],resource=gate['resource'],boot_id=gate['boot_id'],backend_instance=gate['backend_instance'],max_goals=4,source_protocol='nav-source/1',source_bindings=case['profile']['source_validation']['policy']['pose']['bindings'] | case['profile']['source_validation']['policy']['localization']['bindings'])
    journal.observe_gate(gate);journal.reset_ref=state['reset_ref']
    for name,source in state['sources'].items():journal.observe_source(name,source['value'],received_at_ns=int(source['received_at_ns']))
    journal.dispatch(case['goal'],now_ns=int(case['now_ns']))
    journal.on_status(case['goal_status'])
    # Invalid inputs are withdrawn by the journal, retained here only as native test evidence.
    case["native_read_state"]=state
    for part,entry in journal.read_state()["sources"].items():assert entry==state["sources"][part]
    case['read_state']=journal.read_state()
    case['lookup']=journal.source_lookup(case['goal']['id'])
artifact.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
vectors=root/'contracts/test_vectors/source_basis_v1.json'
sdk=Path(os.environ['DORA_SDK_ROOT']).resolve()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def head(p):return subprocess.check_output(['git','-C',str(p),'rev-parse','HEAD'],text=True).strip()
manifest=dict(schema='nav-source-manifest/1',run_id=run_id,started_at_ns=started,artifact_sha256=sha(artifact),vectors_sha256=sha(vectors),nav_head=head(root),sdk_head=head(sdk))
(artifact.parent/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
print('Native source artifact and navcmd journal finalized:',artifact)
