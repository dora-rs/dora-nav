"""Fixed runtime batch. Failed isolation/cleanup stops the batch, never the shared host."""
from dataclasses import asdict
import json
from pathlib import Path
from . import isolation as iso
from .cases import matrix_cases,summarize_batch,batch_fingerprint
from .graph import prepare_graph,qualify_routes
from .run import RuntimeCase


def source_hashes(paths):
    n,s,h=(Path(paths[k]) for k in ('nav_root','sdk_root','hunter_root'))
    roots=[n/'tests/runtime_v2',n/'tests/execution_v2',n/'modules/interface/nav_command',n/'tools/profile',n/'modules/_catalog',n/'contracts',n/'types',n/'robots',n/'sites/sim_box_3p2x4p6',h/'robots',h/'agilex_hunter_node',h/'tests/runtime_v2',s/'services/robot-gateway/robot_gateway',s/'services/robot-gateway/integration/runtime_v2',s/'packages/open-robot-sdk/open_robot_sdk']
    roots.extend(p for p in (n/'modules').rglob('config') if p.is_dir())
    suffixes={'.py','.json','.yaml','.yml','.so','.pgm','.png'}
    return {str(p):iso.sha256(p) for root in roots for p in sorted(root.rglob('*')) if p.is_file() and p.suffix in suffixes}


def finalize_batch(writer,report):
    path=writer.finalize(report)
    saved=json.loads(path.read_text())
    return 0 if saved['complete'] and saved['results']['passed'] else 1



def execute_matrix(paths,config,output,writer):
    output=Path(output);check=iso.preflight(paths,config,iso.inspect_host())
    writer.record(dict(kind='preflight',result=asdict(check)))
    if not check.allowed:
        writer.finalize(dict(passed=False,dora_runtime_started=False,reasons=check.reasons));return 2
    fixture=json.loads((Path(paths['nav_root'])/'tests/runtime_v2/fixtures/p4a-v1.json').read_text())
    frozen_sources=source_hashes(paths);results=[];fingerprint=None;started=False
    for item in matrix_cases():
        if source_hashes(paths)!=frozen_sources:
            writer.record(dict(kind='batch_aborted',reason='source changed after freeze'));break
        run_id=item['attempt_id'];scenario=dict(run_id=run_id,case=item['route'],ports=config['ports'],token=__import__('secrets').token_hex(24))
        prepared=prepare_graph(output/run_id,paths,scenario)
        if source_hashes(paths)!=frozen_sources or prepared.manifest['fixture_sha256']!=iso.sha256(Path(paths['nav_root'])/'tests/runtime_v2/fixtures/p4a-v1.json'):
            writer.record(dict(kind='batch_aborted',reason='render inputs changed during preparation'));break
        current=batch_fingerprint(prepared.config,dict(prepared.manifest['binaries'],**frozen_sources))
        if fingerprint is None:
            fingerprint=current
            qualification=qualify_routes(prepared);writer.record(dict(kind='offline_route_qualification',report=qualification))
            if not all(r['succeeded'] for r in qualification['routes'].values()):break
        if current!=fingerprint:
            writer.record(dict(kind='batch_aborted',reason='binary/fixture changed after freeze'));break
        prepared.frozen_sources=frozen_sources
        owner=iso.OwnedRun(prepared.yaml.parent/'processes',paths,dict(config,run_id=run_id,token=scenario['token']))
        result=RuntimeCase().run(item['case'],prepared,owner);started=started or result.dora_runtime_started
        manifest=json.loads((prepared.yaml.parent/'case-evidence/manifest.json').read_text())
        row=dict(item,**asdict(result),case=item['case'],complete=manifest['complete'],skipped=False,fingerprint=current)
        if source_hashes(paths)!=frozen_sources:row.update(passed=False,complete=False)
        results.append(row);writer.record(dict(kind='attempt',result=row,graph=prepared.manifest))
        if not result.cleanup_complete or not row['complete'] or writer.errors:break
    report=summarize_batch(results)
    return finalize_batch(writer,dict(report,dora_runtime_started=started,hardware_used=False,fingerprint=fingerprint,source_sha256=frozen_sources))
