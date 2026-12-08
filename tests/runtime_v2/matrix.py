"""Fixed runtime batch. Failed isolation/cleanup stops the batch, never the shared host."""
from dataclasses import asdict
import json
from pathlib import Path
from . import isolation as iso
from .cases import matrix_cases,summarize_batch,batch_fingerprint,faults_for
from .graph import prepare_graph,qualify_routes
from .run import RuntimeCase


def source_hashes(paths,profile='p4a'):
    faults_for(profile)
    n,s,h=(Path(paths[k]) for k in ('nav_root','sdk_root','hunter_root'))
    roots=[n/'tests/runtime_v2',n/'tests/execution_v2',n/'modules/interface/nav_command',n/'tools/profile',n/'modules/_catalog',n/'contracts',n/'types',n/'robots',n/'sites/sim_box_3p2x4p6',h/'robots',h/'agilex_hunter_node',h/'tests/runtime_v2',s/'services/robot-gateway/robot_gateway',s/'services/robot-gateway/integration/runtime_v2',s/'packages/open-robot-sdk/open_robot_sdk']
    roots.extend(p for p in (n/'modules').rglob('config') if p.is_dir())
    if profile=='p4b':
        # The Hunter site graph_p4b reads; its map files are pinned by content hash in the p4b fixture.
        from .graph_p4b import SITE
        roots.append(h/Path(SITE).parent)
    suffixes={'.py','.json','.yaml','.yml','.so','.pgm','.png'}
    out={str(p):iso.sha256(p) for root in roots for p in sorted(root.rglob('*')) if p.is_file() and p.suffix in suffixes}
    if profile=='p4b':
        # Test-only C++ (ray caster, route probe); their built binaries are in the graph fingerprint.
        out.update({str(p):iso.sha256(p) for p in sorted((n/'tests/runtime_v2').glob('*.cpp'))})
    return out


def finalize_batch(writer,report):
    path=writer.finalize(report)
    saved=json.loads(path.read_text())
    return 0 if saved['complete'] and saved['results']['passed'] else 1



def matrix_profile(paths,profile='p4a'):
    """The fixture, graph preparation and fixed case list of one matrix profile (P4A 98, P4B 119 attempts)."""
    from .graph_p4b import prepare_graph_p4b
    cases=matrix_cases(profile);fixture=Path(paths['nav_root'])/'tests/runtime_v2/fixtures'/(profile+'-v1.json')
    return dict(profile=profile,fixture=fixture,fixture_sha256=iso.sha256(fixture),prepare=prepare_graph_p4b if profile=='p4b' else prepare_graph,cases=cases)


def execute_matrix(paths,config,output,writer,profile='p4a'):
    output=Path(output);check=iso.preflight(paths,config,iso.inspect_host())
    writer.record(dict(kind='preflight',result=asdict(check),profile=profile))
    if not check.allowed:
        writer.finalize(dict(passed=False,dora_runtime_started=False,reasons=check.reasons,profile=profile));return 2
    m=matrix_profile(paths,profile)
    frozen_sources=source_hashes(paths,profile);results=[];fingerprint=None;started=False
    for item in m['cases']:
        if source_hashes(paths,profile)!=frozen_sources:
            writer.record(dict(kind='batch_aborted',reason='source changed after freeze'));break
        run_id=item['attempt_id'];scenario=dict(run_id=run_id,case=item['route'],ports=config['ports'],token=__import__('secrets').token_hex(24))
        prepared=m['prepare'](output/run_id,paths,scenario)
        if source_hashes(paths,profile)!=frozen_sources or prepared.manifest['fixture_sha256']!=m['fixture_sha256'] or iso.sha256(m['fixture'])!=m['fixture_sha256']:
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
        if source_hashes(paths,profile)!=frozen_sources:row.update(passed=False,complete=False)
        results.append(row);writer.record(dict(kind='attempt',result=row,graph=prepared.manifest))
        if not result.cleanup_complete or not row['complete'] or writer.errors:break
    report=summarize_batch(results,profile)
    return finalize_batch(writer,dict(report,profile=profile,dora_runtime_started=started,hardware_used=False,fingerprint=fingerprint,source_sha256=frozen_sources))
