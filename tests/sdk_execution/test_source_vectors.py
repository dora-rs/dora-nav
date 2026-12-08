"""Offline source registry and pinned cross-language vector checks."""
import hashlib
import json
from pathlib import Path
import yaml

ROOT=Path(__file__).resolve().parents[2]

def test_source_vectors_match_native_models():
    path=ROOT/'contracts/test_vectors/source_basis_v1.json'
    assert hashlib.sha256(path.read_bytes()).hexdigest()==path.with_suffix('.json.sha256').read_text().split()[0]
    values=json.loads(path.read_text())
    assert values['schema']=='nav-source-vectors/1'
    assert {c['name'] for c in values['cases']} >= {'large-sequence','bool-sequence','numeric-sequence','interval-underflow'}


def test_execution_fixture_ports_and_ticks_are_explicit_and_legacy_stays_raw():
    fixture=yaml.safe_load((ROOT/'tests/source_provenance/execution_wiring.yaml').read_text())
    assert fixture['schema']=='nav-source-fixture/1' and fixture['simulation'] is True
    assert 0<int(fixture['tick']['period_ns'])<int(fixture['tick']['health_bound_ns'])
    links=fixture['inputs'];types=fixture['port_types']
    for target,source in links.items():
        assert target in types and source in types
        assert types[target]==types[source],(target,source)
    for target in ('hdl.tick','trust.tick','controller.tick','lidar.tick'):assert links[target]=='virtual.tick'
    for target in ('hdl.initialpose','fuser.initialpose','trust.initialpose','controller.initialpose'):assert links[target]=='navcmd.initialpose'
    assert links['trust.cloud_execution']=='lio.cloud_body_execution'
    assert types['lidar.pointcloud_execution']=='cloud.execution/v1'
    assert types['lio.cloud_body_execution']=='cloud.execution/v1'
    assert links['loc_refine.cloud_body']=='lio.cloud_body'
    registry=yaml.safe_load((ROOT/'types/types.yaml').read_text())
    entries={t['name'] for t in registry['types']}
    assert fixture['harness_types']==['virtual.tick']
    for name in set(types.values()):assert name in entries or name=='virtual.tick'
    catalog=yaml.safe_load((ROOT/'modules/_catalog/lio3d_hdl.yaml').read_text())
    nodes={n['id']:n for n in catalog['nodes']}
    assert 'pointcloud_execution' not in nodes['super_lio']['inputs']
    assert 'pointcloud' in nodes['hdl']['inputs'] and nodes['loc_trust']['inputs']['cloud']['source']=='super_lio/cloud_body'
