import copy
import hashlib
import json
import pytest
from source_binding import SourceRegistry, manifest_hash


def manifest():
    nodes = {name: dict(reply_port='reply_'+name, source_ids=[name], frame='map', config_revision='c1', config_sha256='a'*64) for name in ['navcmd','lio','gate']}
    nodes['lio']['source_ids'].append('lio.prediction')
    return dict(v=1, simulated=True, timeout_ns='100', nodes=nodes, edges=[])


def hello(reg, node, instance, kind='hello'):
    x = {k:v for k,v in reg.challenge.items() if k not in ['kind','deadline_ns']}
    return dict(x,kind=kind,node_id=node,source_instance=instance)


def installed(reg,node,instance,kind='installed'):
    x=hello(reg,node,instance,kind)
    x['roster_sha256']=reg.description()['roster_sha256']
    return x


def prepare(reg):
    reg.tick(0)
    for n in ['lio','gate']:reg.on_reply('reply_'+n,hello(reg,n,n+'-instance'),1)
    assert not reg.description()['source_ready']


def test_partial_install_never_ready_and_retry():
    r=SourceRegistry(manifest(),'graph','boot');prepare(r)
    first=r.on_reply('reply_lio',installed(r,'lio','lio-instance'),2)
    assert not r.description()['source_ready']
    out=r.on_reply('reply_gate',installed(r,'gate','gate-instance'),3)
    assert out and all(o['payload']['kind']=='activate' for o in out)
    assert not r.description()['source_ready']
    for n in ['lio','gate']:r.on_reply('reply_'+n,installed(r,n,n+'-instance','activated'),4)
    assert r.description()['source_ready']
    r.on_reply('reply_lio',hello(r,'lio','lio-instance'),5)
    assert r.description()['source_ready']
    assert r.description()['roster']['lio.prediction']=='lio-instance'


def test_restart_requires_whole_graph():
    r=SourceRegistry(manifest(),'graph','boot');prepare(r)
    r.on_reply('reply_lio',hello(r,'lio','new-instance'),2)
    assert r.description()['restart_required']
    assert not r.description()['source_ready']
    r.on_reply('reply_lio',hello(r,'lio','lio-instance'),3)
    assert r.description()['restart_required']


def test_alias_wrong_port_and_timeout():
    r=SourceRegistry(manifest(),'graph','boot');r.tick(0)
    r.on_reply('reply_gate',hello(r,'lio','lio-instance'),1)
    assert r.description()['restart_required']
    r=SourceRegistry(manifest(),'graph','boot');r.tick(0);r.tick(100)
    assert r.description()['restart_required']
    m=manifest();m['nodes']['gate']['source_ids']=['lio']
    with pytest.raises(ValueError):SourceRegistry(m,'graph','boot')


def test_manifest_hash_is_stable():
    m=manifest()
    assert manifest_hash(m)==hashlib.sha256(json.dumps(m,sort_keys=True,separators=(',',':')).encode()).hexdigest()

def test_distinct_nodes_cannot_claim_one_process_instance():
    r=SourceRegistry(manifest(),'graph','boot');r.tick(0)
    r.on_reply('reply_lio',hello(r,'lio','same-instance'),1)
    r.on_reply('reply_gate',hello(r,'gate','same-instance'),2)
    assert r.description()['restart_required']

def test_local_template_matches_descriptor_not_only_digest():
    from source_binding import validate_local_template
    cfg=dict(source_id='navcmd',frame='odom',config_revision='c1',simulated=True,policy=dict(bindings={}))
    m=manifest();m['nodes']['navcmd']['config_sha256']=manifest_hash(cfg)
    with pytest.raises(ValueError):validate_local_template(m,'navcmd',cfg)
    cfg['frame']='map';m['nodes']['navcmd']['config_sha256']=manifest_hash(cfg)
    validate_local_template(m,'navcmd',cfg)
    cfg['policy']['bindings']={'lio':'pinned-instance'};m['nodes']['navcmd']['config_sha256']=manifest_hash(cfg)
    with pytest.raises(ValueError):validate_local_template(m,'navcmd',cfg)
