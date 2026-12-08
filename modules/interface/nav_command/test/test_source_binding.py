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


# Orin P4A shakedown 2: tick() re-broadcast the unanswered startup stage on every 20 ms
# tick and every peer answers every copy, so a lagging navcmd received ~1100 replies
# in its first ~3 s, discarded hundreds and lost a loc_trust status. User decision
# (2026-12-04): fix the flood. Stage changes still go out at once; an unanswered
# stage is retransmitted only every RETRANSMIT_NS.
MS=1_000_000


def long_manifest():
    m=manifest();m['timeout_ns']=str(10_000*MS);return m


def kinds(out):return [o['payload']['kind'] for o in out]


def test_unanswered_startup_stage_is_retransmitted_at_the_interval_not_every_tick():
    r=SourceRegistry(long_manifest(),'graph','boot')
    assert SourceRegistry.RETRANSMIT_NS==100*MS
    assert kinds(r.tick(0))==['challenge']
    assert all(r.tick(t*MS)==[] for t in range(20,100,20))
    assert kinds(r.tick(100*MS))==['challenge']
    sent=sum(len(r.tick(t*MS)) for t in range(120,1100,20))
    assert sent==9  # at 200, 300, ... 1000 ms: one per interval, never per tick


def test_stage_change_is_sent_at_once_and_restarts_the_interval():
    r=SourceRegistry(long_manifest(),'graph','boot');r.tick(0)
    r.on_reply('reply_lio',hello(r,'lio','lio-instance'),10*MS)
    assert kinds(r.on_reply('reply_gate',hello(r,'gate','gate-instance'),90*MS))==['install']
    assert r.tick(100*MS)==[] and r.tick(180*MS)==[]
    assert kinds(r.tick(190*MS))==['install']
    r.on_reply('reply_lio',installed(r,'lio','lio-instance'),200*MS)
    assert kinds(r.on_reply('reply_gate',installed(r,'gate','gate-instance'),210*MS))==['activate']
    assert r.tick(300*MS)==[] and kinds(r.tick(310*MS))==['activate']
    for n in ['lio','gate']:r.on_reply('reply_'+n,installed(r,n,n+'-instance','activated'),320*MS)
    assert r.description()['source_ready'] and r.tick(500*MS)==[]


def test_a_reply_does_not_swallow_a_due_retransmission():
    r=SourceRegistry(long_manifest(),'graph','boot');r.tick(0)
    assert r.on_reply('reply_lio',hello(r,'lio','lio-instance'),150*MS)==[]
    assert kinds(r.tick(160*MS))==['challenge']


def test_startup_timeout_still_aborts_on_the_next_tick():
    r=SourceRegistry(manifest(),'graph','boot');r.tick(0)
    assert kinds(r.tick(100))==['abort'] and r.description()['reason']=='startup_timeout'


# Orin P4A shakedown 8 drop_ack: peers answer every copy of a startup stage, and on_reply
# re-broadcast install for every duplicate hello and activate for every duplicate
# installed, every 5-15 ms (750 replies in 1.6 s). navcmd fell behind and silently lost a
# loc_trust status. User decision: broadcast only on the first transition; a duplicate
# sends nothing, and an unanswered stage is still retransmitted by tick every 100 ms.
def test_duplicate_hello_after_the_roster_is_complete_sends_nothing():
    r=SourceRegistry(long_manifest(),'graph','boot');r.tick(0)
    r.on_reply('reply_lio',hello(r,'lio','lio-instance'),1*MS)
    assert kinds(r.on_reply('reply_gate',hello(r,'gate','gate-instance'),2*MS))==['install']
    assert r.on_reply('reply_lio',hello(r,'lio','lio-instance'),3*MS)==[]
    assert r.on_reply('reply_gate',hello(r,'gate','gate-instance'),4*MS)==[]
    assert kinds(r.tick(102*MS))==['install']  # still unanswered: the interval retransmit


def test_duplicate_installed_after_all_installed_sends_nothing():
    r=SourceRegistry(long_manifest(),'graph','boot');prepare(r)
    assert r.on_reply('reply_lio',installed(r,'lio','lio-instance'),2*MS)==[]
    assert r.on_reply('reply_lio',installed(r,'lio','lio-instance'),3*MS)==[]  # before completion too
    assert kinds(r.on_reply('reply_gate',installed(r,'gate','gate-instance'),4*MS))==['activate']
    assert r.on_reply('reply_gate',installed(r,'gate','gate-instance'),5*MS)==[]
    assert r.on_reply('reply_lio',installed(r,'lio','lio-instance'),6*MS)==[]
    assert kinds(r.tick(104*MS))==['activate']


def test_duplicates_after_ready_send_nothing_and_keep_ready():
    r=SourceRegistry(long_manifest(),'graph','boot');prepare(r)
    for n in ['lio','gate']:r.on_reply('reply_'+n,installed(r,n,n+'-instance'),2*MS)
    for n in ['lio','gate']:r.on_reply('reply_'+n,installed(r,n,n+'-instance','activated'),3*MS)
    assert r.description()['source_ready']
    for i,n in enumerate(['lio','gate']):
        assert r.on_reply('reply_'+n,hello(r,n,n+'-instance'),(4+3*i)*MS)==[]
        assert r.on_reply('reply_'+n,installed(r,n,n+'-instance'),(5+3*i)*MS)==[]
        assert r.on_reply('reply_'+n,installed(r,n,n+'-instance','activated'),(6+3*i)*MS)==[]
    assert r.description()['source_ready'] and r.tick(200*MS)==[]


def test_every_copy_answered_startup_sends_one_broadcast_per_transition():
    r=SourceRegistry(long_manifest(),'graph','boot');sent=[]
    for t in (0,100,200):sent+=kinds(r.tick(t*MS))  # three challenge copies, all answered late
    for copy in range(3):
        for n in ['lio','gate']:sent+=kinds(r.on_reply('reply_'+n,hello(r,n,n+'-instance'),(210+copy)*MS))
    for copy in range(3):
        for n in ['lio','gate']:sent+=kinds(r.on_reply('reply_'+n,installed(r,n,n+'-instance'),(220+copy)*MS))
    for copy in range(3):
        for n in ['lio','gate']:sent+=kinds(r.on_reply('reply_'+n,installed(r,n,n+'-instance','activated'),(230+copy)*MS))
    assert r.description()['source_ready'] and sent==['challenge']*3+['install','activate']
