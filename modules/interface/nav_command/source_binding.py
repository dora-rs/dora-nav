"""Startup-only source registry. No first-data learning, motion or hardware I/O."""
import copy
import hashlib
import json
import uuid
from execution_wire import parse_message, uint64


def manifest_hash(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),ensure_ascii=False,allow_nan=False).encode()).hexdigest()


def validate_manifest(m):
    if set(m)!={'v','simulated','timeout_ns','nodes','edges'} or type(m['v']) is not int or m['v']!=1 or type(m['simulated']) is not bool or not uint64(m['timeout_ns']):raise ValueError('manifest')
    if type(m['nodes']) is not dict or not 0<len(m['nodes'])<=128 or type(m['edges']) is not list:raise ValueError('nodes/edges')
    ports=set();sources=set()
    from execution_wire import _validate
    for node,n in m['nodes'].items():
        _validate({'type':'id'},node)
        if set(n)!={'reply_port','source_ids','frame','config_revision','config_sha256'}:raise ValueError('node fields')
        for key in ['reply_port','frame','config_revision']:_validate({'type':'id'},n[key])
        _validate({'type':'sha256'},n['config_sha256'])
        if n['reply_port'] in ports or type(n['source_ids']) is not list or not n['source_ids']:raise ValueError('duplicate port/missing sources')
        ports.add(n['reply_port'])
        for source in n['source_ids']:
            _validate({'type':'id'},source)
            if source in sources:raise ValueError('duplicate source')
            sources.add(source)


def validate_local_template(manifest, node_id, template):
    validate_manifest(manifest)
    node=manifest['nodes'][node_id]
    if (node['config_sha256']!=manifest_hash(template)
        or node['source_ids'][0]!=template['source_id']
        or node['frame']!=template['frame']
        or node['config_revision']!=template['config_revision']
        or type(template['simulated']) is not bool
        or template['simulated'] is not manifest['simulated']):
        raise ValueError('local source template mismatch')
    if 'policy' in template:
        bindings=template['policy']['bindings']
        if type(bindings) is not dict or any(v is not None for v in bindings.values()):
            raise ValueError('startup templates cannot pin instances')


class SourceRegistry:
    # An unanswered startup stage is retransmitted at this interval, not on every tick:
    # every peer answers every copy (Orin P4A shakedown 2: ~1100 replies in 3 s).
    RETRANSMIT_NS=100_000_000

    def __init__(self,manifest,graph_id,boot_id):
        validate_manifest(manifest)
        self.manifest=copy.deepcopy(manifest)
        self.graph_id,self.boot_id=graph_id,boot_id
        self.base=dict(protocol='source.binding/v1',graph_id=graph_id,boot_id=boot_id,manifest_sha256=manifest_hash(manifest),challenge_id=str(uuid.uuid4()))
        self.peers={n:v for n,v in manifest['nodes'].items() if n!='navcmd'}
        if 'navcmd' not in manifest['nodes']:raise ValueError('navcmd descriptor required')
        self.hello={'navcmd':graph_id};self.installed=set();self.activated=set()
        self.roster={};self.failed=False;self.ready=False;self.reason='starting';self.deadline=None;self.now=None
        self.sent=None  # (stage, sent_at_ns) of the last startup broadcast

    @property
    def challenge(self):
        if self.deadline is None:raise ValueError('registry not started')
        return dict(self.base,kind='challenge',deadline_ns=str(self.deadline))

    def _broadcast(self,kind):
        if kind in ('challenge','install','activate'):self.sent=(kind,self.now)
        msg=self.challenge if kind=='challenge' else dict(self.base,kind=kind)
        if kind in ('install','activate'):msg['roster_sha256']=manifest_hash(self.roster)
        if kind=='install':msg['roster']=copy.deepcopy(self.roster)
        if kind=='abort':msg['reason']=self.reason
        return [dict(port='source_control',payload=msg)]

    def abort(self,reason):
        self.failed=True;self.ready=False;self.reason=reason
        return self._broadcast('abort')

    def _advance(self,now_ns):
        if type(now_ns) is not int or now_ns<0 or now_ns>=2**64:raise ValueError('clock')
        if self.now is not None and now_ns<self.now:return self.abort('clock_rollback')
        self.now=now_ns
        if self.deadline is None:
            self.deadline=now_ns+uint64(self.manifest['timeout_ns'])
            if self.deadline>=2**64:return self.abort('deadline_overflow')
        if self.failed:return []
        if not self.ready and now_ns>=self.deadline:return self.abort('startup_timeout')
        return []

    def tick(self,now_ns):
        out=self._advance(now_ns)
        if out or self.failed or self.ready:return out
        stage='activate' if len(self.installed)==len(self.peers) else 'install' if self.roster else 'challenge'
        if self.sent is not None and self.sent[0]==stage and now_ns-self.sent[1]<self.RETRANSMIT_NS:return []
        return self._broadcast(stage)

    def on_reply(self,input_port,msg,now_ns):
        self._advance(now_ns)
        if self.failed:return []
        try:
            value=parse_message('SourceBinding',json.dumps(msg).encode()).value
            if any(value.get(k)!=v for k,v in self.base.items()):raise ValueError('challenge_scope')
            node=value['node_id']
            if node not in self.peers or self.peers[node]['reply_port']!=input_port:raise ValueError('wrong_reply_port')
            inst=value['source_instance'];kind=value['kind']
            if node in self.hello and self.hello[node]!=inst:raise ValueError('restart_required')
            if kind=='hello':
                if any(n!=node and old==inst for n,old in self.hello.items()):raise ValueError('duplicate_process_instance')
                self.hello[node]=inst
                if len(self.hello)==len(self.manifest['nodes']):
                    new={s:self.hello[n] for n,d in self.manifest['nodes'].items() for s in d['source_ids']}
                    if self.roster and self.roster!=new:raise ValueError('roster_changed')
                    # Peers answer every copy of a stage. Only the hello that completes the
                    # roster sends install; duplicates send nothing and an unanswered stage
                    # is retransmitted by tick (Orin P4A shakedown 8 startup flood).
                    first=not self.roster;self.roster=new
                    return self._broadcast('install') if first else []
                return []
            if node not in self.hello or not self.roster or value.get('roster_sha256')!=manifest_hash(self.roster):raise ValueError('roster_not_installed')
            if kind=='installed':
                first=node not in self.installed;self.installed.add(node)
                return self._broadcast('activate') if first and len(self.installed)==len(self.peers) else []
            if kind=='activated' and len(self.installed)==len(self.peers):
                self.activated.add(node)
                self.ready=len(self.activated)==len(self.peers)
                if self.ready:self.reason='ready'
                return []
            raise ValueError('unexpected_reply')
        except (KeyError,ValueError,TypeError):return self.abort('source_binding_conflict')

    def description(self):
        return dict(source_ready=self.ready,restart_required=self.failed,reason=self.reason,graph_id=self.graph_id,boot_id=self.boot_id,manifest_sha256=self.base['manifest_sha256'],roster=copy.deepcopy(self.roster),roster_sha256=manifest_hash(self.roster))
