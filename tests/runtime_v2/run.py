"""Opt-in orchestration. Offline tests never enter the process/socket boundary."""
from dataclasses import asdict,dataclass,field
import json
import os
from pathlib import Path
import selectors
import socket
import subprocess
import time
import uuid
from . import isolation as iso
from .artifacts import ArtifactWriter


@dataclass
class CaseResult:
    name:str
    passed:bool=False
    cleanup_complete:bool=False
    errors:list=field(default_factory=list)
    observations:list=field(default_factory=list)
    dora_runtime_started:bool=False


def read_challenge(trace_root,run_id,manifest_sha):
    """Read the graph's independent source handshake, not the UDP reply under test."""
    for path in sorted(Path(trace_root).glob('*/events.jsonl')):
        with path.open() as stream:
            for line in stream:
                try:event=json.loads(line);binding=event.get('binding',{})
                except ValueError:continue  # concurrent last line may be partial
                if binding.get('kind')!='install':continue
                if binding.get('manifest_sha256')!=manifest_sha:raise iso.PreconditionFailed('owned source manifest mismatch')
                if binding.get('graph_id'):return dict(run_id=run_id,graph_id=binding['graph_id'],manifest_sha256=manifest_sha,boot_id=binding['boot_id'],roster=binding['roster'])
    raise LookupError('source challenge not yet recorded')


def stop_request_id(namespace_id,label):
    """The gateway store accepts only namespace_id:opaque_id stop IDs, and only
    for a namespace issued by the running gateway instance."""
    value=f'{namespace_id}:{label}'
    if (not namespace_id or not label or ':' in label or len(value)>128
            or not all(c.isascii() and (c.isalnum() or c in '_.:-') for c in value)):raise ValueError('stop request id')
    return value


def initialpose_request(description,pose,seq):
    return dict(id=str(uuid.uuid4()),cmd='initialpose',x=pose[0],y=pose[1],yaw=pose[2],request_ref=dict(source_id='navcmd',source_instance=description['roster']['navcmd'],seq=str(seq)))


def write_private(path,value):
    fd=os.open(path,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
    with os.fdopen(fd,'w') as out:json.dump(value,out,allow_nan=False)


class Sidecar:
    """Bounded JSONL IPC, with every spawned identity retained by the graph owner."""
    def __init__(self,owner,name,script,config):
        if not owner.verified:raise iso.PreconditionFailed('graph identity must precede sidecars')
        owner.monitor_host()
        root=Path(owner.paths['sdk_root'])/'services/robot-gateway/integration/runtime_v2'
        script=Path(script)
        if script not in (root/'gateway_peer.py',root/'client_cases.py'):raise iso.PreconditionFailed('unapproved sidecar entrypoint')
        path=owner.directory/(name+'.json');write_private(path,config)
        self.owner=owner;self.buffer=b'';self.sequence=0
        self.log=(owner.directory/(name+'.stderr')).open('xb');owner._logs.append(self.log)
        self.process=subprocess.Popen([str(owner.paths['sdk_python']),str(script),'--config',str(path)],cwd=owner.directory,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,start_new_session=True,bufsize=0)
        self.identity=iso.read_identity(self.process.pid)
        if self.identity is None:raise iso.PreconditionFailed('sidecar exited before identity capture')
        owner.owned[self.identity.pid]=self.identity
        self.selector=selectors.DefaultSelector();self.selector.register(self.process.stdout,selectors.EVENT_READ)
    def receive(self,timeout):
        until=time.monotonic()+timeout
        while time.monotonic()<until:
            if b'\n' in self.buffer:
                raw,self.buffer=self.buffer.split(b'\n',1);return json.loads(raw)
            self.owner.monitor_host()
            if not self.selector.select(min(.2,max(0,until-time.monotonic()))):continue
            raw=os.read(self.process.stdout.fileno(),65536)
            if not raw:raise RuntimeError('sidecar closed IPC')
            self.buffer+=raw
            if len(self.buffer)>1024*1024:raise RuntimeError('sidecar IPC capacity')
        raise TimeoutError('sidecar response deadline')
    def call(self,op,*,timeout=5,**params):
        self.sequence+=1;request=dict(op=op,id=self.sequence,**params)
        self.process.stdin.write((json.dumps(request,allow_nan=False)+'\n').encode())
        response=self.receive(timeout)
        if response.get('id')!=self.sequence:raise RuntimeError('client correlation mismatch')
        return response
    def management(self,op):
        self.process.stdin.write((json.dumps(dict(op=op))+'\n').encode());return self.receive(5)
    def close(self):
        if self.process.poll() is None:
            try:iso.signal_owned(self.identity,__import__('signal').SIGTERM)
            except iso.PreconditionFailed:
                # It exited between poll() and the identity read (the client sidecar returns
                # after its 'close' reply). An unreaped child keeps its PID, so a zombie
                # means it already exited: reap it. A live identity change stays an error.
                # A multi-threaded child's leader shows Z before its last thread exits, and
                # only then can it be reaped (shakedown 7 curve): wait for that, bounded.
                if self.process.poll() is None:
                    if iso.read_identity(self.identity.pid) is not None:raise
                    if not iso.wait_group_exit(self.identity,self.process.poll):self.process.wait(timeout=1)
            else:
                try:self.process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    iso.signal_owned(self.identity,__import__('signal').SIGKILL)
                    try:self.process.wait(timeout=1)
                    except subprocess.TimeoutExpired:
                        iso.wait_after_kill([self.identity]);self.process.wait(timeout=1)
        self.selector.close();self.process.stdin.close();self.process.stdout.close()


def profile_of(prepared):return prepared.manifest.get('profile','p4a')


def localization_ready(events,since=0):
    """P4B startup (design §19.6): the first valid super_lio odom and the first valid HDL pose at pose_fuser (HDL's
    basis is valid only when CORRECTED), then a valid loc_trust status (0) at navcmd no earlier than both. The
    receive times; None until all three are seen."""
    def first(match,after=since):return min((int(e['at_ns']) for e in events if int(e.get('at_ns',-1))>=after and match(e)),default=None)
    odom=first(lambda e:e.get('kind')=='receive' and e.get('node')=='pose_fuser' and e.get('port')=='odom' and e.get('valid') is True)
    hdl=first(lambda e:e.get('kind')=='receive' and e.get('node')=='pose_fuser' and e.get('port')=='map_pose' and e.get('valid') is True)
    if odom is None or hdl is None:return None
    trust=first(lambda e:e.get('kind')=='source_receive' and e.get('node')=='navcmd' and e.get('port')=='trust' and e.get('valid') is True and e.get('trust_status')==0,max(odom,hdl))
    return None if trust is None else dict(odom_valid_ns=odom,hdl_corrected_ns=hdl,trust_valid_ns=trust)


class RuntimeCase:
    def __init__(self):self.sidecars=[];self.writer=None;self.deadline=None
    @staticmethod
    def finish(owner,writer,result,*,evidence_root=None,fixture=None,expected_fault=None,profile='p4a',truth_node='imu'):
        try:result.cleanup_complete=owner.terminate()
        except Exception as error:result.cleanup_complete=False;result.errors.append('cleanup '+type(error).__name__)
        if not result.cleanup_complete:result.errors.append('cleanup incomplete');result.passed=False
        writer.record(dict(kind='cleanup',complete=result.cleanup_complete))
        if evidence_root is not None:
            from .evidence import collect_evidence
            from .cases import DIFFERENTIAL,evaluate_case
            evidence=collect_evidence(evidence_root,fixture,truth_node,stop_availability=profile in DIFFERENTIAL)
            report=evaluate_case(evidence,fixture,expected_fault,route=result.name if expected_fault is None else None,profile=profile)
            result.passed=result.passed and report['passed'];result.errors.extend(report['errors'])
            writer.record(dict(kind='evaluation',report=report))
        writer.finalize(asdict(result));return result
    def observe(self,kind,**value):
        event=dict(kind=kind,**value);event.setdefault('at_ns',time.monotonic_ns())
        if not self.writer.record(event):raise RuntimeError('artifact capacity exceeded')
    def until(self,timeout,action):
        end=min(self.deadline,time.monotonic()+timeout);last=None
        while time.monotonic()<end:
            self.owner.monitor_host()
            try:
                value=action()
                if value is not None:return value
            except (TimeoutError,LookupError) as error:last=error
            time.sleep(.05)
        raise TimeoutError('barrier deadline: '+str(last))
    def await_challenge(self,prepared,owner):
        try:return self.until(20,lambda:read_challenge(prepared.yaml.parent/'trace',owner.config['run_id'],prepared.overlay['manifest_sha256']))
        except TimeoutError:
            # Orin P4A shakedowns 4 and 6: a node stalled inside Dora's native init. Sample
            # the nodes that never became ready before teardown; diagnostic only.
            from . import stall_sample
            stall_sample.sample_startup_stall(owner.owned,prepared.yaml.parent,prepared.yaml.parent)
            raise
    def udp(self,endpoint,operation,params=None):
        rid=str(uuid.uuid4())
        request=(dict(v='nav-exec/2',id=rid,token=self.token,op=operation,params=params or {}) if endpoint=='execution' else params)
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            sock.settimeout(.5);self.owner.send_datagram(sock,json.dumps(request).encode(),endpoint,operation)
            raw,address=sock.recvfrom(1024*1024)
        if address!=('127.0.0.1',self.owner.config['ports'][endpoint]):raise iso.PreconditionFailed('unexpected datagram sender')
        reply=json.loads(raw)
        if reply.get('id')!=request['id']:raise iso.PreconditionFailed('datagram correlation')
        self.observe('datagram',endpoint=endpoint,operation=operation,request=request,reply=reply)
        return reply
    def native(self,op,**params):
        timeout=params.pop('_ipc_timeout',5)
        reply=self.client.call(op,timeout=timeout,**params);self.observe('native',operation=op,params=params,reply=reply)
        return reply
    @staticmethod
    def value(reply):
        if reply.get('ok') is not True:raise RuntimeError('native operation: '+str(reply.get('error')))
        return reply['value']
    def rearm(self):
        def attempt():
            status=self.gateway.management('status');epoch=int(status['resources'][0]['control_epoch'])
            r=self.native('rearm',expected_epoch=epoch)
            if r.get('ok'):return r['value']
            if r.get('error',{}).get('code') not in ('STOP_PENDING','RECOVERY_UNPROVEN'):raise RuntimeError('rearm failed: '+str(r))
        return self.until(10,attempt)
    def verified_state(self):
        def read():
            reply=self.native('read_state')
            return reply['value'] if reply.get('ok') else None
        return self.until(10,read)
    def spawn_gateway(self,label):
        root=Path(self.owner.paths['sdk_root'])/'services/robot-gateway/integration/runtime_v2'
        self.gateway_config['audit_path']=str(self.owner.directory/(label+'-audit'))
        self.gateway=Sidecar(self.owner,label,root/'gateway_peer.py',self.gateway_config);self.sidecars.append(self.gateway)
        status=self.gateway.receive(10)
        if status.get('kind')!='gateway_ready':raise RuntimeError('gateway bootstrap')
        self.observe('gateway_ready',status=status,pid=self.gateway.identity.pid)
        self.client=Sidecar(self.owner,label+'-client',root/'client_cases.py',dict(verified=True,url=status['url'],token=self.gateway_config['client_token'],robot_id=self.prepared.overlay['gateway']['robot_id'],definition_version=self.prepared.config['revision']));self.sidecars.append(self.client)
    def motion(self,goal):
        f=self.prepared.config
        return dict(frame='map',x=goal[0],y=goal[1],yaw=goal[2],mode='static_target',observation=None,limits=dict(linear_speed_m_s=f['controller']['linear_speed_m_s'],angular_speed_rad_s=f['geometry']['max_angular']),budget_ns=f['budgets_ns']['task'],valid_until=None)
    def clean(self,name):
        self.verified_state();self.rearm();session=self.value(self.native('open'))
        first=self.value(self.native('submit',motion=self.motion(self.prepared.config['routes'][name])))
        if first['submission']['kind']!='accepted':raise RuntimeError('clean submission not accepted')
        task=first['submission']['value']['task_id']
        done=self.value(self.native('wait_task',task_id=task,timeout_s=180,_ipc_timeout=min(181,max(.1,self.deadline-time.monotonic()))))
        if done['phase']!='succeeded':raise RuntimeError('route did not arrive: '+str(done.get('error') or done['phase']))
        stopped=self.value(self.native('stopped',task_id=task,timeout_s=10,_ipc_timeout=11))
        self.observe('arrival_and_stop',task=done,stop=stopped)
        # Complete -> stationary -> second actual task in the SAME session/epoch.
        from .faults import wait_motion
        from .evidence import TailEvents
        tail=TailEvents(self.prepared.yaml.parent/'trace/chassis/events.jsonl');tail.poll()
        successor=self.value(self.native('submit',motion=self.motion(self.prepared.config['start'])))
        if successor['submission']['kind']!='accepted':raise RuntimeError('same-epoch successor not accepted')
        successor_handle=successor['submission']['value'];successor_id=successor_handle['task_id']
        successor_task=self.value(self.native('task',task_id=successor_id))
        if successor_task['control_epoch']!=done['control_epoch']:raise RuntimeError('successor advanced epoch')
        wait_motion(self,tail,successor_id)
        self.value(self.native('cancel',task_id=successor_id,request_id='same-epoch-cancel'))
        self.value(self.native('stopped',task_id=successor_id,timeout_s=10,_ipc_timeout=11))
        same_epoch_tasks=[task,successor_id]
        # A restart preserves SQLite and the accepted ID; it does not replay movement.
        self.value(self.native('close'));self.client.close();self.gateway.management('quit');self.gateway.close()
        self.spawn_gateway('gateway-restarted')
        found=self.value(self.native('lookup',request_id=first['request_id']))
        if found['submission']['kind']!='accepted' or found['submission']['value']['task_id']!=task:raise RuntimeError('restart lost durable request')
        self.verified_state();self.rearm();new=self.value(self.native('open'))
        if new['namespace_id']==session['namespace_id']:raise RuntimeError('fresh namespace required')
        second=self.value(self.native('submit',motion=self.motion(self.prepared.config['start'])))
        if second['request_id']['sequence']!=1 or second['submission']['kind']!='accepted':raise RuntimeError('new session sequence/acceptance')
        second_id=second['submission']['value']['task_id']
        self.value(self.native('cancel',task_id=second_id,request_id='p4a-cancel'))
        self.value(self.native('stopped',task_id=second_id,timeout_s=10,_ipc_timeout=11))
        stop=self.value(self.native('stop',request_id=stop_request_id(new['namespace_id'],'p4a-stop')))
        self.value(self.native('stopped',request_id=stop['stop_request_id'],timeout_s=10,_ipc_timeout=11))
        self.value(self.native('release'));self.value(self.native('close'))
        self.observe('lifecycle_verified',route=name,task_id=task,backend_goal_id=done['backend_goal_id'],arrival=True,cancel=True,stop=True,restart_lookup=True,new_namespace_sequence=1,same_epoch_tasks=same_epoch_tasks)
    def start_graph(self,name,prepared,owner,store_path=None):
        from .graph import validate_graph
        from .graph_p4b import validate_graph_p4b
        from .matrix import source_hashes
        p4b=profile_of(prepared)=='p4b'
        if prepared.frozen_sources is None or source_hashes(owner.paths,profile_of(prepared))!=prepared.frozen_sources:raise iso.PreconditionFailed('runtime inputs differ from batch freeze')
        self.prepared,self.owner=prepared,owner;self.token=owner.config['token']
        original_monitor=owner.monitor_host;last_load=[0.]
        def monitor():
            snapshot=original_monitor()
            if time.monotonic()-last_load[0]>=1:
                last_load[0]=time.monotonic();self.observe('host_load',load=snapshot.load)
            return snapshot
        owner.monitor_host=monitor
        owner.config['expected_scope']=dict(robot_id=prepared.overlay['gateway']['robot_id'],resource='base',boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
        (validate_graph_p4b if p4b else validate_graph)(prepared);owner.launch(prepared.yaml,prepared.manifest['yaml_sha256'],extra_env=prepared.manifest.get('launch_env'));self.started=True
        self.observe('runtime_started',yaml_sha256=prepared.manifest['yaml_sha256'])
        challenge=self.await_challenge(prepared,owner)
        def describe():
            reply=self.udp('execution','describe')
            if not reply.get('ok') or reply.get('value',{}).get('binding') is None or not reply['value'].get('ready'):return None
            owner.verify_describe(reply,challenge)
            return reply['value'] if reply['value'].get('ready') else None
        description=self.until(20,describe);self.description=description
        reset=self.udp('operator','initialpose',initialpose_request(description,prepared.config['start'],1))
        if 'reset_ref' not in reset:raise RuntimeError('canonical initialpose failed')
        self.observe('canonical_reset',reset_ref=reset['reset_ref'])
        if p4b:self.observe('localization_ready',**self.wait_localization(prepared))
        snapshot=owner.monitor_host();ids=snapshot.ports.get(owner.config['ports']['execution'],())
        if len(ids)!=1:raise iso.PreconditionFailed('ambiguous owned listener')
        identity=owner.owned[ids[0]]
        self.gateway_config=dict(verified=True,run_id=owner.config['run_id'],nav_root=str(owner.paths['nav_root']),endpoint=dict(host='127.0.0.1',port=owner.config['ports']['execution']),description=description,owned_challenge=challenge,nav_process=dict(pid=identity.pid,start_ticks=identity.start_ticks),profile=prepared.overlay['gateway'],fixture=prepared.config,nav_token=self.token,client_token=str(uuid.uuid4()),websocket_port=owner.config['ports']['websocket'],store_path=store_path or str(owner.directory/'tasks.sqlite'))
        self.gateway_config['drop_submission_reply']=name=='lost_submission_reply'
        self.spawn_gateway('gateway')

    def wait_localization(self,prepared):
        """P4B startup before the first rearm (design §19.6): super_lio odom valid, HDL CORRECTED, loc_trust valid."""
        from .evidence import TailEvents
        root=prepared.yaml.parent;tails=[TailEvents(root/'trace/pose_fuser/receive.jsonl'),TailEvents(root/'trace/navcmd/events.jsonl')];seen=[]
        def ready():
            for tail in tails:seen.extend(e for e in tail.poll() if e.get('port') in ('odom','map_pose','trust'))
            return localization_ready(seen)
        return self.until(prepared.config['budgets_ns']['startup']/1e9,ready)

    def recover_graph(self,request_id,task_id):
        from .matrix import prepare_for
        old=self.owner;store=self.gateway_config['store_path'];root=self.prepared.yaml.parent
        for sidecar in reversed(self.sidecars):sidecar.close()
        self.sidecars=[]
        if not old.terminate():raise iso.PreconditionFailed('failed graph cleanup; no replacement graph')
        self.observe('failed_graph_closed',run_id=old.config['run_id'],old_task=task_id)
        run_id=str(uuid.uuid4());token=str(uuid.uuid4())
        config=dict(old.config,run_id=run_id,token=token)
        remaining=int(self.deadline-time.monotonic())
        if remaining<20:raise TimeoutError('insufficient remaining recovery budget')
        config['graph_seconds']=min(remaining,240)
        from .matrix import source_hashes
        frozen=self.prepared.frozen_sources
        if frozen is None or source_hashes(old.paths,profile_of(self.prepared))!=frozen:raise iso.PreconditionFailed('recovery inputs changed')
        prepared=prepare_for(profile_of(self.prepared))(root/'recovery',old.paths,dict(run_id=run_id,case='straight',ports=config['ports'],token=token))
        prepared.frozen_sources=frozen
        if prepared.manifest['binaries']!=self.prepared.manifest['binaries']:raise iso.PreconditionFailed('recovery binaries changed')
        owner=iso.OwnedRun(prepared.yaml.parent/'processes',old.paths,config)
        self.start_graph('recovery',prepared,owner,store_path=store)
        found=self.value(self.native('lookup',request_id=request_id))
        if found['submission']['kind']!='accepted' or found['submission']['value']['task_id']!=task_id:raise RuntimeError('old durable request lost during graph recovery')
        self.observe('graph_recovery_lookup',request_id=request_id,task_id=task_id,new_graph_id=owner.config['run_id'])

    def run(self,name,prepared,owner):
        self.prepared,self.owner=prepared,owner;self.writer=ArtifactWriter(prepared.yaml.parent/'case-evidence')
        result=CaseResult(name);self.deadline=time.monotonic()+owner.config['graph_seconds'];self.started=False
        try:
            self.start_graph(name,prepared,owner)
            from .cases import faults_for
            if name in faults_for(profile_of(prepared)):
                from .faults import run_fault
                run_fault(self,name)
            else:self.clean(name)
            result.passed=True
        except Exception as error:result.errors.append(type(error).__name__+': '+str(error))
        finally:
            for child in reversed(self.sidecars):
                try:child.close()
                except Exception as error:result.errors.append('sidecar cleanup '+type(error).__name__);result.passed=False
            result.dora_runtime_started=self.started
            from .cases import faults_for
            profile=profile_of(prepared)
            from .graph import HUNTER_SE
            return self.finish(self.owner,self.writer,result,evidence_root=prepared.yaml.parent,fixture=prepared.config,expected_fault=name if name in faults_for(profile) else None,profile=profile,
                               truth_node=(getattr(prepared,'robot',None) or HUNTER_SE).truth_node)


def run_runtime(paths,config,output,writer,profile='p4a'):
    if config.get('runtime_window_approved') is not True:
        writer.finalize(dict(passed=False,dora_runtime_started=False,reason='runtime window not approved'));return 2
    # Full matrix driver is defined separately; no single case counts as P4A acceptance.
    from .matrix import execute_matrix
    return execute_matrix(paths,config,output,writer,profile=profile)
