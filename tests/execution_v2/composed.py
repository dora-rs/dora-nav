"""Virtual scheduler for real production components, with JSON pipes only."""
import copy
from collections import deque
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'tools/profile'),str(ROOT/'modules/interface/nav_command')]
from profile_fixture import fixture
from profile_lib.render_configs import render_execution_configs
from source_binding import SourceRegistry
from execution_journal import ExecutionJournal
from execution_v2 import ExecutionRelayV2
from localization_reset import LocalizationResetSequencer

class Pipe:
    def __init__(self,args):self.p=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
    def ask(self,q):
        self.p.stdin.write(json.dumps(q)+'\n');self.p.stdin.flush()
        line=self.p.stdout.readline()
        if not line:raise AssertionError('peer exited: '+self.p.stderr.read())
        out=json.loads(line)
        assert 'peer_error' not in out and 'probe_error' not in out,out
        return out
    def close(self):
        self.p.stdin.close()
        try:self.p.wait(timeout=5)
        except subprocess.TimeoutExpired:self.p.kill();self.p.wait()
        assert self.p.returncode==0,self.p.stderr.read()
        self.p.stdout.close();self.p.stderr.close()

class Composed:
    boot_id='offline-boot'
    def __init__(self,drop_startup=None,profile_patch=None):
        hunter=Path(os.environ['DORA_HUNTER_ROOT']);hpython=os.environ['DORA_HUNTER_PYTHON']
        p,r,d,m=fixture(hunter)
        if profile_patch:profile_patch(p)
        self.overlay=render_execution_configs(p,robot=r,drivers=d,modules=m)
        self.now=0;self.queue=deque();self.replies={};self.trace=[];self.nonzero_sends=[];self.sent=[];self.last_feedback=None;self.state={};self.seq=0;self.health_seq=0;self.lease_seq=0;self._defer=False;self.planner_cancels=[];self.contexts={}
        self.drop_startup=drop_startup;self.dropped=[];self.blocked=set();self.drop_command=None;self.drop_feedback=None;self.lost=[]
        self.instances={n:n+'-'+uuid.uuid4().hex for n in self.overlay['manifest']['nodes']}
        self.driver=Pipe([hpython,str(hunter/'tests/execution_v2_peer.py')])
        init=self.driver.ask(dict(op='init',now=0,boot=self.boot_id,config=self.overlay['driver']['execution']))
        self.instances['chassis']=init['instance']
        self.gate=Pipe([str(ROOT/'build-execution-v2/gate_probe')])
        self.gate.ask(dict(op='init',now=0,boot=self.boot_id,config=self.overlay['cmd_gate']['execution'],manifest=self.overlay['manifest'],templates=self.overlay['source_templates'],instances=self.instances))
        self.registry=SourceRegistry(self.overlay['manifest'],self.instances['navcmd'],self.boot_id)
        self.journal=ExecutionJournal(robot_id='r',resource='base',boot_id=self.boot_id,backend_instance=self.instances['navcmd'],max_goals=128,source_protocol='nav-source/1')
        self.relay=ExecutionRelayV2(self.registry,self.journal,self.overlay['navcmd'])
    def __enter__(self):return self
    def __exit__(self,*args):
        folder=os.environ.get('DORA_EXEC_V2_ARTIFACT')
        if folder:
            path=Path(folder);path.mkdir(parents=True,exist_ok=True)
            (path/('trace-'+uuid.uuid4().hex+'.json')).write_text(json.dumps(dict(hardware_used=False,trace=self.trace,sent=self.sent)))
        self.driver.close();self.gate.close()
    def monotonic_ns(self):return self.now
    @property
    def defer_send(self):return self._defer
    @defer_send.setter
    def defer_send(self,value):self._defer=value;self.driver.ask(dict(op='defer',value=value,now=self.now))
    def flush_deferred(self):self._driver(self.driver.ask(dict(op='flush',now=self.now)));self.pump()
    def _registry(self,out):
        for item in out:self.queue.append(('source',item['payload']))
    def _relay(self,pair):
        outputs,replies=pair
        for port,v in outputs:
            if port=='execution_control':self.queue.append(('gate','control',v))
            elif port=='arm':self.queue.append(('driver','arm',v))
            elif port=='cancel_request':self.trace.append(dict(now=self.now,cancel=v));self.queue.append(('gate','cancel',v))
            elif port=='goal':self.trace.append(dict(now=self.now,goal=v))
            else:raise AssertionError(('relay port',port))
        for _,r in replies:self.replies[r['id']]=r
    def _gate(self,out):
        if out.get('state') is not None:
            self.state=out['state']
        for cmd in out.get('commands',[]):self.queue.append(('driver','cmd_vel',cmd))
        self.planner_cancels.extend(out.get('cancels',[]))
        for reply in out.get('replies',[]):self._relay(self.relay.on_gate_reply(reply,self.now))
        if self.state and self.relay.binding:self._relay(self.relay.on_gate_state(self.state,self.now))
    def _driver(self,out):
        self.sent.extend(out.get('sent',[]));self.nonzero_sends.extend(s for s in out.get('sent',[]) if s['nonzero'])
        for port,v in out.get('outputs',[]):
            if port=='source_reply':self._registry(self.registry.on_reply(self.overlay['manifest']['nodes']['chassis']['reply_port'],v,self.now))
            elif port=='state':
                if v.get('kind')=='feedback' and self.drop_feedback and v['authorization'].get('last_fence') and v['authorization']['last_fence']['request']['operation_id']==self.drop_feedback:
                    self.lost.append(('feedback',self.drop_feedback));self.drop_feedback=None;continue
                self._relay(self.relay.on_chassis(v,self.now))
                if v.get('kind')=='feedback':
                    self.last_feedback=v
                    self.journal.observe_source('chassis',v,received_at_ns=self.now)
                    self.queue.append(('gate','feedback',v))
            else:raise AssertionError(port)
    def pump(self):
        for _ in range(2000):
            if not self.queue:return
            e=self.queue.popleft();self.trace.append(dict(now=self.now,event=e))
            if e[0]=='source':
                v=e[1]
                for node in self.registry.peers:
                    if v['kind']==self.drop_startup and node=='imu' and not self.dropped:
                        self.dropped.append(copy.deepcopy(v));continue
                    if node=='chassis':self._driver(self.driver.ask(dict(op='event',port='source_control',value=v,now=self.now)))
                    else:
                        out=self.gate.ask(dict(op='source',node=node,value=v,now=self.now));self._gate(out)
                        for reply in out.get('source_replies',[]):self._registry(self.registry.on_reply(self.registry.peers[node]['reply_port'],reply,self.now))
            elif e[0]=='gate':
                if 'cmd_gate' not in self.blocked:self._gate(self.gate.ask(dict(op=e[1],value=e[2],now=self.now)))
            elif e[0]=='driver':
                if e[1]=='cmd_vel' and e[2].get('kind') in ('revoke','retire') and e[2]['request']['operation_id']==self.drop_command:
                    self.lost.append(('command',self.drop_command));self.drop_command=None;continue
                if 'chassis' not in self.blocked:self._driver(self.driver.ask(dict(op='event',port=e[1],value=e[2],now=self.now)))
        raise AssertionError('scheduler did not quiesce')
    def stamp(self,t=None):return dict(clock_domain=self.boot_id,value_ns=str(self.now if t is None else t),uncertainty_ns='0')
    def basis(self,source,role):
        stamp=self.stamp();dep=dict(role=role,source_id=source,source_instance=self.instances[source],generation='0',first_seq=str(self.seq),last_seq=str(self.seq),source_timestamp=stamp,first_timestamp=stamp,last_timestamp=stamp,max_gap_ns='0',complete=True)
        return dict(schema='nav-source/1',source_id=source,source_instance=self.instances[source],boot_id=self.boot_id,seq=str(self.seq),generation='0',config_revision='offline-test',reset_ref=self.journal.reset_ref,simulated=True,valid=True,reason='observed',source_timestamp=stamp,dependencies=[dict(dep,role=r,source_id=n,source_instance=self.instances[n]) for r,n in [('imu','imu'),('lidar','rslidar'),('odom','super_lio'),('correction','hdl'),('localization','loc_trust'),('cloud','super_lio')]])
    def advance(self,n=1):
        for _ in range(n):
            self.now+=10_000_000;self.seq+=1
            if 'navcmd' not in self.blocked:
                self._registry(self.registry.tick(self.now));self.pump();self._relay(self.relay.tick(self.now));self.pump()
            if 'cmd_gate' not in self.blocked:
                self._gate(self.gate.ask(dict(op='tick',now=self.now)));self.pump()
            if self.registry.ready:
                self.journal.source_bindings=dict(self.registry.roster)
                if self.journal.reset_ref is None:
                    sequencer=LocalizationResetSequencer('navcmd',self.instances['navcmd'],self.registry.roster)
                    canonical=sequencer.accept_manual(dict(source_id='navcmd',source_instance=self.instances['navcmd'],seq='1'),dict(header=dict(frame_id='map'),pose=dict(position=dict(x=0.,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.))))
                    self.journal.reset_ref=canonical['reset_ref']
            if self.registry.ready and 'imu' not in self.blocked:
                imu=dict(source_id='imu',source_instance=self.instances['imu'],seq=str(self.seq),source_timestamp=self.stamp(),simulated=True,valid=True,frame='map',angular_velocity_unit='rad/s',angular_velocity=dict(x=0.,y=0.,z=0.))
                self.queue.append(('driver','feedback_imu',imu))
            if self.registry.ready and 'cmd_gate' not in self.blocked:
                loc=dict(status=0,source_id='loc_trust',source_timestamp=self.stamp(),valid=True,simulated=True,basis=self.basis('loc_trust','localization'))
                self.queue.append(('gate','localization',loc));self.journal.observe_source('localization',loc,received_at_ns=self.now)
                pose=dict(x=0.,y=0.,yaw=0.,frame='map',source_id='pose_fuser',source_timestamp=self.stamp(),valid=True,simulated=True,basis=self.basis('pose_fuser','odom'))
                self.journal.observe_source('pose',pose,received_at_ns=self.now)
            self.pump()
            if 'chassis' not in self.blocked:self._driver(self.driver.ask(dict(op='tick',now=self.now)));self.pump()
    def start(self):
        self._registry(self.registry.tick(0));self.pump()
        for _ in range(25):
            self.advance()
            if self.relay.ready:break
        assert self.relay.ready,(self.state,self.relay.reason if self.relay.failed else self.relay._startup)
        self.advance(3)
    def begin(self,op,p):
        rid=uuid.uuid4().hex
        raw=json.dumps(dict(v='nav-exec/2',id=rid,token=self.overlay['navcmd']['token'],op=op,params=p)).encode()
        self._relay(self.relay.receive(raw,('pipe',1),self.now));self.pump();return rid
    def finish(self,rid):
        for _ in range(30):
            if rid in self.replies:return self.replies.pop(rid)
            self.advance()
        raise AssertionError('no RPC reply')
    def rpc(self,op,p=None):return self.finish(self.begin(op,p or {}))
    def fence(self,operation,kind='revoke',goal=None):
        req=dict(binding=self.relay.binding,simulated=True,kind=kind,operation_id=operation,control_epoch=self.state['control_epoch'])
        req.update(dict(task_id='task-'+goal,backend_goal_id=goal) if kind=='retire' else dict(stop_revision='0'))
        reply=self.rpc(kind,req);assert reply['ok'],reply
        return dict(ack=reply['value'],receipt_ns=str(self.now),receipt_boot_id=self.boot_id)
    def evidence(self,f):return self.rpc('evidence',f)
    def begin_arm(self,f):
        self.health_seq+=1
        assert self.rpc('health',dict(binding=self.relay.binding,simulated=True,sequence=str(self.health_seq),issued_at_ns=str(self.now),valid_until_ns=str(self.now+300_000_000)))['ok']
        a=dict(binding=self.relay.binding,simulated=True,attempt_id=uuid.uuid4().hex,expected_epoch=self.state['control_epoch'],new_epoch=str(int(self.state['control_epoch'])+1),stop_revision='0',reason='offline',**{k:str(self.now+delta) for k,delta in [('D_driver',50_000_000),('D_gate',70_000_000),('D_relay',90_000_000),('D_provider',110_000_000)]})
        return self.begin('rearm',dict(attempt=a,fence=f))
    def arm(self,f):
        reply=self.finish(self.begin_arm(f));assert reply['ok'],reply
        assert self.state['armed'];return reply
    def context(self,goal):
        return dict(robot_id='r',resource='base',task_id='task-'+goal,backend_goal_id=goal,backend_instance=self.instances['navcmd'],boot_id=self.boot_id,control_epoch=self.state['control_epoch'],hard_deadline_ns=str(self.now+500_000_000),limits=dict(linear_speed_m_s=.3,angular_speed_rad_s=.15))
    def dispatch(self,goal):
        # Through the real journal, as the provider's dispatch; motion() then reuses this context.
        c=self.contexts[goal]=self.context(goal)
        reply=self.rpc('dispatch',dict(goal=dict(id=goal,source='sdk',frame='map',x=1.,y=0.,execution=c)));assert reply['ok'],reply
        return reply
    def legacy_cancel(self,goal):
        return self.rpc('cancel',dict(goal_id=goal,backend_instance=self.instances['navcmd'],control_epoch=self.contexts[goal]['control_epoch']))
    def motion(self,goal):
        c=self.contexts.get(goal) or self.context(goal)
        self.lease_seq+=1;reply=self.rpc('renew',dict(c,sequence=str(self.lease_seq),valid_until_ns=str(self.now+80_000_000)));assert reply['ok'],reply
        self._gate(self.gate.ask(dict(op='motion',now=self.now,context=c,velocity=dict(vx=.1,wz=.01))));self.pump()
    def inject_feedback(self,v):self._gate(self.gate.ask(dict(op='feedback',now=self.now,value=v)));self.pump()
    def bad_feedback(self,kind):
        if kind=='rollback':self._gate(self.gate.ask(dict(op='tick',now=0)));self.pump();return
        v=copy.deepcopy(self.last_feedback)
        if kind=='mode':v['simulated']=False
        elif kind=='invalid':v['valid']=False
        else:
            for x in v['sources'].values():x['source_timestamp']=self.stamp(1)
        self.inject_feedback(v)
    def restart(self,node):
        if node=='navcmd':self._relay(self.relay.close(self.now));self.blocked.add(node)
        elif node=='chassis':self._driver(self.driver.ask(dict(op='restart',now=self.now)));self.blocked.add(node)
        elif node=='cmd_gate':self._gate(self.gate.ask(dict(op='stop',now=self.now)));self.blocked.add(node)
        else:
            self.blocked.add(node);reply=dict(self.registry.base,kind='hello',node_id=node,source_instance='restarted-'+uuid.uuid4().hex)
            self._registry(self.registry.on_reply(self.registry.peers[node]['reply_port'],reply,self.now))
        self.pump()
    def inject_motion_observation(self):
        v=copy.deepcopy(self.last_feedback);v['sample_seq']=str(int(v['sample_seq'])+100)
        # A genuinely new, valid motion observation between slow system frames.
        # Other role identities/sequences/timestamps remain unchanged.
        self.now+=1_000_000
        v['sources']['linear_motion']['seq']=str(int(v['sources']['linear_motion']['seq'])+1)
        v['sources']['linear_motion']['source_timestamp']=self.stamp()
        v['sources']['linear_motion']['values']['linear_m_s']=.2
        low=min(int(o['source_timestamp']['value_ns']) for o in v['sources'].values())
        v['source_timestamp']=dict(clock_domain=self.boot_id,value_ns=str((low+self.now)//2),uncertainty_ns=str((self.now-low+1)//2))
        v['linear_speed_m_s']=.2;self.inject_feedback(v)
