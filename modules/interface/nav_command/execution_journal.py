"""Nav-local acceptance/reconciliation, independent of robot vendors and SDK packages.

The gateway remains the durable task authority. This bounded journal lives only
for one backend process instance. A restart changes that identity and starts
without authority; old requests cannot become fresh work after history is lost.
No value here is physical stop evidence. Gate input is trusted dataflow input,
never an application-supplied acknowledgement.
"""
import copy
import json
import math
import re
import uuid

_ID=re.compile(r'[A-Za-z0-9_.:-]{1,128}')
_UINT=re.compile(r'(0|[1-9][0-9]{0,19})')
_TERMINAL={'succeeded','failed','cancelled','timed_out'}
_PHASE={'ACTIVE':'running','SUCCEEDED':'succeeded','ABORTED':'failed','CANCELED':'cancelled'}


def ident(value):
    if not isinstance(value,str) or not _ID.fullmatch(value):raise ValueError('invalid execution identity')
    return value


def uint(value):
    if not isinstance(value,str) or not _UINT.fullmatch(value) or int(value)>=2**64:
        raise ValueError('expected canonical uint64 string')
    return int(value)


def number(value):
    if type(value) not in (int,float) or not math.isfinite(value):raise ValueError('expected finite number')
    return value


def execution_identity(value):
    required={'robot_id','resource','task_id','backend_goal_id','backend_instance','control_epoch','boot_id','hard_deadline_ns','limits'}
    if not isinstance(value,dict) or set(value)!=required:raise ValueError('invalid execution metadata fields')
    for key in required-{'control_epoch','hard_deadline_ns','limits'}:ident(value[key])
    uint(value['control_epoch']);uint(value['hard_deadline_ns'])
    limits=value['limits']
    if not isinstance(limits,dict) or set(limits)!={'linear_speed_m_s','angular_speed_rad_s'}:
        raise ValueError('invalid execution limits')
    if any(number(v)<0 for v in limits.values()):raise ValueError('negative execution limits')
    return value


def validate_goal(goal):
    if not isinstance(goal,dict) or not {'id','source','frame','x','y','execution'}<=set(goal) or set(goal)-{'id','source','frame','x','y','yaw','execution'}:
        raise ValueError('invalid execution goal fields')
    if goal['source']!='sdk' or not isinstance(goal['frame'],str) or not goal['frame']:raise ValueError('invalid execution source/frame')
    ident(goal['id']);number(goal['x']);number(goal['y'])
    if 'yaw' in goal:number(goal['yaw'])
    context=execution_identity(goal['execution'])
    if context['backend_goal_id']!=goal['id']:raise ValueError('goal identity mismatch')
    return context


class JournalCapacity(ValueError):
    pass


class ExecutionJournal:
    def __init__(self,*,robot_id,resource,boot_id,backend_instance=None,max_goals,source_protocol=None,source_bindings=None):
        self.robot_id,self.resource,self.boot_id=map(ident,(robot_id,resource,boot_id))
        self.backend_instance=ident(backend_instance or str(uuid.uuid4()))
        if type(max_goals) is not int or not 0<max_goals<=4096:raise ValueError('explicit positive journal capacity required')
        if source_protocol not in (None,"nav-source/1"):raise ValueError("source protocol")
        self.source_protocol=source_protocol
        self.source_bindings=dict(source_bindings or {})
        self._source_high_water={}
        self._source_poisoned=set()
        self.reset_ref=None
        self.max_goals=max_goals
        self.epoch=0
        self.armed=False
        self.records={}
        self.retired={}
        self.retired_v2={}
        self.sources={}
        self.gate_state=None

    def observe_gate(self,value):
        if value.get('backend_instance')!=self.backend_instance:return
        epoch=uint(value.get('control_epoch'))
        if type(value.get('armed')) is not bool:raise ValueError('invalid gate acknowledgement')
        if epoch<self.epoch:return
        self.epoch,self.armed=epoch,value['armed']
        self.gate_state=copy.deepcopy(value)

    def observe_gate_v2(self, value, binding):
        if value.get('binding') != binding: raise ValueError('gate binding mismatch')
        self._scope(binding)
        epoch=uint(value['control_epoch'])
        if type(value.get('armed')) is not bool: raise ValueError('gate armed flag')
        if epoch < self.epoch: raise ValueError('gate epoch rollback')
        self.epoch,self.armed=epoch,value['armed']
        self.gate_state=copy.deepcopy(value)

    def retire_v2(self, request):
        from execution_wire import encode_message,parse_message
        r=parse_message('FenceRequest',encode_message('FenceRequest',request)).value
        if r['kind']!='retire':raise ValueError('retirement kind')
        self._scope(r['binding'])
        gid=r['backend_goal_id'];record=self.records.get(gid)
        if record and any(record['goal']['execution'][k]!=r[k] for k in ('task_id','control_epoch','backend_goal_id')):
            raise ValueError('retirement context')
        previous=self.retired_v2.get(gid)
        if previous and any(previous[k]!=r[k] for k in ('binding','task_id','control_epoch')):raise ValueError('retirement identity conflict')
        if gid not in self.records and gid not in self.retired_v2 and len(self.records.keys()|self.retired.keys()|self.retired_v2.keys())>=self.max_goals:
            raise JournalCapacity('journal capacity')
        self.retired_v2[gid]=copy.deepcopy(r)
        if record and record['phase'] not in _TERMINAL:record['phase']='cancelling'

    def _scope(self,context):
        for key in ('robot_id','resource','boot_id','backend_instance'):
            if context[key]!=getattr(self,key):raise ValueError('execution scope/instance mismatch')

    def lookup(self,goal_id):
        ident(goal_id)
        record=self.records.get(goal_id)
        return dict(backend_goal_id=goal_id,backend_instance=self.backend_instance,
                    control_epoch=record['goal']['execution']['control_epoch'] if record else str(self.epoch),
                    phase=record['phase'] if record else None,result=copy.deepcopy(record.get('result')) if record else None)

    def source_lookup(self,goal_id):
        return dict(source_protocol=self.source_protocol,snapshot=self.lookup(goal_id),
                    arrival=copy.deepcopy(self.records.get(goal_id,{}).get('arrival')))

    def dispatch(self,goal,*,now_ns):
        context=validate_goal(goal)
        if goal['frame']!='map':raise ValueError('unsupported execution frame')
        self._scope(context)
        record=self.records.get(goal['id'])
        if record:
            if record['goal']!=goal:raise ValueError('goal identity/content conflict')
            return [],self.lookup(goal['id'])
        if goal['id'] in self.retired or goal['id'] in self.retired_v2:raise ValueError('execution target retired')
        if not self.armed or uint(context['control_epoch'])!=self.epoch or self.epoch==0:
            raise ValueError('gate authority not current')
        if type(now_ns) is not int or now_ns<0 or now_ns>=uint(context['hard_deadline_ns']):
            raise ValueError('execution deadline expired')
        if len(self.records.keys()|self.retired.keys()|self.retired_v2.keys())>=self.max_goals:raise ValueError('execution journal capacity exhausted')
        # Record before returning dataflow outputs. emit failure is unknown;
        # retry never blindly re-emits a potentially delivered goal.
        self.records[goal['id']]=dict(goal=copy.deepcopy(goal),phase='accepted')
        return [('goal',copy.deepcopy(goal))],self.lookup(goal['id'])

    def on_status(self,status):
        record=self.records.get(status.get('id'))
        if not record or status.get('execution')!=record['goal']['execution']:return
        phase=_PHASE.get(status.get('state'))
        if phase=='succeeded' and self.source_protocol:
            arrival=status.get('arrival');result=status.get('result')
            if (not isinstance(arrival,dict) or set(arrival)!={'execution','basis','completed_at'}
                or arrival['execution']!=record['goal']['execution'] or not isinstance(result,dict)
                or arrival['completed_at']!=result.get('completed_at') or not isinstance(arrival['basis'],dict)):return
        if phase and record['phase'] not in _TERMINAL:
            if record['phase']=='cancelling':
                if phase in _TERMINAL:record['phase']='cancelled'
            else:
                record['phase']=phase
                if phase=='succeeded':
                    record['result']=copy.deepcopy(status.get('result'))
                    if self.source_protocol:record['arrival']=copy.deepcopy(status['arrival'])

    def cancel(self,goal_id,*,backend_instance,control_epoch):
        ident(goal_id);uint(control_epoch)
        if backend_instance!=self.backend_instance:raise ValueError('execution instance mismatch')
        record=self.records.get(goal_id)
        if not record:return []
        if record['goal']['execution']['control_epoch']!=control_epoch:raise ValueError('execution epoch mismatch')
        if record['phase'] in _TERMINAL:return []
        record['phase']='cancelling'
        return [('cancel_request',dict(reason='user',goal_id=goal_id,execution=copy.deepcopy(record['goal']['execution'])))]

    def retire(self,context):
        execution_identity(context);self._scope(context)
        goal_id=context['backend_goal_id']
        record=self.records.get(goal_id)
        if record and record['goal']['execution']!=context:raise ValueError('retirement identity mismatch')
        if goal_id not in self.records and goal_id not in self.retired and len(self.records.keys()|self.retired.keys()|self.retired_v2.keys())>=self.max_goals:
            raise ValueError('execution journal capacity exhausted')
        if goal_id in self.retired and self.retired[goal_id]!=context:raise ValueError('retirement identity mismatch')
        self.retired[goal_id]=copy.deepcopy(context)
        if record and record['phase'] not in _TERMINAL:record['phase']='cancelling'

    def observe_source(self,part,value,*,received_at_ns):
        if part not in {'pose','localization','chassis'}:raise ValueError('unknown source part')
        if type(received_at_ns) is not int or received_at_ns<0:raise ValueError('invalid receipt time')
        if self.source_protocol and part in {'pose','localization'}:
            try:
                b=value['basis'];sid=ident(b['source_id']);instance=ident(b['source_instance'])
                seq,generation=uint(b['seq']),uint(b['generation'])
                previous=self._source_high_water.get(part)
                if (part in self._source_poisoned or self.source_bindings.get(sid)!=instance
                    or previous and (sid,instance)!=previous[:2]):
                    self._source_poisoned.add(part);raise ValueError('source binding conflict')
                payload=json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)
                if previous:
                    _,_,old_seq,old_generation,old_payload=previous
                    if seq<old_seq or generation<old_generation:raise ValueError('source order')
                    if seq==old_seq:
                        if payload!=old_payload:
                            self._source_poisoned.add(part);raise ValueError('source content conflict')
                        return  # A duplicate never reinstates a withdrawn cache.
                self._source_high_water[part]=(sid,instance,seq,generation,payload)
                if previous and seq-previous[2]!=1:raise ValueError('source gap')
                if (b.get('schema')!='nav-source/1' or b.get('boot_id')!=self.boot_id
                    or b.get('valid') is not True or type(b.get('simulated')) is not bool
                    or value.get('source_id')!=sid or value.get('valid') is not True
                    or type(value.get('simulated')) is not bool or value['simulated']!=b['simulated']
                    or not isinstance(b.get('source_timestamp'),dict)
                    or value.get('source_timestamp')!=b['source_timestamp']):raise ValueError('source mirrors')
            except (KeyError,TypeError,ValueError,OverflowError):
                self.sources.pop(part,None);return
        if not isinstance(value,dict):
            self.sources.pop(part,None)
            return
        # Receipt time is separate metadata, never evidence of source freshness.
        self.sources[part]=dict(value=copy.deepcopy(value),received_at_ns=str(received_at_ns))

    def read_state(self):
        value=dict(gate=self.gate_state,sources=self.sources)
        if self.source_protocol:value["reset_ref"]=self.reset_ref
        return copy.deepcopy(value)
