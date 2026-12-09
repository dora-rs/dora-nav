"""Derive report observations from recorded production/provider boundaries."""
import bisect
import json
from pathlib import Path
from .trace import TraceSummary


def events_at(root):
    for path in sorted(Path(root).rglob('*.jsonl')):
        if path.stat().st_size>256*1024*1024:yield dict(kind='trace_incomplete',reason='file capacity');continue
        with path.open() as stream:
            for line in stream:
                try:yield json.loads(line)
                except ValueError:yield dict(kind='trace_incomplete',reason='invalid/truncated line',path=str(path))
    for path in Path(root).rglob('*.incomplete'):yield dict(kind='trace_incomplete',path=str(path))
    for path in Path(root).rglob('manifest.json'):
        try:
            if json.loads(path.read_text()).get('complete') is False:yield dict(kind='trace_incomplete',path=str(path))
        except ValueError:yield dict(kind='trace_incomplete',path=str(path))


def normalized_event(event,fixture,truth_node='imu'):
    """truth_node: the IMU double whose plant_truth input is the truth stream ('imu' for the Hunter; the Tracer's one
    Livox node is its lidar and IMU, GraphRobot.truth_node)."""
    if event.get('kind')=='send' and event.get('can_id')==0x111:
        import struct
        raw=bytes.fromhex(event['data_hex'])
        if len(raw)!=8:raise ValueError('actuator frame length')
        v,w,lateral,steer=struct.unpack('>hhhh',raw);nonzero=any((v,w,lateral,steer))
        permit=event['permit'];m=permit.get('message') or {}
        if nonzero and permit['kind']!='motion':
            yield dict(kind='trace_incomplete',reason='nonzero bytes without motion permit');return
        out=dict(kind='motion_send',at_ns=event['at_ns'],nonzero=nonzero,vx=v/1000.,yaw_rate=w/1000.,steer=steer/1000.,data_hex=event['data_hex'])
        if permit['kind']=='motion':out.update({k:m[k] for k in ('valid_until_ns','hard_deadline_ns','task_id','backend_goal_id','control_epoch','fence_seq')})
        yield out
    elif event.get('kind')=='receive' and event.get('node')=='astar_planner' and event.get('port')=='replan':
        context=event.get('message_execution') or {}
        yield dict(kind='replan',reason=event.get('message_reason'),task_id=context.get('task_id'),backend_goal_id=context.get('backend_goal_id'),at_ns=event['at_ns'])
    elif event.get('port')=='goal_status' and event.get('payload',{}).get('state')=='SUCCEEDED':
        p=event['payload'];context=p.get('execution',{});basis=p.get('arrival',{}).get('basis',{})
        yield dict(kind='arrival',task_id=context.get('task_id'),reset_ref=basis.get('reset_ref'),at_ns=event['at_ns'])
    elif event.get('kind')=='receive' and event.get('port')=='pose' and event.get('node') in ('astar_planner','pure_pursuit'):
        yield dict(event,kind='pose_received')
    elif event.get('sample_unparsed'):yield dict(kind='trace_incomplete',reason='localization sample unparsed')
    elif event.get('kind')=='source_receive' and event.get('node')=='navcmd' and event.get('port')=='pose' and 'pose' in event:
        p=event['pose'];yield dict(kind='pose_sample',at_ns=event['at_ns'],stamp_ns=round(p['timestamp']*1e9),x=p['x'],y=p['y'],yaw=p['yaw'],valid=event.get('valid') is True,
                                   **{k:event[k] for k in ('oldest_last_ns','gaps') if k in event})
    elif event.get('kind')=='source_receive' and event.get('node')=='navcmd' and event.get('port')=='trust' and 'trust_status' in event:
        yield dict(kind='trust_sample',at_ns=event['at_ns'],valid=event.get('valid') is True and event['trust_status']==0,**{k:event[k] for k in ('oldest_last_ns','gaps') if k in event})
    elif event.get('kind')=='source_receive' and event.get('node')==truth_node and event.get('port')=='plant_truth' and 'truth' in event:
        # One truth stream (the IMU double's); every sensor double receives the same plant samples.
        yield dict(kind='truth_sample',stamp_ns=int(event['source_timestamp']['value_ns']),**event['truth'],valid=event.get('valid') is True)
    elif event.get('kind')=='source_receive' and event.get('node')=='navcmd' and event.get('port')=='localization_reset_request':
        p=event['payload'];yield dict(kind='reset_request',at_ns=event['at_ns'],request_ref=p.get('request_ref'),base_reset_ref=p.get('base_reset_ref'))
    elif event.get('kind')=='source_send' and event.get('node')=='navcmd' and event.get('port')=='initialpose':
        yield dict(kind='reset_sequenced',at_ns=event['at_ns'],reset_ref=event.get('payload',{}).get('reset_ref'))
    elif event.get('kind')=='source_send' and event.get('node')=='navcmd' and event.get('port')=='execution_control' and event.get('payload',{}).get('op')=='renew':
        yield dict(kind='lease_issued',at_ns=event['at_ns'],**event['payload']['params'])
    elif event.get('kind')=='receive' and event.get('node')=='pure_pursuit' and event.get('port')=='path':
        yield dict(event,kind='path_received')
    elif event.get('kind')=='verified_stop':
        w=event['window'];f=w['fence'];e=w['evidence']
        def lo(t):return int(t['value_ns'])-int(t['uncertainty_ns'])
        def hi(t):return int(t['value_ns'])+int(t['uncertainty_ns'])
        roles=w['roles']
        for role,r in roles.items():
            policy=fixture['feedback'][role]
            yield dict(kind='stop_window',role=role,fence_seq=f['ack'].get('fence_seq'),operation_id=f['ack'].get('request',{}).get('operation_id'),ack_ns=f['ack']['ack_at_ns'],receipt_ns=f['receipt_ns'],first_lower_ns=lo(r['first_timestamp']),first_upper_ns=hi(e['sampled_at']),last_lower_ns=lo(e['confirmed_at']),max_gap_ns=r['max_gap_ns'],gap_limit_ns=policy['max_gap_ns'],required_window_ns=fixture['budgets_ns']['stop_window'],contiguous=int(r['last_seq'])>int(r['first_seq']))
    elif event.get('kind') in ('runtime_started','host_load','lifecycle_verified','fault','trace_incomplete','cleanup','fault_interval','intentional_scan_drop','plant_disturbance','derived_cloud_burst','consumer_pause','watchdog_observed','session_expired','retired_target_rejected','delayed_path_held','delayed_path_sent','controller_decision','path_disposition','process_fault','process_resumed',
                               'manual_reset','recovery_rearm','recovery_arrival','graph_exit_observed','graph_recovery_lookup','localization_recovered',
                               'standin_truth_gap','recovery_stop'):yield event


MAX_ATTRIBUTED_GAP=4096
SOURCE_KEYS=('source_id','source_instance','generation','seq')
STREAM_KEYS=('node','port','source_id','source_instance','generation')


def prior_latency(received,identity,last_seq,published):
    """Largest send-to-receive latency of a consumer stream up to last_seq. A seq sent
    more than once is matched to its latest send not after the receive (the smaller latency)."""
    latencies=[]
    for seq,at in received.items():
        if seq>last_seq:continue
        sends=[t for t in published.get((*identity,seq),()) if t<=at]
        if sends:latencies.append(at-max(sends))
    return max(latencies) if latencies else None


def low_ns(t):return int(t['value_ns'])-int(t['uncertainty_ns'])
def high_ns(t):return int(t['value_ns'])+int(t['uncertainty_ns'])


def fence_availability(reads,feedback,window_ns):
    """O8 (Tracer): when the driver published the feedback completing each verified fence's stop evidence
    (test_stop_window.cpp's first_evidence_ns), a lower bound on the gate's receipt. The gateway reads a latched fence again and again (reconcile), so a read's confirmed_at is when
    it was read. The fence's first read gives the gate's run (each role's first sample after the barrier); the fence is
    available at the first driver feedback publication of the same binding (graph, gate and driver instance) in which
    every role has a newer valid sample of that run and low(end) - high(start) >= window_ns, as StopWindow::evidence
    requires. None: never published; the run, contiguous and under the stop speeds by its read, holds before it."""
    first={}
    for e in reads:
        w=e['window'];a=w['fence']['ack'];key=(json.dumps(w['binding'],sort_keys=True),json.dumps([a.get('fence_seq'),a.get('request',{}).get('operation_id')]))
        if key not in first or int(e['at_ns'])<int(first[key]['at_ns']):first[key]=e
    published=sorted(((at,json.dumps(m.get('binding'),sort_keys=True),m) for at,m in feedback),key=lambda x:x[0])
    out=[]
    for (binding,_),e in first.items():
        w=e['window'];f=w['fence'];barrier=max(int(f['ack']['ack_at_ns']),int(f['receipt_ns']))
        run={r:int(x['first_seq']) for r,x in w['roles'].items()};start=high_ns(w['evidence']['sampled_at']);available=None
        for at,other,m in published:
            if other!=binding or m.get('valid') is not True:continue
            try:
                s=m['sources']
                if any(s[r].get('valid') is not True or int(s[r]['seq'])<=seq for r,seq in run.items()):continue
                lo=min(low_ns(s[r]['source_timestamp']) for r in run);hi=max(high_ns(s[r]['source_timestamp']) for r in run)
            except (KeyError,TypeError,ValueError,AttributeError):continue
            mid=lo+(hi-lo)//2;end=mid-max(mid-lo,hi-mid)         # low() of the gate's cover() of the run's last samples
            if end>=start and end-start>=window_ns:available=at;break
        out.append(dict(kind='stop_available',fence_seq=f['ack'].get('fence_seq'),operation_id=f['ack'].get('request',{}).get('operation_id'),
                        barrier_ns=barrier,available_ns=available,first_read_ns=int(e['at_ns'])))
    return out


def collect_evidence(root,fixture,truth_node='imu',stop_availability=False):
    """stop_availability: derive each verified fence's O8 availability (the Tracer profile; P4A/P4B: off)."""
    summary=TraceSummary();out=[];published={};received={};reads=[];feedback=[]
    for event in events_at(root):
        if stop_availability and event.get('kind')=='verified_stop':reads.append(event)
        elif stop_availability and event.get('kind')=='output' and event.get('port')=='state' and 'wire_hex' in event:
            try:
                message=json.loads(bytes.fromhex(event['wire_hex']))
                if isinstance(message,dict) and message.get('kind')=='feedback':feedback.append((int(event['at_ns']),message))
            except (ValueError,TypeError,KeyError):pass   # not driver feedback: it cannot make a fence available
        # Only actual receive boundaries count. Sender side observation is not delivery.
        if event.get('kind') in ('receive','source_receive','trace_incomplete'):
            summary.receive(event)
            try:received.setdefault(tuple(str(event[k]) for k in STREAM_KEYS),{}).setdefault(int(event['seq']),int(event['at_ns']))
            except (KeyError,TypeError,ValueError):pass  # incomplete receive evidence is the summary's to judge
        elif event.get('kind')=='source_send' and all(k in event for k in SOURCE_KEYS):
            # Producer publish witness: identifies when a seq missing at a consumer was sent.
            try:published.setdefault((*(str(event[k]) for k in SOURCE_KEYS[:3]),int(event['seq'])),[]).append(int(event['at_ns']))
            except (ValueError,KeyError,TypeError):out.append(dict(kind='trace_incomplete',reason='malformed send evidence'))
        try:out.extend(normalized_event(event,fixture,truth_node))
        except (ValueError,KeyError,TypeError):out.append(dict(kind='trace_incomplete',reason='malformed required evidence'))
    report=summary.report()
    # Pause-backlog evidence (decision 2026-12-06): per consumer stream, in receive order, the newest send time among the
    # seqs received so far (each seq's earliest send record); None from the first received seq without a send record on.
    newest={}
    for stream,at in received.items():
        times,values,high=[],[],-1
        for t,seq in sorted((t,seq) for seq,t in at.items()):
            sends=published.get((*stream[2:],seq))
            high=None if high is None or not sends else max(high,min(sends));times.append(t);values.append(high)
        newest[stream]=(times,values)
    def before(stream,t):
        # The newest send among the messages the consumer received on the stream strictly before t; None if unknown.
        times,values=newest.get(tuple(str(x) for x in stream),([],[]));i=bisect.bisect_left(times,t);return values[i-1] if i else None
    for gap in report['gaps']:
        identity=tuple(str(x) for x in gap['stream'][2:])
        gap['published_ns']=None if gap['missing']>MAX_ATTRIBUTED_GAP else [sorted(published.get((*identity,seq),[])) for seq in range(gap['previous']+1,gap['current'])]
        # In-flight evidence (user decision 2026-12-04): when this consumer received the last
        # seq before the gap, and its largest delivery latency on the stream up to that seq.
        stream=received.get(tuple(str(x) for x in gap['stream']),{})
        gap['previous_at_ns']=stream.get(gap['previous'])
        gap['prior_latency_ns']=prior_latency(stream,identity,gap['previous'],published)
        gap['newest_received_send_ns']=None if gap['published_ns'] is None else [[before(gap['stream'],t) for t in p] for p in gap['published_ns']]
    for reorder in report['reordered']:
        # Pause-reorder evidence (user decision 2026-12-05): when the late seq was sent.
        identity=tuple(str(x) for x in reorder['stream'][2:])
        reorder['published_ns']=sorted(published.get((*identity,reorder['current']),[]))
        reorder['newest_received_send_ns']=[before(reorder['stream'],t) for t in reorder['published_ns']]
    if stop_availability:
        try:out.extend(fence_availability(reads,feedback,int(fixture['budgets_ns']['stop_window'])))
        except (ValueError,KeyError,TypeError):out.append(dict(kind='trace_incomplete',reason='malformed stop availability evidence'))
    out.append(dict(kind='consumer_summary',**report));return out


class TailEvents:
    """Incremental complete lines for live barriers. No invented timestamps or samples."""
    def __init__(self,path):self.path=Path(path);self.offset=0;self.pending=b'';self.recent=[]
    def poll(self):
        if not self.path.exists():return []
        with self.path.open('rb') as stream:
            stream.seek(self.offset);raw=stream.read(1024*1024);self.offset=stream.tell()
        self.pending+=raw;parts=self.pending.split(b'\n');self.pending=parts.pop()
        if len(self.pending)>1024*1024:raise ValueError('trace line capacity')
        values=[json.loads(p) for p in parts];self.recent=(self.recent+values)[-4096:];return values
