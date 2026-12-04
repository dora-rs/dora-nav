"""Derive report observations from recorded production/provider boundaries."""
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


def normalized_event(event,fixture):
    if event.get('kind')=='send' and event.get('permit',{}).get('kind')=='motion':
        m=event['permit']['message']
        yield dict(kind='motion_send',at_ns=event['at_ns'],nonzero=m.get('vx',0)!=0 or m.get('wz',0)!=0,valid_until_ns=m['valid_until_ns'],hard_deadline_ns=m['hard_deadline_ns'])
    elif event.get('kind')=='verified_stop':
        w=event['window'];f=w['fence'];e=w['evidence']
        def lo(t):return int(t['value_ns'])-int(t['uncertainty_ns'])
        def hi(t):return int(t['value_ns'])+int(t['uncertainty_ns'])
        roles=w['roles']
        for role,r in roles.items():
            policy=fixture['feedback'][role]
            yield dict(kind='stop_window',ack_ns=f['ack']['ack_at_ns'],receipt_ns=f['receipt_ns'],first_lower_ns=lo(r['first_timestamp']),first_upper_ns=hi(e['sampled_at']),last_lower_ns=lo(e['confirmed_at']),max_gap_ns=r['max_gap_ns'],gap_limit_ns=policy['max_gap_ns'],required_window_ns=fixture['budgets_ns']['stop_window'],contiguous=int(r['last_seq'])>int(r['first_seq']))
    elif event.get('kind') in ('runtime_started','host_load','lifecycle_verified','fault','trace_incomplete','cleanup'):yield event


def collect_evidence(root,fixture):
    summary=TraceSummary();out=[]
    for event in events_at(root):
        # Only actual receive boundaries count. Sender side observation is not delivery.
        if event.get('kind') in ('receive','source_receive','trace_incomplete'):summary.receive(event)
        try:out.extend(normalized_event(event,fixture))
        except (ValueError,KeyError,TypeError):out.append(dict(kind='trace_incomplete',reason='malformed required evidence'))
    out.append(dict(kind='consumer_summary',**summary.report()));return out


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
