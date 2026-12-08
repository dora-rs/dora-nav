"""Evidence accounting based on actual consumer observations, never side subscribers."""
class TraceSummary:
    def __init__(self):self.last={};self.last_at={};self.gaps=[];self.reordered=[];self.incomplete=False;self.lateness=[]
    def receive(self,event):
        if event.get('kind')=='trace_incomplete':self.incomplete=True;return
        if not all(k in event for k in ('node','port','source_id','source_instance','generation','seq')):return
        key=tuple(str(event[k]) for k in ('node','port','source_id','source_instance','generation'));seq=int(event['seq']);last=self.last.get(key)
        if last is not None:
            if seq>last+1:self.gaps.append(dict(stream=key,previous=last,current=seq,missing=seq-last-1,at_ns=event['at_ns']))
            if seq<last:self.reordered.append(dict(stream=key,previous=last,current=seq))
        if last is None or seq>=last:self.last_at[key]=int(event['at_ns'])  # receive time of the stream's newest seq
        self.last[key]=max(seq,last or 0)
        if 'deadline_ns' in event:self.lateness.append(max(0,int(event['at_ns'])-int(event['deadline_ns'])))
    def report(self):
        return dict(clean=not(self.gaps or self.reordered or self.incomplete),complete=not self.incomplete,gaps=self.gaps,reordered=self.reordered,dora_drop_count=None,received_streams=len(self.last),lateness_ns=sorted(self.lateness),
                    streams=[dict(stream=list(k),last_seq=self.last[k],last_at_ns=self.last_at[k]) for k in sorted(self.last)])

class FaultSchedule:
    ACTIONS={'pause_gate','pause_navcmd','pause_driver','kill_gate','kill_navcmd','kill_driver','pause_gateway','kill_gateway','overflow','drop_fence','drop_ack','source_gap','reset_crossing','delay_command','drop_submission_reply'}
    BARRIERS={'task_active','source_ready','armed','stopped','submission_accepted'}
    def __init__(self,barrier,action,delay_ns):
        if barrier not in self.BARRIERS or action not in self.ACTIONS or type(delay_ns) is not int or delay_ns<0:raise ValueError('fixed fault schedule required')
        self.barrier=barrier;self.action=action;self.delay=delay_ns;self.due=None;self.fired=False
    def observe(self,kind,now):
        if self.fired:return []
        if self.due is None and kind==self.barrier:self.due=now+self.delay
        if self.due is not None and now>=self.due:self.fired=True;return [self.action]
        return []

class TracedNode:
    """Transparent Python event boundary; no alternate control path or outputs."""
    def __init__(self,node,name,record,clock):self.node,self.name,self.record,self.clock=node,name,record,clock
    def _record(self,kind,port,value):
        from .source_double import trace_value
        self.record(trace_value(kind,self.name,port,b'' if port=='tick' else bytes(value.to_pylist()),self.clock()))
    def __iter__(self):
        for event in self.node:
            if event['type']=='INPUT':self._record('source_receive',event['id'],event['value'])
            else:self.record(dict(kind='lifecycle',node=self.name,event_type=event['type'],at_ns=self.clock()))
            yield event
    def send_output(self,port,value,*args,**kwargs):
        result=self.node.send_output(port,value,*args,**kwargs)
        self._record('source_send',port,value);return result
