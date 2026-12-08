"""Bounded asynchronous relay. Only actual gate responses create fence receipts.

Neither UDP delivery nor dataflow emit is an acknowledgement. Timed-out control
requests remain unknown; the gateway must reconcile, never infer not executed.
"""
import copy
import uuid
from nav_command import handle_execution

class ExecutionChannel:
    def __init__(self,journal,*,token,timeout_ns,max_pending):
        if type(timeout_ns) is not int or timeout_ns<=0:raise ValueError('positive relay timeout required')
        if type(max_pending) is not int or not 0<max_pending<=64:raise ValueError('invalid pending capacity')
        self.journal,self.token=journal,token
        self.timeout_ns,self.max_pending=timeout_ns,max_pending
        self.pending={}

    def receive(self,raw,addr,now_ns):
        outputs,reply=handle_execution(raw,self.journal,token=self.token,now_ns=now_ns,allow_control=True)
        if not reply.pop('_deferred',False):return outputs,[(addr,reply)]
        if len(self.pending)>=self.max_pending:
            return [],[(addr,dict(v='nav-exec/1',id=reply['id'],ok=False,error='gate_capacity'))]
        control=copy.deepcopy(outputs[0][1]);gate_id=str(uuid.uuid4());control['id']=gate_id
        self.pending[gate_id]=(now_ns+self.timeout_ns,addr,reply['id'])
        return [('execution_control',control)],[]

    def expire(self,now_ns):
        replies=[]
        for gate_id,(deadline,addr,rid) in list(self.pending.items()):
            if now_ns>=deadline:
                del self.pending[gate_id]
                replies.append((addr,dict(v='nav-exec/1',id=rid,ok=False,error='gate_result_unknown')))
        return replies

    def finish(self,payload,now_ns):
        if not isinstance(payload,dict):return []
        item=self.pending.get(payload.get('id'))
        if item is None:return []
        deadline,addr,rid=item
        if now_ns>=deadline:return self.expire(now_ns)
        del self.pending[payload['id']]
        state=payload.get('state')
        try:
            if not isinstance(state,dict) or state.get('backend_instance')!=self.journal.backend_instance:raise ValueError('gate identity mismatch')
            self.journal.observe_gate(state)
            if type(payload.get('ok')) is not bool:raise ValueError('invalid gate result')
        except (ValueError,TypeError,KeyError):
            return [(addr,dict(v='nav-exec/1',id=rid,ok=False,error='gate_result_unknown'))]
        return [(addr,dict(v='nav-exec/1',id=rid,ok=payload['ok'],value=payload.get('value'),state=state))]
