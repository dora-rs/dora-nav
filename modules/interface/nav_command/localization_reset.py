"""One bounded, explicitly bound authority for localization reset ordering."""
import copy
import json
import math
from execution_journal import ident, uint


def reset_ref(value):
    if not isinstance(value, dict) or set(value) != {"source_id", "source_instance", "seq"}:
        raise ValueError("invalid reset identity")
    ident(value["source_id"]);ident(value["source_instance"]);uint(value["seq"])
    return copy.deepcopy(value)


def check_pose(value):
    try:
        if value["header"]["frame_id"] != "map":raise ValueError("reset frame")
        p, q = value["pose"]["position"], value["pose"]["orientation"]
        values = [p[k] for k in ("x","y","z")] + [q[k] for k in ("x","y","z","w")]
        if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in values):raise ValueError("reset pose")
        if abs(sum(q[k]**2 for k in ("x","y","z","w"))-1)>1e-5:raise ValueError("reset quaternion")
        json.dumps(value,allow_nan=False)
    except (KeyError,TypeError,OverflowError) as e:raise ValueError("reset pose") from e


class LocalizationResetSequencer:
    def __init__(self, source_id, source_instance, bindings, *, max_requests=1024):
        self.source_id=ident(source_id);self.source_instance=ident(source_instance)
        self.bindings=dict(bindings);self.max_requests=max_requests
        self.current=None;self._records={};self._broadcast=None;self._seq=0;self._high_water={}

    def accept_manual(self, request_ref, pose):
        return self._accept(request_ref,None,pose,False)

    def accept_proposal(self, request_ref, base_reset_ref, pose):
        return self._accept(request_ref,reset_ref(base_reset_ref),pose,True)

    def _accept(self, request, base, pose, proposal):
        request=reset_ref(request);check_pose(pose)
        if self.bindings.get(request["source_id"]) != request["source_instance"]:raise ValueError("unbound reset producer")
        key=(request["source_id"],request["source_instance"],request["seq"])
        content=json.dumps(dict(base=base,pose=pose,proposal=proposal),sort_keys=True,allow_nan=False)
        if key in self._records:
            previous,canonical=self._records[key]
            if previous != content:raise ValueError("conflicting reset request")
            return copy.deepcopy(canonical)
        producer=key[:2]
        if uint(request["seq"])<=self._high_water.get(producer,-1):raise ValueError("reordered reset request")
        if proposal and (self.current is None or base != self.current):raise ValueError("stale automatic reset")
        if len(self._records)>=self.max_requests or self._seq==(1<<64)-1:raise ValueError("reset capacity exhausted")
        self._high_water[producer]=uint(request["seq"])
        self._seq+=1
        canonical=copy.deepcopy(pose)
        canonical["reset_ref"]=dict(source_id=self.source_id,source_instance=self.source_instance,seq=str(self._seq))
        self.current=copy.deepcopy(canonical["reset_ref"])
        self._records[key]=(content,copy.deepcopy(canonical));self._broadcast=copy.deepcopy(canonical)
        return canonical

    def take_broadcast(self):
        value=self._broadcast;self._broadcast=None;return value
