import pytest
from localization_reset import LocalizationResetSequencer

def request(source="operator", instance="o1", seq=1):
    return dict(source_id=source,source_instance=instance,seq=str(seq))
def sequencer():
    return LocalizationResetSequencer("navcmd","n1",{"operator":"o1","refine":"r1"},max_requests=3)
def pose(x=0):
    return dict(header=dict(timestamp=0,frame_id="map"),pose=dict(position=dict(x=x,y=0,z=0),orientation=dict(x=0,y=0,z=0,w=1)))
def test_stale_automatic_proposal_after_manual():
    s=sequencer();a=s.accept_manual(request(),pose());s.accept_manual(request(seq=2),pose(1))
    with pytest.raises(ValueError):s.accept_proposal(request("refine","r1"),a["reset_ref"],pose())
def test_duplicate_does_not_reset_again():
    s=sequencer();a=s.accept_manual(request(),pose());assert s.take_broadcast() == a
    assert s.accept_manual(request(),pose()) == a;assert s.take_broadcast() is None
    with pytest.raises(ValueError):s.accept_manual(request(),pose(2))
def test_producer_restart_requires_binding():
    s=sequencer()
    with pytest.raises(ValueError):s.accept_manual(request(instance="other"),pose())
def test_capacity_rejects_without_eviction():
    s=sequencer()
    for seq in range(1,4):s.accept_manual(request(seq=seq),pose())
    with pytest.raises(ValueError):s.accept_manual(request(seq=4),pose())
    assert s.accept_manual(request(),pose())["reset_ref"]["seq"] == "1"
def test_execution_manual_reset_is_canonical_and_idempotent():
    import json
    from nav_command import handle, OPERATOR, APP
    s=sequencer();raw=json.dumps(dict(cmd="initialpose",x=1,y=2,yaw=0,request_ref=request()))
    outputs,reply=handle(raw,OPERATOR,None,0,execution_mode=True,localization_resets=s)
    assert reply["ok"] and outputs[0][0]=="initialpose";assert outputs[0][1]["reset_ref"]["seq"]=="1"
    outputs,reply=handle(raw,OPERATOR,None,0,execution_mode=True,localization_resets=s)
    assert reply["ok"] and outputs==[]
    assert not handle(raw,APP,None,0,execution_mode=True,localization_resets=s)[1]["ok"]
def test_delayed_unseen_manual_request_does_not_replace_newer_reset():
    s=sequencer();s.accept_manual(request(seq=3),pose())
    with pytest.raises(ValueError):s.accept_manual(request(seq=2),pose(1))
