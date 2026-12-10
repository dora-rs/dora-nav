"""Real relay, C++ gate and Hunter runtime; virtual messages, never devices."""
import copy
import os
import pytest
# tools/sdk/build_execution_v2_tests.sh (stage 11) builds gate_probe, pins the inputs in a manifest and runs this module
# with DORA_EXEC_V2_MANIFEST set; a plain pytest run of the tree has none of them (an empty variable counts as unset).
if not os.environ.get('DORA_EXEC_V2_MANIFEST'):
    pytest.skip('run by tools/sdk/build_execution_v2_tests.sh --stage 11 (DORA_EXEC_V2_MANIFEST not set)',allow_module_level=True)
from composed import Composed
from finalize_manifest import validate

@pytest.fixture(scope="session",autouse=True)
def pinned_inputs():
    validate()

@pytest.fixture
def system():
    with Composed() as s:
        s.start()
        yield s

def test_full_cycle_and_next_task(system):
    s=system
    assert s.relay.ready and not s.state['armed']
    fence=s.fence('initial')
    assert not s.evidence(fence)['ok']
    s.advance(4)
    assert s.evidence(fence)['ok']
    s.arm(fence)
    s.motion('first')
    assert s.nonzero_sends
    f=s.fence('retire-first',kind='retire',goal='first')
    assert not s.evidence(f)['ok']
    s.advance(4)
    assert s.evidence(f)['ok']
    s.motion('second')
    assert s.nonzero_sends[-1]['epoch']==s.state['control_epoch']

@pytest.mark.parametrize('phase',['install','activate'])
def test_partial_source_startup_retransmission(phase):
    with Composed(drop_startup=phase) as s:
        s.start()
        assert s.relay.ready
        assert s.dropped
        assert not s.nonzero_sends

@pytest.mark.parametrize('node',['navcmd','cmd_gate','chassis','imu'])
def test_restart_never_hot_rebinds(system,node):
    s=system;f=s.fence('initial');s.advance(4);s.arm(f);s.motion('moving')
    before=len(s.nonzero_sends)
    s.restart(node);s.advance(12)
    assert not s.state['armed']
    assert len(s.nonzero_sends)==before

@pytest.mark.parametrize('bad',['stale','mode','invalid','rollback'])
def test_bad_feedback_or_clock_withdraws(system,bad):
    s=system;f=s.fence('initial');s.advance(4);s.arm(f);s.motion('moving')
    s.bad_feedback(bad)
    assert not s.state['armed']


def test_lost_ack_retry_and_superseding_fence(system):
    s=system;a=s.fence('A');s.advance(4)
    request=copy.deepcopy(a['ack']['request'])
    again=s.rpc('revoke',request)
    assert again['value']==a['ack']
    b=s.fence('B');old=s.evidence(a)
    assert old['error']=='FENCE_SUPERSEDED'
    assert s.rpc('revoke',request)['error']=='FENCE_SUPERSEDED'
    c=s.fence('C');s.advance(4)
    assert s.evidence(c)['ok'] and not s.evidence(b)['ok']


def test_stop_crosses_pending_arm(system):
    s=system;f=s.fence('initial');s.advance(4)
    s.begin_arm(f);assert not s.state['armed']
    s.fence('interleaving-stop');s.advance(4)
    assert not s.state['armed'] and not s.nonzero_sends


def test_duplicate_conflicting_operation_is_negative(system):
    s=system;f=s.fence('same');bad=copy.deepcopy(f['ack']['request']);bad['stop_revision']='1'
    assert not s.rpc('revoke',bad)['ok']
    assert not s.state['armed']


def test_pre_fence_delayed_samples_cannot_release(system):
    s=system;old=copy.deepcopy(s.last_feedback);f=s.fence('barrier')
    s.inject_feedback(old)
    assert not s.evidence(f)['ok']


def test_slow_system_cannot_hide_motion(system):
    s=system;f=s.fence('barrier');s.advance(2)
    s.inject_motion_observation()
    assert not s.evidence(f)['ok']


def test_send_boundary_rechecks_retirement(system):
    s=system;f=s.fence('initial');s.advance(4);s.arm(f)
    s.defer_send=True;s.motion('queued');before=len(s.nonzero_sends)
    s.fence('retire-queued',kind='retire',goal='queued')
    s.flush_deferred()
    assert len(s.nonzero_sends)==before


def test_foreign_resource_cannot_revoke_or_authorize(system):
    s=system;f=s.fence('initial');p=copy.deepcopy(f['ack']['request']);p['binding']['resource']='other';p['operation_id']='foreign'
    assert not s.rpc('revoke',p)['ok']
    assert s.state['control_epoch']=='1'


def test_lost_fence_reply_retry_keeps_first_ack(system):
    s=system
    p=dict(binding=s.relay.binding,simulated=True,kind='revoke',operation_id='lost',control_epoch=s.state['control_epoch'],stop_revision='0')
    rid=s.begin('revoke',p);first=s.finish(rid)  # network discards this reply
    s.advance(3)
    retry=s.rpc('revoke',p)
    assert retry['value']==first['value']


def test_gate_capacity_is_negative_and_never_evicts_authority():
    with Composed(profile_patch=lambda p:p['gate'].update(max_records=5)) as s:
        s.start()
        for i in range(8):
            reply=s.rpc('revoke',dict(binding=s.relay.binding,simulated=True,kind='revoke',operation_id='fill-'+str(i),control_epoch=s.state['control_epoch'],stop_revision='0'))
            if not reply['ok']:break
        assert not reply['ok']
        assert not s.state['armed'] and not s.nonzero_sends


def test_journal_tombstone_capacity_stops_instead_of_forgetting(system):
    s=system;s.journal.max_goals=1
    s.fence('retire-one',kind='retire',goal='one')
    reply=s.rpc('retire',dict(binding=s.relay.binding,simulated=True,kind='retire',operation_id='retire-two',control_epoch=s.state['control_epoch'],task_id='task-two',backend_goal_id='two'))
    assert not reply['ok'] and s.relay.failed
    assert not s.state['armed']


def test_two_independent_resources_do_not_share_fence_context():
    with Composed() as a,Composed() as b:
        a.start();b.start();fa=a.fence('same-operation');fb=b.fence('same-operation');a.advance(4);b.advance(4)
        assert a.evidence(fa)['ok'] and b.evidence(fb)['ok']
        assert not a.evidence(fb)['ok'] and not b.evidence(fa)['ok']


def test_manifest_rejects_changed_fixture():
    from pathlib import Path
    manifest=validate()
    path=next(Path(p) for p in manifest['files'] if p.endswith('rendered-overlay.json'))
    original=path.read_bytes()
    try:
        path.write_bytes(original+b' ')
        with pytest.raises(ValueError,match='hash mismatch'):validate()
    finally:path.write_bytes(original)
    validate()


@pytest.mark.parametrize('silent_node',['gateway','navcmd','cmd_gate','chassis'])
def test_silent_process_loss_expires_without_a_shutdown_message(system,silent_node):
    s=system;f=s.fence('initial');s.advance(4);s.arm(f);s.motion('moving')
    before=len(s.nonzero_sends);before_sent=len(s.sent)
    # No close(), revoke, stop or synthetic acknowledgement from the dead peer.
    # Gateway is already silent after its one pulse; other processes lose ticks
    # and their outgoing edges while surviving local supervision continues.
    s.blocked.add(silent_node);s.advance(40)
    assert len(s.nonzero_sends)==before
    if silent_node=='cmd_gate':
        driver=s.driver.ask(dict(op='tick',now=s.now))
        assert driver['authorization']['state']=='disarmed'
        assert any(x['id']==0x111 and not x['nonzero'] for x in s.sent[before_sent:])
    else:assert not s.state['armed']


@pytest.mark.parametrize('hop',['command','feedback'])
def test_pending_fence_retry_recovers_each_lost_hop(system,hop):
    s=system;setattr(s,'drop_'+hop,'lost-hop')
    request=dict(binding=s.relay.binding,simulated=True,kind='revoke',operation_id='lost-hop',control_epoch=s.state['control_epoch'],stop_revision='0')
    first=s.begin('revoke',request)
    assert first not in s.replies and s.lost==[(hop,'lost-hop')]
    retry=s.finish(s.begin('revoke',request));original=s.finish(first)
    assert retry['ok'] and retry['value']==original['value']
    assert s.rpc('revoke',request)['value']==original['value']
    f=dict(ack=retry['value'],receipt_ns=str(s.now),receipt_boot_id=s.boot_id)
    assert not s.evidence(f)['ok'];s.advance(4);assert s.evidence(f)['ok']


def test_fresh_old_goal_retirement_preserves_successor(system):
    s=system;f=s.fence('initial');s.advance(4);s.arm(f);s.motion('A')
    a=s.fence('retire-A',kind='retire',goal='A');s.advance(4);s.motion('B')
    request=dict(a['ack']['request'],operation_id='another-retire-A')
    before=s.state['fence_seq'];reply=s.rpc('retire',request)
    assert not reply['ok'] and reply['error']=='STALE_TARGET'
    assert s.state['armed'] and s.state['reason']=='lease' and s.state['fence_seq']==before

def test_sdk_cancel_retires_first_and_the_legacy_cancel_only_cleans_up_the_planner(system):
    # Orin P4A shakedown old_task_after_successor; user decision 2026-12-04: a /2 cancel stays
    # armed. The coordinator's durable retire goes first; the legacy cancel that follows must
    # not create a gate-owned fence (that superseded the retire and latched the resource).
    s=system;f=s.fence('initial');s.advance(4);s.arm(f)
    s.dispatch('A');s.motion('A');assert s.nonzero_sends
    r=s.fence('retire-A',kind='retire',goal='A')
    assert [c['reason'] for c in s.planner_cancels if c['goal_id']=='A']==['execution_fence']
    before=s.state['fence_seq']
    assert s.legacy_cancel('A')['ok']
    assert s.planner_cancels[-1]==dict(goal_id='A',execution=s.contexts['A'],reason='user')
    assert s.state['fence_seq']==before and s.state['armed'] and s.state['control_epoch']==s.contexts['A']['control_epoch']
    resend=s.rpc('retire',r['ack']['request'])
    assert resend['ok'] and resend['value']==r['ack'],resend
    s.advance(4);assert s.evidence(r)['ok']
    s.dispatch('B');s.motion('B')
    assert s.nonzero_sends[-1]['epoch']==s.state['control_epoch']==s.contexts['A']['control_epoch']

def test_newer_fence_answers_a_pending_fence_through_the_relay(system):
    # Orin P4B shakedown 9 relocalization_reset: a retire pending at the gate was crossed by a concurrent revoke and
    # never answered; the gateway timed out on it and its health hold for that fence never cleared.
    s=system;f=s.fence('initial');s.advance(4);s.arm(f);s.drop_command='pending-retire'
    retire=dict(binding=s.relay.binding,simulated=True,kind='retire',operation_id='pending-retire',control_epoch=s.state['control_epoch'],task_id='task-A',backend_goal_id='A')
    first=s.begin('retire',retire)
    assert first not in s.replies and s.lost==[('command','pending-retire')]
    revoke=dict(binding=s.relay.binding,simulated=True,kind='revoke',operation_id='crossing-revoke',control_epoch=s.state['control_epoch'],stop_revision='0')
    second=s.begin('revoke',revoke)
    old=s.finish(first)
    assert not old['ok'] and old['error']=='FENCE_SUPERSEDED',old
    assert old['value']['requested_operation_id']=='pending-retire' and old['value']['current_operation_id']=='crossing-revoke'
    new=s.finish(second)
    assert new['ok'] and new['value']['request']==revoke
