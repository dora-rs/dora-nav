import pytest
from . import faults


def test_deadline_not_overwritten_by_later_revoke_or_input_closed():
    events=[dict(kind='gate_state',at_ns=11,payload=dict(execution=dict(armed=False,reason='lease_expired'))),
            dict(kind='authority_transition',at_ns=12,mechanism='revoke'),dict(kind='lifecycle',at_ns=13,event_type='INPUT_CLOSED')]
    assert faults.watchdog_observations(events,10)==[dict(actor='gate',mechanism='lease_deadline',at_ns=11)]


def test_paused_layer_cannot_prove_its_own_watchdog():
    assert faults.select_watchdog([dict(actor='gate',mechanism='lease_deadline',at_ns=11)],'gate') is None
    expected=dict(actor='navcmd',mechanism='gate_state_stale',at_ns=12)
    assert faults.select_watchdog([expected],'gate')==expected


def test_retired_target_probe_stays_valid_but_preserves_old_identity():
    old=dict(task_id='old',backend_goal_id='goal',control_epoch='2',hard_deadline_ns='10000',sequence='5',valid_until_ns='12')
    probe=faults.retired_target_probe(old,100,500)
    assert probe['valid_until_ns']=='600' and probe['task_id']=='old' and probe['hard_deadline_ns']=='10000'
    assert old['valid_until_ns']=='12'
    with pytest.raises(ValueError):faults.retired_target_probe(old,10001,500)
