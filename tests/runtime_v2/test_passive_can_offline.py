"""CAN observations are files/link metadata only: never open a CAN socket."""
from pathlib import Path
import pytest


def links(kind='can',name='bus'):
    return [dict(ifindex=7,ifname=name,link_type='can',linkinfo=dict(info_kind=kind))]


def fixture(tmp_path,name='bus',receiver=None):
    proc=tmp_path/'proc';sys=tmp_path/'sys';(proc/'net/can').mkdir(parents=True)
    p=sys/name;(p/'statistics').mkdir(parents=True)
    for k,v in [('type','280'),('ifindex','7'),('statistics/rx_packets','10'),('statistics/tx_packets','2')]: (p/k).write_text(v)
    for kind in ('all','eff','err','fil','inv','sff'):
        text=f"\nreceive list 'rx_{kind}':\n  ({name}: no entry)\n"
        if receiver==kind:text=f"\nreceive list 'rx_{kind}':\n  device can_id can_mask function userdata matches ident\n  {name} 211 800007ff 0 0 0 raw\n"
        (proc/'net/can'/('rcvlist_'+kind)).write_text(text)
    return proc,sys


@pytest.mark.parametrize('kind',['all','eff','err','fil','inv','sff'])
def test_any_physical_receiver_refuses_even_without_traffic(tmp_path,kind):
    from .passive_can import CanMonitor
    proc,sys=fixture(tmp_path,receiver=kind)
    m=CanMonitor(proc,sys,link_reader=lambda:links(),sleep=lambda _:None)
    evidence,reasons=m.inspect()
    assert any('CAN receiver' in r for r in reasons)
    assert evidence['receivers'][0]['device']=='bus'


def test_idle_nonzero_lifetime_counts_are_not_traffic(tmp_path):
    from .passive_can import CanMonitor
    proc,sys=fixture(tmp_path);m=CanMonitor(proc,sys,link_reader=lambda:links(),sleep=lambda _:None)
    evidence,reasons=m.inspect()
    assert not reasons and evidence['delta']['bus']==dict(rx=0,tx=0)
    (sys/'bus/statistics/tx_packets').write_text('3')
    assert any('CAN traffic' in r for r in m.inspect()[1])
    # Once observed, activity cannot disappear between the initial checks and spawn.
    assert m.inspect()[1]


def test_renamed_physical_vcan_is_not_exempt_and_real_vcan_is(tmp_path):
    from .passive_can import CanMonitor
    proc,sys=fixture(tmp_path,name='vcan0',receiver='fil')
    m=CanMonitor(proc,sys,link_reader=lambda:links(name='vcan0'),sleep=lambda _:None)
    assert m.inspect()[1]
    m=CanMonitor(proc,sys,link_reader=lambda:links('vcan','vcan0'),sleep=lambda _:None)
    assert not m.inspect()[1]


@pytest.mark.parametrize('change',['missing_list','malformed_list','any','unknown_device','counter_reset','missing_kind','missing_interface'])
def test_unknown_or_all_interface_can_evidence_refuses(tmp_path,change):
    from .passive_can import CanMonitor
    proc,sys=fixture(tmp_path);info=links()
    m=CanMonitor(proc,sys,link_reader=lambda:info,sleep=lambda _:None)
    assert not m.inspect()[1]
    p=proc/'net/can/rcvlist_fil'
    if change=='missing_list':p.unlink()
    elif change=='malformed_list':p.write_text('not a receive list')
    elif change in ('any','unknown_device'):
        p.write_text("receive list 'rx_fil':\n device can_id can_mask function userdata matches ident\n "+('any' if change=='any' else 'other')+' 211 800007ff 0 0 0 raw\n')
    elif change=='counter_reset':(sys/'bus/statistics/rx_packets').write_text('0')
    elif change=='missing_kind':info[0]['linkinfo']={}
    elif change=='missing_interface':info.clear()
    assert m.inspect()[1]
