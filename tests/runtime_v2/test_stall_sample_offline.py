"""Startup-stall native sample (Orin P4A shakedowns 4 and 6). No graph is launched here."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path
import pytest
from . import isolation as iso
from . import stall_sample as ss

LOG='''19:44:46 DEBUG  navcmd: spawner spawned node with pid 41
19:44:46 DEBUG  \x1b[32mcmd_gate\x1b[0m: spawner spawned node with pid 42
19:44:46 INFO   cmd_gate: daemon node is ready
19:44:47 INFO   [dora]: daemon all nodes are ready, starting
'''


def test_stalled_nodes_are_spawned_nodes_that_never_became_ready():
    assert ss.stalled_nodes(LOG)=={'navcmd':41}


def test_maps_parse_and_only_executable_file_mappings_resolve():
    maps=ss.parse_maps('1000-2000 r-xp 00000000 00:00 1 /lib/a.so\n'
                       '2000-3000 rw-p 00001000 00:00 1 /lib/a.so\n'
                       '3000-4000 r-xp 00000000 00:00 0 [vdso]\n'
                       '7000-9000 rw-p 00000000 00:00 0 [stack]\n')
    assert ss.executable_file(maps,0x1800)==(0x1000,0,'/lib/a.so')
    assert ss.executable_file(maps,0x2800) is None and ss.executable_file(maps,0x3800) is None


def test_stack_scan_keeps_words_that_point_into_code_in_stack_order():
    maps=ss.parse_maps('1000-2000 r-xp 00000000 00:00 1 /lib/a.so\n7000-9000 rw-p 00000000 00:00 0 [stack]\n')
    words=[0x1234,0x5,0x1ffc,0x2000,0x1010]
    memory=b''.join(w.to_bytes(8,'little') for w in words)
    seen=[]
    def read(address,size):seen.append((address,size));return memory[:size]
    assert ss.scan_stack(read,0x8000,maps,limit=2)==[0x1234,0x1ffc]
    assert seen==[(0x8000,0x1000)]  # bounded by the end of the stack mapping


def test_symbols_resolve_through_the_load_segment_and_return_address():
    nm='0000000000001000 T start\n0000000000001100 t inner::{closure#0}\n0000000000002000 D data\n'
    readelf='  LOAD 0x000000 0x0000000000010000 0x0000000000010000 0x2000 0x2000 R E 0x10000\n'
    symbols=ss.Symbols.from_text(nm,readelf)
    # mapped at 0x7000 from file offset 0; the segment's vaddr is offset+0x10000
    assert symbols.vaddr(0x7000,0,0x7104)==0x10104
    symbols=ss.Symbols.from_text(nm,'  LOAD 0x000000 0x0000000000000000 0x0000000000000000 0x2000 0x2000 R E 0x10000\n')
    # a scanned word is a return address: name its call site, one aarch64 instruction back
    assert symbols.name(0x1104)=='inner::{closure#0}+0x0' and symbols.name(0x1100)=='start+0xfc'
    assert symbols.name(0x1100,call=False)=='inner::{closure#0}+0x0' and symbols.name(0x0fff)=='?'
    assert symbols.name(0x2004)=='inner::{closure#0}+0xf00'  # data symbols are not code


def test_syscall_line_gives_stack_and_program_counter():
    assert ss.registers('98 0xffff 0x80 0x0 0x0 0x0 0x0 0xfff0 0xabc')==(0xfff0,0xabc)
    assert ss.registers('-1 0xfff0 0xabc')==(0xfff0,0xabc)
    assert ss.registers('running') is None


def _sleeping_grandchild():
    child=subprocess.Popen([sys.executable,'-c','import subprocess,sys,time;p=subprocess.Popen([sys.executable,"-c","import time;time.sleep(30)"]);print(p.pid,flush=True);p.wait()'],stdout=subprocess.PIPE,start_new_session=True)
    pid=int(child.stdout.readline());time.sleep(.3)
    return child,pid


def test_sample_reads_a_live_descendant_without_stopping_it(tmp_path):
    child,pid=_sleeping_grandchild()
    try:
        graph=tmp_path/'graph';(graph/'processes').mkdir(parents=True)
        (graph/'processes/dora.log').write_text(f'1 DEBUG  navcmd: spawner spawned node with pid {pid}\n')
        identity=iso.read_identity(pid)
        report=ss.sample_startup_stall({pid:identity},graph,tmp_path/'out')
        written=json.loads((tmp_path/'out/startup-stall.json').read_text())
        assert written==report and report['stalled_nodes']=={'navcmd':pid}
        sample=report['processes'][0]
        assert sample['node']=='navcmd' and sample['pid']==pid and sample['threads']
        main=sample['threads'][0]
        assert main['tid']==pid and main['state']=='S' and main['wchan'] and main['syscall'].split()[0].isdigit()
        assert main['frames'] and all(isinstance(f,str) for f in main['frames'])
        assert iso.task_state(identity)=='S'  # still running, not stopped
    finally:
        os.kill(pid,9);child.wait(timeout=5)


def test_sample_skips_a_pid_that_is_not_owned_or_was_reused(tmp_path):
    graph=tmp_path/'graph';(graph/'processes').mkdir(parents=True)
    (graph/'processes/dora.log').write_text(f'1 DEBUG  navcmd: spawner spawned node with pid {os.getpid()}\n'
                                            '1 DEBUG  hdl: spawner spawned node with pid 999999999\n')
    other=iso.ProcessIdentity(os.getpid(),1,1,'x',('x',),1)
    report=ss.sample_startup_stall({os.getpid():other},graph,tmp_path)
    assert report['processes']==[] and len(report['errors'])==2


def test_sample_never_raises_and_records_why(tmp_path,monkeypatch):
    report=ss.sample_startup_stall({},tmp_path/'missing',tmp_path/'out')
    assert report['errors'] and (tmp_path/'out/startup-stall.json').is_file()


def test_sample_file_is_not_read_as_trace_evidence(tmp_path):
    from .evidence import events_at
    graph=tmp_path/'graph';(graph/'processes').mkdir(parents=True)
    (graph/'processes/dora.log').write_text('')
    ss.sample_startup_stall({},graph,graph)
    assert list(events_at(graph))==[]


def test_runner_samples_before_the_startup_barrier_error_propagates(tmp_path,monkeypatch):
    from . import run
    case=run.RuntimeCase();calls=[]
    class Owner:owned={7:'identity'}
    class Prepared:yaml=tmp_path/'dataflow.yaml';overlay={'manifest_sha256':'m'}
    owner=Owner();owner.config={'run_id':'r'}
    def until(timeout,action):raise TimeoutError('barrier deadline: source challenge not yet recorded')
    monkeypatch.setattr(case,'until',until)
    monkeypatch.setattr(ss,'sample_startup_stall',lambda owned,graph,out:calls.append((owned,graph,out)) or {})
    with pytest.raises(TimeoutError,match='source challenge'):case.await_challenge(Prepared,owner)
    assert calls==[({7:'identity'},tmp_path,tmp_path)]


def test_runner_does_not_sample_when_the_challenge_arrives(tmp_path,monkeypatch):
    from . import run
    case=run.RuntimeCase()
    class Owner:owned={}
    class Prepared:yaml=tmp_path/'dataflow.yaml';overlay={'manifest_sha256':'m'}
    owner=Owner();owner.config={'run_id':'r'}
    monkeypatch.setattr(case,'until',lambda timeout,action:{'graph_id':'g'})
    monkeypatch.setattr(ss,'sample_startup_stall',lambda *a:pytest.fail('sampled a healthy start'))
    assert case.await_challenge(Prepared,owner)=={'graph_id':'g'}
