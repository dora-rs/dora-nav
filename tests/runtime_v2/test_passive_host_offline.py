"""Synthetic proc/sys fixtures: no device sockets, graph, or host signals."""
import os
from pathlib import Path
import pytest
from . import isolation as iso


@pytest.fixture
def proc(tmp_path,monkeypatch):
    root=tmp_path/'proc';root.mkdir();(root/'loadavg').write_text('1 2 3 1/1 5\n');(root/'net').mkdir()
    for name in ('udp','udp6','tcp','tcp6'):(root/'net'/name).write_text('header\n')
    monkeypatch.setattr(iso,'inspect_can',lambda:({},()),raising=False)
    return root


def process(root,pid,*,ppid=1,start=17,command=b'/usr/bin/worker\0'):
    folder=root/str(pid);folder.mkdir()
    fields=['S',str(ppid),str(ppid)]+['0']*16+[str(start)]
    (folder/'stat').write_text(f'{pid} (worker) '+ ' '.join(fields))
    (folder/'cmdline').write_bytes(command)
    (folder/'exe').symlink_to('/usr/bin/worker');(folder/'fd').mkdir()
    return folder


def udp(root,rows):
    (root/'net/udp').write_text('header\n'+''.join(f'0: 0100007F:{port:04X} 00000000:0000 07 0:0 0:0 0 {os.geteuid()} 0 {inode}\n' for port,inode in rows))


def test_unrelated_exe_and_fd_permissions_are_not_host_requirements(proc,monkeypatch):
    folder=process(proc,1)
    real_readlink=os.readlink;real_iterdir=Path.iterdir
    def readlink(path,*a,**kw):
        if Path(path)==folder/'exe':raise PermissionError('other user')
        return real_readlink(path,*a,**kw)
    def iterdir(path):
        if path==folder/'fd':raise PermissionError('other user')
        return real_iterdir(path)
    monkeypatch.setattr(os,'readlink',readlink);monkeypatch.setattr(Path,'iterdir',iterdir)
    udp(proc,[(12001,123)])
    snapshot=iso.inspect_host(proc)
    assert snapshot.complete,snapshot.errors
    assert len(snapshot.processes)==1 and 12001 in snapshot.ports


def test_public_cmdline_unreadable_still_blocks(proc,monkeypatch):
    folder=process(proc,1);original=Path.read_bytes
    def read(path):
        if path==folder/'cmdline':raise PermissionError('unknown')
        return original(path)
    monkeypatch.setattr(Path,'read_bytes',read)
    snapshot=iso.inspect_host(proc)
    assert not snapshot.complete and any('pid 1' in e for e in snapshot.errors)


def test_owned_listener_requires_every_socket_inode(proc):
    folder=process(proc,22);(folder/'fd/4').symlink_to('socket:[123]')
    identity=iso.read_identity(22,proc)
    udp(proc,[(12001,123)])
    snapshot=iso.inspect_listeners((identity,),proc)
    assert snapshot.complete and snapshot.ports[12001]==(22,)
    udp(proc,[(12001,123),(12001,456)])
    assert iso.inspect_listeners((identity,),proc).ports[12001]!= (22,)


def test_missing_owned_fd_or_reused_pid_cannot_attest_listener(proc,monkeypatch):
    folder=process(proc,22);identity=iso.read_identity(22,proc)
    udp(proc,[(12001,123)]);(folder/'fd/4').symlink_to('socket:[123]')
    (folder/'stat').write_text((folder/'stat').read_text().rsplit(' ',1)[0]+' 99')
    snapshot=iso.inspect_listeners((identity,),proc)
    assert not snapshot.complete


def test_children_need_full_parent_and_child_identity(proc,tmp_path,monkeypatch):
    parent=process(proc,22);child=process(proc,23,ppid=22)
    owner=iso.OwnedRun(tmp_path/'run',{},{});owner.owned[22]=iso.read_identity(22,proc)
    real_read=iso.read_identity;monkeypatch.setattr(iso,'read_identity',lambda pid,*args:real_read(pid,proc))
    owner.capture_children(iso.inspect_host(proc))
    assert owner.owned[23].exe=='/usr/bin/worker'
    # A reused parent must not grant ownership to its new child.
    process(proc,24,ppid=22)
    (parent/'stat').write_text((parent/'stat').read_text().rsplit(' ',1)[0]+' 99')
    owner.capture_children(iso.inspect_host(proc))
    assert 24 not in owner.owned


def test_other_uid_robot_is_detected_without_private_proc_reads(proc):
    process(proc,1,command=b'python3\0/opt/robot/chassis.py\0')
    snapshot=iso.inspect_host(proc)
    assert snapshot.complete
    assert any('robot/Dora process: 1' in r for r in iso.host_reasons(snapshot))


def test_socket_uid_and_owned_fd_read_are_mandatory(proc,monkeypatch):
    folder=process(proc,22);identity=iso.read_identity(22,proc)
    (folder/'fd/4').symlink_to('socket:[123]');udp(proc,[(12001,123)])
    p=proc/'net/udp';p.write_text(p.read_text().replace(f' {os.geteuid()} 0 123',f' {os.geteuid()+1} 0 123'))
    assert iso.inspect_listeners((identity,),proc).ports[12001]!= (22,)
    original=Path.iterdir
    def denied(path):
        if path==folder/'fd':raise PermissionError('owned fd unknown')
        return original(path)
    monkeypatch.setattr(Path,'iterdir',denied)
    assert not iso.inspect_listeners((identity,),proc).complete


def test_owned_identity_disappearing_during_readlink(proc,monkeypatch):
    folder=process(proc,22)
    original=os.readlink
    def exited(path,*args,**kwargs):
        if Path(path)==folder/'exe':
            stat=folder/'stat'
            stat.write_text(stat.read_text().replace(') S ',') Z ',1))
            raise ProcessLookupError('process exited')
        return original(path,*args,**kwargs)
    monkeypatch.setattr(os,'readlink',exited)
    assert iso.read_identity(22,proc) is None


def test_udp_attestation_checks_both_families_without_reading_tcp(proc):
    folder=process(proc,22)
    (folder/'fd/4').symlink_to('socket:[123]')
    identity=iso.read_identity(22,proc)
    udp(proc,[(12001,123)])
    (proc/'net/tcp').unlink()  # irrelevant to a UDP destination
    proof=iso.inspect_listeners((identity,),proc,udp_only=True)
    assert proof.complete and proof.ports[12001]==(22,)
    (proc/'net/udp6').write_text((proc/'net/udp').read_text().replace('123\n','456\n'))
    assert iso.inspect_listeners((identity,),proc,udp_only=True).ports[12001]!= (22,)


def exiting(root,pid,*,state='R',flags=0x400004,start=17):
    # An empty cmdline from a live task is a transient /proc window: do_exit sets
    # PF_EXITING and drops the address space before the zombie state, and execve
    # installs the new address space before its argument area exists.
    folder=process(root,pid,start=start,command=b'')
    fields=[state,'1','1','0','0','0',str(flags)]+['0']*12+[str(start)]
    (folder/'stat').write_text(f'{pid} (worker) '+' '.join(fields))
    return folder


def test_exiting_process_is_excused_only_after_proc_confirms_exit(proc,monkeypatch):
    folder=exiting(proc,31);polls=[]
    def sleep(seconds):
        polls.append(seconds)
        if len(polls)==2:(folder/'stat').write_text((folder/'stat').read_text().replace(') R ',') Z ',1))
    monkeypatch.setattr(iso.time,'sleep',sleep)
    snapshot=iso.inspect_host(proc)
    assert snapshot.complete,snapshot.errors
    assert all(p.pid!=31 for p in snapshot.processes) and len(polls)==2


def test_exiting_process_withdrawn_from_proc_is_excused(proc,monkeypatch):
    import shutil
    folder=exiting(proc,32)
    monkeypatch.setattr(iso.time,'sleep',lambda s:shutil.rmtree(folder))
    assert iso.read_public_identity(32,proc) is None


def test_exec_window_reports_the_new_program_not_an_exemption(proc,monkeypatch):
    folder=exiting(proc,35,flags=0)
    monkeypatch.setattr(iso.time,'sleep',lambda s:(folder/'cmdline').write_bytes(b'/opt/x/cmd_gate_dora_node\0cfg.json\0'))
    identity=iso.read_public_identity(35,proc)
    assert identity.pid==35 and identity.argv==('/opt/x/cmd_gate_dora_node','cfg.json')


def test_pid_reused_during_confirmation_is_not_attributed(proc,monkeypatch):
    folder=exiting(proc,36)
    def reuse(seconds):
        exiting_stat=(folder/'stat').read_text()
        (folder/'stat').write_text(exiting_stat.replace(' 17',' 99').replace(') R ',') S ',1))
        (folder/'cmdline').write_bytes(b'/usr/bin/other\0')
    monkeypatch.setattr(iso.time,'sleep',reuse)
    assert iso.read_public_identity(36,proc) is None  # original task is gone; the newcomer is a later process


@pytest.mark.parametrize('flags',[0x400004,0])
def test_empty_cmdline_that_persists_still_blocks(proc,monkeypatch,flags):
    exiting(proc,33,flags=flags);polls=[]
    monkeypatch.setattr(iso.time,'sleep',polls.append)
    snapshot=iso.inspect_host(proc)
    assert not snapshot.complete and any('pid 33' in e for e in snapshot.errors)
    assert 0<sum(polls)<=0.2  # bounded confirmation, then fail closed


# Orin P4A shakedown 3 (reverse, kill_gate): monitor_host's owned-listener pass re-read an
# owned gateway / node while do_exit had dropped its address space but before the zombie
# state. read_identity returned an empty argv and exe, so the check reported "identity
# changed" and aborted the case. Owned reads settle the same window as public reads.
def begin_exit(folder,pid,*,start=17,flags=0x400004,exe=True):
    fields=['R','1','1','0','0','0',str(flags)]+['0']*12+[str(start)]
    (folder/'stat').write_text(f'{pid} (worker) '+' '.join(fields))
    (folder/'cmdline').write_bytes(b'')
    if not exe:(folder/'exe').unlink()


def to_zombie(folder,polls,at=2):
    def sleep(seconds):
        polls.append(seconds)
        if len(polls)==at:(folder/'stat').write_text((folder/'stat').read_text().replace(') R ',') Z ',1))
    return sleep


def test_owned_process_exiting_during_the_listener_pass_is_exited_not_changed(proc,monkeypatch):
    folder=process(proc,41);identity=iso.read_identity(41,proc)
    begin_exit(folder,41,exe=False);polls=[]
    monkeypatch.setattr(iso.time,'sleep',to_zombie(folder,polls))
    snapshot=iso.inspect_listeners((identity,),proc,allow_exited=True)
    assert snapshot.complete,snapshot.errors
    assert snapshot.processes==() and len(polls)==2


def test_owned_exe_vanishing_after_the_cmdline_read_is_settled(proc,monkeypatch):
    folder=process(proc,42);identity=iso.read_identity(42,proc);polls=[]
    real_readlink=os.readlink
    def readlink(path,*a,**kw):
        if Path(path)==folder/'exe':begin_exit(folder,42);raise FileNotFoundError(path)
        return real_readlink(path,*a,**kw)
    monkeypatch.setattr(os,'readlink',readlink);monkeypatch.setattr(iso.time,'sleep',to_zombie(folder,polls,1))
    assert iso.read_identity(42,proc) is None
    assert identity.argv==('/usr/bin/worker',)


def test_owned_empty_cmdline_that_persists_still_fails_closed(proc,monkeypatch):
    folder=process(proc,43);identity=iso.read_identity(43,proc)
    begin_exit(folder,43,exe=False)
    monkeypatch.setattr(iso.time,'sleep',lambda s:None)
    snapshot=iso.inspect_listeners((identity,),proc,allow_exited=True)
    assert not snapshot.complete and any('cmdline unavailable' in e for e in snapshot.errors)


def test_owned_process_that_execs_a_new_program_is_a_changed_identity(proc,monkeypatch):
    folder=process(proc,44);identity=iso.read_identity(44,proc)
    begin_exit(folder,44,flags=0)
    monkeypatch.setattr(iso.time,'sleep',lambda s:(folder/'cmdline').write_bytes(b'/usr/bin/other\0'))
    snapshot=iso.inspect_listeners((identity,),proc,allow_exited=True)
    assert not snapshot.complete and any('identity changed' in e for e in snapshot.errors)


# Orin P4A shakedown 5: an NVMe I/O lost its completion interrupt and hung for the 30 s
# nvme io_timeout. A SIGKILLed gateway in that I/O stayed in D state ~20 s, so cleanup was
# unproven and the runner stopped. User decision: after SIGKILL, wait up to 35 s, but only
# while an owned task is in uninterruptible sleep (D). Cleanup must still be proven.
def set_state(folder,state):
    stat=(folder/'stat').read_text();head,tail=stat.split(') ',1)
    (folder/'stat').write_text(head+') '+state+tail[1:])


def test_kill_wait_holds_only_while_the_task_is_uninterruptible(proc,monkeypatch):
    folder=process(proc,61);identity=iso.read_identity(61,proc);set_state(folder,'D');polls=[]
    def sleep(seconds):
        polls.append(seconds)
        if len(polls)==3:set_state(folder,'Z')
    monkeypatch.setattr(iso.time,'sleep',sleep)
    assert iso.wait_after_kill([identity],proc)==[] and len(polls)==3


def test_kill_wait_does_not_hold_a_task_outside_d(proc,monkeypatch):
    folder=process(proc,62);identity=iso.read_identity(62,proc)
    monkeypatch.setattr(iso.time,'sleep',lambda s:pytest.fail('waited for a task not in D'))
    assert iso.wait_after_kill([identity],proc)==[identity]


def test_kill_wait_is_bounded(proc,monkeypatch):
    folder=process(proc,63);identity=iso.read_identity(63,proc);set_state(folder,'D')
    clock=[0.0]
    def sleep(seconds):clock[0]+=1.0
    monkeypatch.setattr(iso.time,'sleep',sleep);monkeypatch.setattr(iso.time,'monotonic',lambda:clock[0])
    assert iso.KILL_D_STATE_WAIT_S==35
    assert iso.wait_after_kill([identity],proc)==[identity] and clock[0]==35.0


def test_kill_wait_treats_a_reused_pid_as_gone(proc,monkeypatch):
    folder=process(proc,64,start=99);set_state(folder,'D')
    monkeypatch.setattr(iso.time,'sleep',lambda s:pytest.fail('waited for a reused PID'))
    assert iso.wait_after_kill([iso.ProcessIdentity(64,17,1,'/usr/bin/worker',('/usr/bin/worker',),1)],proc)==[]


# Orin P4A shakedown 7 curve: a multi-threaded sidecar's leader thread shows Z as soon as it
# exits, but the process is reapable only after its last thread exits (delay_group_leader).
def thread(folder,tid,state,start=17):
    task=folder/'task'/str(tid);task.mkdir(parents=True,exist_ok=True)
    (task/'stat').write_text(f'{tid} (worker) {state} 1 1 '+' '.join(['0']*16)+f' {start}')


def test_exiting_thread_states_list_the_leaders_remaining_threads(proc):
    folder=process(proc,71);set_state(folder,'Z');thread(folder,71,'Z');thread(folder,72,'D');thread(folder,73,'R')
    identity=iso.ProcessIdentity(71,17,1,'/usr/bin/worker',('/usr/bin/worker',),1)
    assert sorted(iso.exiting_thread_states(identity,proc))==['D','R']
    assert iso.exiting_thread_states(iso.ProcessIdentity(71,99,1,'x',('x',),1),proc)==[]  # reused PID
    assert iso.exiting_thread_states(iso.ProcessIdentity(79,17,1,'x',('x',),1),proc)==[]  # gone


def _clocked(monkeypatch):
    clock=[0.0]
    def sleep(seconds):clock[0]+=0.5
    monkeypatch.setattr(iso.time,'sleep',sleep);monkeypatch.setattr(iso.time,'monotonic',lambda:clock[0])
    return clock


def test_group_exit_wait_returns_once_reaped(proc,monkeypatch):
    folder=process(proc,74);set_state(folder,'Z');thread(folder,75,'R');_clocked(monkeypatch)
    polls=iter([None,None,0])
    assert iso.wait_group_exit(iso.ProcessIdentity(74,17,1,'w',('w',),1),lambda:next(polls),proc) is True


def test_group_exit_wait_gives_up_after_a_second_without_d(proc,monkeypatch):
    folder=process(proc,76);set_state(folder,'Z');thread(folder,77,'S');clock=_clocked(monkeypatch)
    assert iso.wait_group_exit(iso.ProcessIdentity(76,17,1,'w',('w',),1),lambda:None,proc) is False and clock[0]==1.0


def test_group_exit_wait_holds_while_a_thread_is_in_d_up_to_the_bound(proc,monkeypatch):
    folder=process(proc,78);set_state(folder,'Z');thread(folder,80,'D');clock=_clocked(monkeypatch)
    assert iso.wait_group_exit(iso.ProcessIdentity(78,17,1,'w',('w',),1),lambda:None,proc) is False and clock[0]==iso.KILL_D_STATE_WAIT_S


# Orin P4A matrix attempt 7 (straight): an owned task passed its identity read in the
# listener pass, then began do_exit. Its address space went first, so the kernel made
# /proc/<pid>/fd root-owned and the fd read failed with EACCES. The pass recorded that
# as incomplete host state, and the case was terminated. An exit after the identity read
# is settled like one before it; a live task with an unreadable fd still fails closed.
def fd_read_begins_exit(monkeypatch,folder,pid,error):
    real=Path.iterdir
    def iterdir(path):
        if path==folder/'fd':
            begin_exit(folder,pid,exe=False)
            raise error(13 if error is PermissionError else 2,'fd',str(path))
        return real(path)
    monkeypatch.setattr(Path,'iterdir',iterdir)


@pytest.mark.parametrize('error',[PermissionError,FileNotFoundError])
def test_owned_process_exiting_during_its_fd_read_is_exited_not_incomplete(proc,monkeypatch,error):
    folder=process(proc,45);identity=iso.read_identity(45,proc);polls=[]
    fd_read_begins_exit(monkeypatch,folder,45,error)
    monkeypatch.setattr(iso.time,'sleep',to_zombie(folder,polls,1))
    snapshot=iso.inspect_listeners((identity,),proc,allow_exited=True)
    assert snapshot.complete,snapshot.errors
    assert snapshot.processes==() and polls


def test_owned_process_whose_fd_read_fails_while_it_lives_still_fails_closed(proc,monkeypatch):
    folder=process(proc,46);identity=iso.read_identity(46,proc)
    real=Path.iterdir
    monkeypatch.setattr(Path,'iterdir',lambda path:(_ for _ in ()).throw(PermissionError(13,'fd')) if path==folder/'fd' else real(path))
    snapshot=iso.inspect_listeners((identity,),proc,allow_exited=True)
    assert not snapshot.complete and any('owned pid 46' in e for e in snapshot.errors)


def test_fd_read_exit_race_is_still_an_error_when_exits_are_not_allowed(proc,monkeypatch):
    folder=process(proc,47);identity=iso.read_identity(47,proc)
    fd_read_begins_exit(monkeypatch,folder,47,PermissionError)
    monkeypatch.setattr(iso.time,'sleep',to_zombie(folder,[],1))
    snapshot=iso.inspect_listeners((identity,),proc)
    assert not snapshot.complete and any('owned pid 47' in e for e in snapshot.errors)


# P4A whole-branch review: a thread-group leader shows Z as soon as its own thread exits,
# while the other threads keep running. read_identity/task_state then report the process
# gone, so teardown neither signalled nor waited for it and recorded cleanup as proven.
# Presence for cleanup is any thread of the same process that is not dead.
def threads(folder,pid,states):
    for offset,state in enumerate(states):
        d=folder/'task'/str(pid+offset);d.mkdir(parents=True,exist_ok=True)
        (d/'stat').write_text(f'{pid+offset} (worker) {state} 1 1')


def test_live_task_states_count_threads_behind_a_zombie_leader(proc):
    folder=process(proc,71);identity=iso.read_identity(71,proc)
    set_state(folder,'Z');threads(folder,71,['Z','S'])
    assert iso.task_state(identity,proc) is None and iso.live_task_states(identity,proc)==['S']
    threads(folder,71,['Z','Z'])
    assert iso.live_task_states(identity,proc)==[]
    other=process(proc,72);reused=iso.ProcessIdentity(72,99,1,'/usr/bin/worker',('/usr/bin/worker',))
    assert iso.live_task_states(reused,proc)==[] and iso.live_task_states(iso.read_identity(72,proc),proc)==['S']


def test_kill_wait_holds_while_a_thread_behind_a_zombie_leader_is_in_d(proc,monkeypatch):
    folder=process(proc,73);identity=iso.read_identity(73,proc)
    set_state(folder,'Z');threads(folder,73,['Z','D']);polls=[]
    def sleep(seconds):
        polls.append(seconds)
        if len(polls)==3:threads(folder,73,['Z','Z'])
    monkeypatch.setattr(iso.time,'sleep',sleep)
    assert iso.wait_after_kill([identity],proc)==[] and len(polls)==3


def test_kill_wait_reports_a_group_whose_thread_still_runs(proc,monkeypatch):
    folder=process(proc,74);identity=iso.read_identity(74,proc)
    set_state(folder,'Z');threads(folder,74,['Z','S'])
    monkeypatch.setattr(iso.time,'sleep',lambda s:pytest.fail('waited for a task not in D'))
    assert iso.wait_after_kill([identity],proc)==[identity]


# Orin P4A matrix batch 3, attempt 47 (final_heading): teardown failed with FileNotFoundError.
# A node exited and its parent (the Dora daemon) reaped it between the stat read and the
# listing of /proc/<pid>/task. pathlib's glob ignores only PermissionError, so the vanished
# task list escaped terminate(). A process reaped while it is read is gone.
def reaped_on_task_listing(monkeypatch,folder):
    import shutil
    real_scandir,real_listdir=os.scandir,os.listdir
    def vanish(path):
        if isinstance(path,(str,os.PathLike)) and Path(path)==folder/'task':shutil.rmtree(folder);raise FileNotFoundError(2,'No such file or directory',str(path))
    monkeypatch.setattr(os,'scandir',lambda path='.':vanish(path) or real_scandir(path))
    monkeypatch.setattr(os,'listdir',lambda path='.':vanish(path) or real_listdir(path))


def test_live_task_states_of_a_process_reaped_while_read_is_gone(proc,monkeypatch):
    folder=process(proc,81);identity=iso.read_identity(81,proc);threads(folder,81,['S','S'])
    reaped_on_task_listing(monkeypatch,folder)
    assert iso.live_task_states(identity,proc)==[]


def test_exiting_thread_states_of_a_process_reaped_while_read_is_gone(proc,monkeypatch):
    folder=process(proc,82);identity=iso.read_identity(82,proc);threads(folder,82,['Z','S'])
    reaped_on_task_listing(monkeypatch,folder)
    assert iso.exiting_thread_states(identity,proc)==[]


def test_kill_wait_treats_a_process_reaped_while_read_as_gone(proc,monkeypatch):
    folder=process(proc,83);identity=iso.read_identity(83,proc);threads(folder,83,['D'])
    reaped_on_task_listing(monkeypatch,folder)
    monkeypatch.setattr(iso.time,'sleep',lambda s:None)
    assert iso.wait_after_kill([identity],proc)==[]
