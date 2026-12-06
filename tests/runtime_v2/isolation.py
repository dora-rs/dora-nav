"""Run-scoped guards for opt-in software graphs; never manages shared Dora daemons."""
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from copy import deepcopy
import hashlib
import json
import os
import re
import signal
import socket
import subprocess
import time

RESERVED={6013,9998,9999}
TOOLS=('dora_cli','node_python','sdk_python','hunter_python')
from .passive_can import inspect_can

EXPECTED_VERSIONS={'cli':'dora-cli 1.1.0','dora_binding':'1.1.0'}
ROBOT_PROCESS=re.compile(r'^(?:dora(?:[-_]|$)|cmd_gate|nav_command|pure_pursuit|cartographer|chassis(?:[._]|$)|(?:agilex_)?hunter_node|super_lio|hdl_localization)')


class PreconditionFailed(RuntimeError):pass


def sha256(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def canonical_sha(value):return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),ensure_ascii=False).encode()).hexdigest()


@dataclass(frozen=True)
class ProcessIdentity:
    pid:int
    start_ticks:int
    ppid:int
    exe:str
    argv:tuple
    pgid:int=0


@dataclass(frozen=True)
class HostSnapshot:
    processes:tuple
    ports:dict
    load:tuple
    complete:bool
    errors:tuple
    socket_inodes:dict=field(default_factory=dict)
    can:dict=field(default_factory=dict)


@dataclass(frozen=True)
class PreflightResult:
    allowed:bool
    reasons:tuple
    snapshot:HostSnapshot
    versions:dict


def read_identity(pid,proc_root=Path('/proc')):
    folder=Path(proc_root)/str(pid)
    try:
        fields,argv=_public_fields(folder)
        if fields[0] in ('Z', 'X'):return None
        start=int(fields[19])
        # Owned tasks pass the same do_exit/execve windows as any other task (Orin P4A
        # shakedown 3: an owned gateway and node exiting during monitor_host read an
        # empty cmdline and exe, and were reported as changed identities).
        if not argv and not int(fields[6]) & PF_KTHREAD:
            settled=_settle_empty_cmdline(folder,start)
            if settled is None:return None
            fields,argv=settled
        try:exe=os.readlink(folder/'exe')
        except FileNotFoundError:
            if argv:
                # The address space may drop between the cmdline and exe reads.
                if _settle_empty_cmdline(folder,start) is None:return None
                raise
            exe=''  # Kernel thread/zombie; stat still establishes identity.
        return ProcessIdentity(pid,start,int(fields[1]),exe,argv,int(fields[2]))
    except (FileNotFoundError, ProcessLookupError):
        # A PID can exit between stat and exe. Confirm withdrawal from proc
        # before reporting it gone; other read errors still fail closed.
        try:current=(folder/'stat').read_text()
        except (FileNotFoundError, ProcessLookupError):return None
        if current[current.rindex(')')+2:].split()[0] in ('Z', 'X'):return None
        raise


PF_KTHREAD=0x200000
# A live task briefly reads an empty cmdline while do_exit drops its address
# space (before the zombie state) and while execve installs a new one (before
# its argument area exists). Re-read within this bound; never assume safety.
EMPTY_CMDLINE_POLLS=20
EMPTY_CMDLINE_POLL_S=0.005


def _public_fields(folder):
    stat=(folder/'stat').read_text();fields=stat[stat.rindex(')')+2:].split()
    argv=tuple(x.decode(errors='replace') for x in (folder/'cmdline').read_bytes().split(b'\0') if x)
    return fields,argv


def _settle_empty_cmdline(folder,start_ticks):
    """Return the same task's (fields, argv) once readable, None once it exited."""
    for _ in range(EMPTY_CMDLINE_POLLS):
        time.sleep(EMPTY_CMDLINE_POLL_S)
        try:fields,argv=_public_fields(folder)
        except (FileNotFoundError,ProcessLookupError):
            if not folder.exists():return None
            raise
        if int(fields[19])!=start_ticks or fields[0] in ('Z','X'):return None  # original task exited
        if argv:return fields,argv
    raise ValueError('live process cmdline unavailable')


# A SIGKILLed task in uninterruptible sleep (D) dies only when its I/O completes. On this
# Orin an NVMe I/O that lost its completion interrupt hung for the 30 s nvme io_timeout
# (shakedown 5). User decision 2026-12-04: after SIGKILL, wait up to 35 s, but only while
# an owned task is in D. Anything still present afterwards fails cleanup as before.
KILL_D_STATE_WAIT_S=35


def task_state(identity,proc_root=Path('/proc')):
    """The same task's state letter, or None once it is gone, a zombie or a reused PID."""
    try:stat=(Path(proc_root)/str(identity.pid)/'stat').read_text()
    except (FileNotFoundError,ProcessLookupError):return None
    fields=stat[stat.rindex(')')+2:].split()
    if int(fields[19])!=identity.start_ticks or fields[0] in ('Z','X'):return None
    return fields[0]


def _task_states(identity,proc_root):
    """(leader stat fields, [(tid, state), ...]) of the same process, or None once it is gone
    or the PID was reused. A process reaped while it is read loses /proc/<pid>/task, and
    pathlib's glob ignores only PermissionError (Orin P4A matrix batch 3, attempt 47:
    teardown failed with FileNotFoundError); a vanished process is gone."""
    folder=Path(proc_root)/str(identity.pid)
    try:stat=(folder/'stat').read_text()
    except (FileNotFoundError,ProcessLookupError):return None
    fields=stat[stat.rindex(')')+2:].split()
    if int(fields[19])!=identity.start_ticks:return None
    try:names=os.listdir(folder/'task')
    except (FileNotFoundError,ProcessLookupError):
        if not (folder/'stat').exists():return None  # reaped while read
        names=[]
    tasks=[]
    for name in names:
        try:text=(folder/'task'/name/'stat').read_text()
        except (FileNotFoundError,ProcessLookupError):continue
        tasks.append((name,text[text.rindex(')')+2:].split()[0]))
    return fields,tasks


def live_task_states(identity,proc_root=Path('/proc')):
    """States of the same process's threads that are not dead (Z/X), leader included; []
    once it is gone, fully dead or the PID was reused. A thread-group leader shows Z as soon
    as its own thread exits while other threads still run (P4A whole-branch review), so
    cleanup presence is any live thread, not the leader's state."""
    found=_task_states(identity,proc_root)
    if found is None:return []
    fields,tasks=found
    states=[state for _,state in tasks] or [fields[0]]  # no task list: the leader's own state
    return [state for state in states if state not in ('Z','X')]


def wait_after_kill(identities,proc_root=Path('/proc')):
    """After SIGKILL: wait while a remaining thread is in D, up to KILL_D_STATE_WAIT_S.
    Returns the processes that still have a live thread."""
    until=time.monotonic()+KILL_D_STATE_WAIT_S
    while True:
        states=[(p,live_task_states(p,proc_root)) for p in identities]
        alive=[p for p,state in states if state]
        if not any('D' in state for _,state in states) or time.monotonic()>=until:return alive
        time.sleep(.05)


def exiting_thread_states(identity,proc_root=Path('/proc')):
    """State letters of the threads other than the leader; [] once gone or reused."""
    found=_task_states(identity,proc_root)
    return [] if found is None else [state for tid,state in found[1] if tid!=str(identity.pid)]


def wait_group_exit(identity,reaped,proc_root=Path('/proc'),plain_s=1.0):
    """Wait for an exiting child of ours to become reapable.

    A thread-group leader shows Z as soon as its own thread exits, but waitpid can reap
    the process only after its last thread exits (Orin P4A shakedown 7 curve). Wait up to
    plain_s, and up to KILL_D_STATE_WAIT_S only while a remaining thread is in D (the
    NVMe-stall decision). reaped() is Popen.poll. Returns whether it was reaped."""
    started=time.monotonic()
    while reaped() is None:
        elapsed=time.monotonic()-started
        if elapsed>=KILL_D_STATE_WAIT_S:return False
        if elapsed>=plain_s and 'D' not in exiting_thread_states(identity,proc_root):return False
        time.sleep(.02)
    return True


def read_public_identity(pid,proc_root=Path('/proc')):
    """Global discovery needs stat/cmdline, never another user's exe or fd."""
    folder=Path(proc_root)/str(pid)
    try:
        fields,argv=_public_fields(folder)
        if not argv and fields[0] not in ('Z','X') and not int(fields[6]) & PF_KTHREAD:
            settled=_settle_empty_cmdline(folder,int(fields[19]))
            if settled is None:return None
            fields,argv=settled
        return ProcessIdentity(pid,int(fields[19]),int(fields[1]),'',argv,int(fields[2]))
    except FileNotFoundError:
        if not folder.exists():return None
        raise


def same_public(a,b):
    return a is not None and b is not None and replace(a,exe='')==replace(b,exe='')


def read_socket_inodes(root, *, udp_only=False):
    sockets={};errors=[]
    tables = ('udp', 'udp6') if udp_only else ('udp', 'udp6', 'tcp', 'tcp6')
    for name in tables:
        try:
            for line in (Path(root)/'net'/name).read_text().splitlines()[1:]:
                fields=line.split()
                if name.startswith('tcp') and fields[3]!='0A':continue
                port=int(fields[1].rsplit(':',1)[1],16)
                inode=int(fields[9]);uid=int(fields[7])
                if port:sockets.setdefault(port,set()).add((inode,uid))
        except (OSError,ValueError,IndexError) as e:errors.append(name+': '+type(e).__name__)
    return {p:tuple(sorted(ids)) for p,ids in sockets.items()},errors


def inspect_listeners(identities,proc_root=Path('/proc'),*,allow_exited=False,udp_only=False):
    """Attest only pinned processes; every socket on a port must have a known owner.

    -1 means at least one socket inode is unowned. It is never ignored even when
    another socket on the same port is owned (SO_REUSEPORT / wildcard listeners).
    """
    root=Path(proc_root);owners={};processes=[];errors=[]
    before,net_errors=read_socket_inodes(root,udp_only=udp_only);errors.extend(net_errors)
    for expected in identities:
        try:
            current=read_identity(expected.pid,root)
            if current is None and allow_exited:continue
            if current!=expected:raise PreconditionFailed('identity changed')
            inodes=set()
            try:
                for fd in (root/str(expected.pid)/'fd').iterdir():
                    try:link=os.readlink(fd)
                    except FileNotFoundError:continue
                    if link.startswith('socket:['):inodes.add(int(link[8:-1]))
            except (PermissionError,FileNotFoundError):
                # A task that begins do_exit after its identity read drops its address
                # space first; the kernel then makes /proc/<pid>/fd root-owned (EACCES)
                # or removes it (Orin P4A matrix attempt 7). Settle it like the identity
                # read: exited is exited, and the same live task still fails closed.
                if allow_exited and read_identity(expected.pid,root) is None:continue
                raise
            after_identity=read_identity(expected.pid,root)
            if after_identity is None and allow_exited:continue
            if after_identity!=expected:raise PreconditionFailed('identity changed during fd read')
            processes.append(current)
            for inode in inodes:owners.setdefault(inode,set()).add(expected.pid)
        except (OSError,ValueError,IndexError,PreconditionFailed) as e:errors.append('owned pid '+str(expected.pid)+': '+str(e))
    after,net_errors=read_socket_inodes(root,udp_only=udp_only);errors.extend(net_errors)
    ports={}
    for port,inodes in after.items():
        ids=set()
        for inode,uid in inodes:ids.update(owners.get(inode,{-1}) if uid==os.geteuid() else {-1})
        if before.get(port)!=inodes:ids.add(-1)  # changed while being attested
        ports[port]=tuple(sorted(ids))
    return HostSnapshot(tuple(processes),ports,(),not errors,tuple(errors),after)


def inspect_host(proc_root=Path('/proc')):
    """Passive public discovery; unreadable required evidence still refuses."""
    root=Path(proc_root);processes=[];errors=[]
    try:load=tuple(float(x) for x in (root/'loadavg').read_text().split()[:3])
    except (OSError,ValueError) as e:load=();errors.append('load: '+type(e).__name__)
    try:folders=list(root.iterdir())
    except OSError as e:return HostSnapshot((),{},load,False,('proc: '+type(e).__name__,))
    for folder in folders:
        if not folder.name.isdecimal():continue
        try:
            p=read_public_identity(int(folder.name),root)
            if p is not None:processes.append(p)
        except (OSError,ValueError,IndexError) as e:
            if folder.exists():errors.append('pid '+folder.name+': '+type(e).__name__)
    sockets,net_errors=read_socket_inodes(root);errors.extend(net_errors)
    can,can_reasons=inspect_can();can=dict(can,refusals=can_reasons)
    return HostSnapshot(tuple(processes),{p:(-1,) for p in sockets},load,not errors and can.get("complete",True),tuple(errors),sockets,can)


def inspect_toolchain(paths):
    # Explicit pinned paths only; these read version metadata, never launch a graph.
    def run(args):return subprocess.run(args,check=True,capture_output=True,text=True,timeout=10).stdout.strip()
    return dict(cli=run([str(paths['dora_cli']),'--version']),dora_binding=run([str(paths['node_python']),'-c',"import importlib.metadata; print(importlib.metadata.version('dora-rs'))"]))


def validate_ports(config):
    ports=config.get('ports')
    if not isinstance(ports,dict) or set(ports)!={'execution','operator','websocket'}:raise PreconditionFailed('all isolated endpoints must be explicit')
    if any(type(p) is not int or not 1024<=p<=65535 or p in RESERVED for p in ports.values()) or len(set(ports.values()))!=3:
        raise PreconditionFailed('invalid, reserved or overlapping isolated ports')
    return ports


def host_reasons(snapshot,owned=()):
    reasons=list(snapshot.errors)+list(snapshot.can.get("refusals",()))
    if not snapshot.complete:reasons.append('host state incomplete')
    for p in snapshot.processes:
        if p.pid not in owned and any(ROBOT_PROCESS.search(Path(token).name) for token in (p.exe,*p.argv)):
            reasons.append('live or unknown robot/Dora process: '+str(p.pid))
    return reasons


def verify_pidfd():
    """Confirm the runner can signal via a pinned process identity."""
    if not callable(getattr(os, 'pidfd_open', None)) or not callable(getattr(signal, 'pidfd_send_signal', None)):
        raise PreconditionFailed('runner Python needs pidfd_open and pidfd_send_signal')
    fd = os.pidfd_open(os.getpid())
    try:
        signal.pidfd_send_signal(fd, 0)
    finally:
        os.close(fd)


def preflight(paths,config,snapshot):
    reasons=host_reasons(snapshot);versions={}
    try:
        if config.get('runtime_window_approved') is not True:raise PreconditionFailed('runtime window not approved')
        verify_pidfd()
        ports=validate_ports(config)
        if any(port in snapshot.ports for port in ports.values()):raise PreconditionFailed('isolated endpoint already occupied')
        if Path(paths['dora_cli']).absolute()!=Path(paths['nav_root']).absolute()/'build-sdk-dora/debug/dora':raise PreconditionFailed('CLI must use pinned Nav build, no PATH fallback')
        for key in TOOLS:
            path=Path(paths[key])
            if not path.is_absolute() or not path.is_file() or sha256(path)!=config['hashes'][key]:raise PreconditionFailed('missing or changed tool: '+key)
        if type(config['graph_seconds']) is not int or not 0<config['graph_seconds']<=240:raise PreconditionFailed('bounded graph duration required')
        if type(config['cleanup_seconds']) not in (int,float) or not 0<config['cleanup_seconds']<=5:raise PreconditionFailed('bounded cleanup required')
        versions=inspect_toolchain(paths)
        if versions!=EXPECTED_VERSIONS or versions!=config['versions']:raise PreconditionFailed('pinned toolchain version mismatch')
    except (KeyError,OSError,ValueError,PreconditionFailed,subprocess.SubprocessError) as e:reasons.append(str(e))
    return PreflightResult(not reasons,tuple(reasons),snapshot,versions)


FREEZE_SECONDS=1.0


def threads_stopped(pid,proc_root=Path('/proc')):
    """True when every thread is stopped (T/t), dead (Z/X) or the process is gone."""
    try:
        for task in (Path(proc_root)/str(pid)/'task').iterdir():
            stat=(task/'stat').read_text()
            if stat[stat.rindex(')')+2:].split()[0] not in ('T','t','Z','X'):return False
    except (FileNotFoundError,ProcessLookupError):return True
    return True


def signal_owned(identity,sig):
    """pidfd pins the process across the identity check and signal (no PID-reuse race)."""
    fd=os.pidfd_open(identity.pid)
    try:
        current=read_identity(identity.pid)
        if current is None and live_task_states(identity):current=identity  # zombie leader, threads still running
        if current is None or current.start_ticks!=identity.start_ticks:raise PreconditionFailed('process identity changed')
        signal.pidfd_send_signal(fd,sig)
    finally:os.close(fd)


class OwnedRun:
    def __init__(self,directory,paths,config):
        self.directory=Path(directory);self.paths=deepcopy(paths);self.config=deepcopy(config)
        self.owned={};self.verified=False;self.cleanup_complete=False;self.child=None;self._logs=[];self.last_snapshot=None

    def launch(self,yaml_path,expected_sha,extra_env=None):
        if self.child is not None:raise PreconditionFailed('run already launched')
        env=None
        if extra_env:
            # P4B fix B (2026-12-06): only the zenoh overlay file, inherited by every node `dora run` spawns.
            if set(extra_env)!={'DORA_ZENOH_CONFIG_OVERLAY'}:raise PreconditionFailed('launch env allowlist')
            if 'ZENOH_CONFIG' in os.environ:raise PreconditionFailed('ZENOH_CONFIG would replace the whole zenoh config')
            if not Path(extra_env['DORA_ZENOH_CONFIG_OVERLAY']).is_file():raise PreconditionFailed('zenoh overlay missing')
            env=dict(os.environ,**extra_env)
        flow=Path(yaml_path).absolute()
        if sha256(flow)!=expected_sha:raise PreconditionFailed('YAML changed after validation')
        result=preflight(self.paths,self.config,inspect_host());self.last_snapshot=result.snapshot
        if not result.allowed:raise PreconditionFailed('; '.join(result.reasons))
        self.directory.mkdir(parents=True,exist_ok=False);self.directory.chmod(0o700)
        log=(self.directory/'dora.log').open('xb');self._logs.append(log)
        # Hash again after preflight, directly before spawn.
        if sha256(flow)!=expected_sha:raise PreconditionFailed('YAML changed during preflight')
        argv=[str(self.paths['dora_cli']),'run',str(flow),'--stop-after',str(self.config['graph_seconds'])+'s']
        if env is None:self.child=subprocess.Popen(argv,cwd=str(self.directory),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        else:self.child=subprocess.Popen(argv,cwd=str(self.directory),stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=env)
        identity=read_identity(self.child.pid)
        if identity is None:raise PreconditionFailed('launched process exited before ownership capture')
        self.owned[identity.pid]=identity
        return identity

    def capture_children(self,snapshot):
        by_pid={p.pid:p for p in snapshot.processes}
        for _ in range(len(by_pid)):
            added=False
            for p in snapshot.processes:
                parent=self.owned.get(p.ppid)
                if p.pid not in self.owned and parent and same_public(by_pid.get(parent.pid),parent):
                    if read_identity(parent.pid)!=parent:continue
                    current=read_identity(p.pid)
                    if same_public(current,p):self.owned[p.pid]=current;added=True
            if not added:break

    def monitor_host(self):
        snapshot=inspect_host();self.capture_children(snapshot)
        candidates=[self.owned[p.pid] for p in snapshot.processes if p.pid in self.owned and same_public(p,self.owned[p.pid])]
        owned=inspect_listeners(candidates,allow_exited=True)
        full={p.pid:p for p in owned.processes}
        live_owned={p.pid for p in owned.processes if self.owned.get(p.pid)==p}
        # An owned process that exited between the host sample and the owned pass is
        # gone, not foreign (Orin P4A kill_gate: pure_pursuit exited after its gate
        # died). Only identity-matched owned candidates qualify; a PID still readable
        # or unreadable keeps its sample and is judged as before.
        def exited(pid):
            try:return read_identity(pid) is None
            except (OSError,ValueError,PreconditionFailed):return False
        gone={c.pid for c in candidates if c.pid not in live_owned and exited(c.pid)}
        snapshot=replace(snapshot,processes=tuple(full.get(p.pid,p) for p in snapshot.processes if p.pid not in gone),ports=owned.ports,
                         complete=snapshot.complete and owned.complete,errors=snapshot.errors+owned.errors,socket_inodes=owned.socket_inodes)
        self.last_snapshot=snapshot
        reasons=host_reasons(snapshot,live_owned)
        if reasons:
            self.verified=False;self.terminate();raise PreconditionFailed('; '.join(reasons))
        return snapshot

    def verify_describe(self,reply,owned_challenge):
        self.verified=False
        try:
            value=reply['value'];binding=value['binding']
            if reply.get('ok') is not True or owned_challenge['run_id']!=self.config['run_id']:raise ValueError('run challenge')
            if binding['graph_id']!=owned_challenge['graph_id'] or canonical_sha(value['manifest'])!=owned_challenge['manifest_sha256']:raise ValueError('graph/manifest identity')
            if value.get('protocol')!='nav-exec/2' or value.get('simulated') is not True:raise ValueError('protocol/mode')
            if value.get('ready') is not True or value.get('source_ready') is not True or value.get('restart_required') is not False:raise ValueError('not ready')
            expected=self.config['expected_scope'];roster=owned_challenge['roster']
            if any(binding[k]!=v for k,v in expected.items()) or binding['boot_id']!=owned_challenge['boot_id']:raise ValueError('robot/resource/boot scope')
            if value['roster']!=roster or value['roster_sha256']!=canonical_sha(roster):raise ValueError('roster mismatch')
            if any(binding[k]!=roster[source] for k,source in [('backend_instance','navcmd'),('gate_instance','cmd_gate'),('driver_instance','chassis')]):raise ValueError('binding instances')
        except (KeyError,TypeError,ValueError) as e:raise PreconditionFailed('unverified describe: '+str(e)) from e
        self.verified=True

    def send_datagram(self,sock,payload,endpoint,operation):
        ports=validate_ports(self.config)
        if endpoint not in ('execution','operator'):raise PreconditionFailed('datagram endpoint')
        if not self.verified and not (endpoint=='execution' and operation=='describe'):raise PreconditionFailed('identity must precede control')
        snapshot=self.monitor_host();listeners=snapshot.ports.get(ports[endpoint],())
        by_pid={p.pid:p for p in snapshot.processes}
        if not listeners or any(pid not in self.owned or by_pid.get(pid)!=self.owned[pid] for pid in listeners):raise PreconditionFailed('endpoint listener is not owned')
        return sock.sendto(payload,('127.0.0.1',ports[endpoint]))

    def terminate(self):
        # Freeze every owned process, then send the fatal SIGTERM, then SIGCONT. On a
        # fatal signal the kernel ends a multi-page write() at a page boundary, which
        # cut the last line of a trace (Orin P4A diagnostic 6). A stopped process is
        # never inside write(). SIGCONT lets processes with SIGTERM handlers (dora run)
        # shut down as before; the SIGKILL fallback and its bound are unchanged.
        # An owned task that has released its address space but not finished exiting has an empty cmdline; read_identity
        # raises once that outlasts its settle (P4B 2026-12-06: super_lio freeing a 64 MiB SHM pool, >100 ms in R).
        # Teardown knows the owned identity, so that task is present while a thread of the same start ticks lives: it
        # is waited for within the bounds below and never signalled unverified.
        self.verified=False;unknown=False
        def present(p):  # the same process, including a zombie leader whose threads still run
            try:c=read_identity(p.pid)
            except ValueError:return bool(live_task_states(p))
            return c.start_ticks==p.start_ticks if c is not None else bool(live_task_states(p))
        live=[]
        for p in reversed(list(self.owned.values())):
            try:current=read_identity(p.pid)
            except ValueError:
                if live_task_states(p):live.append(p)
                continue
            if current is None:
                if live_task_states(p):live.append(p)
                continue
            if current.start_ticks!=p.start_ticks:unknown=True;continue
            live.append(p)
        frozen=[]
        for p in live:
            try:signal_owned(p,signal.SIGSTOP);frozen.append(p)
            except (ProcessLookupError,ValueError):pass  # gone, or exiting with its identity unverifiable: not signalled
            except (OSError,PreconditionFailed):unknown=True
        until=time.monotonic()+min(FREEZE_SECONDS,self.config['cleanup_seconds'])
        while time.monotonic()<until and not all(threads_stopped(p.pid) for p in frozen):time.sleep(.002)
        for p in live:
            try:signal_owned(p,signal.SIGTERM)
            except (ProcessLookupError,ValueError):pass
            except (OSError,PreconditionFailed):unknown=True
        for p in frozen:
            # A process that died of SIGTERM is gone or a zombie: nothing to continue.
            try:signal_owned(p,signal.SIGCONT)
            except (ProcessLookupError,PreconditionFailed,ValueError):pass
            except OSError:unknown=True
        until=time.monotonic()+self.config['cleanup_seconds']
        while live and time.monotonic()<until:
            if self.child is not None and hasattr(self.child,"poll"):self.child.poll()  # reap our direct child
            live=[p for p in live if present(p)]
            if live:time.sleep(.02)
        for p in live:
            try:signal_owned(p,signal.SIGKILL)
            except (ProcessLookupError,ValueError):pass  # still exiting: presence below decides, never signalled unverified
            except (OSError,PreconditionFailed):unknown=True
        if live:live=wait_after_kill(live)
        if self.child is not None and hasattr(self.child,"wait"):
            try:self.child.wait(timeout=.1)
            except subprocess.TimeoutExpired:unknown=True
        self.cleanup_complete=not unknown and not any(present(p) for p in live)
        self.close_logs()
        return self.cleanup_complete

    def close_logs(self):
        for log in self._logs:log.close()
        self._logs.clear()
