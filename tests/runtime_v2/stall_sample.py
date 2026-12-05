"""Startup-stall native sample (Orin P4A shakedowns 4 and 6).

In 4 of about 90 graph starts one node (navcmd three times, the C++ pure_pursuit once)
never registered with the Dora daemon. It opened no daemon connection and logged nothing,
and the 20 s startup barrier timed out. navcmd's Python stack showed only `dora.Node()`,
so the stall is inside Dora's native node initialisation, before registration.

When the startup barrier times out, the runner samples every node that never became ready,
before teardown: each thread's name, state, kernel wait channel and current syscall, plus
a heuristic native stack. The stack is every word above the thread's stack pointer that
points into an executable file mapping, resolved against that file's symbol table, so stale
words can appear. The runner is the nodes' ancestor, so Yama ptrace_scope=1 lets it read
these /proc files without attaching to or stopping the process.

Diagnostic only: no acceptance criterion reads it, and a failure here is recorded in the
sample, never raised. The file is .json, so trace evidence (*.jsonl) never includes it.
"""
import bisect
import json
from pathlib import Path
import re
import subprocess
import time
from . import isolation as iso

SCAN_BYTES=128*1024
MAX_FRAMES=96
SYMBOL_BUDGET_S=90  # nm on the 1.1 GB Dora extension takes ~2.5 s on Orin
ANSI=re.compile(r'\x1b\[[0-9;]*m')
SPAWNED=re.compile(r'(\S+): spawner spawned node with pid (\d+)')
READY=re.compile(r'(\S+): daemon node is ready')


def stalled_nodes(log_text):
    """Nodes the daemon spawned that never reported ready, by node id."""
    text=ANSI.sub('',log_text)
    spawned={m.group(1):int(m.group(2)) for m in SPAWNED.finditer(text)}
    ready={m.group(1) for m in READY.finditer(text)}
    return {node:pid for node,pid in spawned.items() if node not in ready}


def parse_maps(text):
    out=[]
    for line in text.splitlines():
        parts=line.split(None,5)
        if len(parts)<5:continue
        start,end=(int(x,16) for x in parts[0].split('-'))
        out.append((start,end,parts[1],int(parts[2],16),parts[5].strip() if len(parts)>5 else ''))
    return out


def executable_file(maps,address):
    for start,end,perms,offset,path in maps:
        if start<=address<end and 'x' in perms and path.startswith('/'):return start,offset,path
    return None


def registers(syscall_line):
    """(sp, pc) from /proc/<pid>/task/<tid>/syscall, or None while running."""
    fields=syscall_line.split()
    if len(fields) not in (3,9):return None
    try:return int(fields[-2],16),int(fields[-1],16)
    except ValueError:return None


def scan_stack(read,sp,maps,size=SCAN_BYTES,limit=MAX_FRAMES):
    """Words in [sp, end of its mapping) that point into executable file mappings."""
    region=next(((start,end) for start,end,_,_,_ in maps if start<=sp<end),None)
    if region is None:return []
    data=read(sp,min(size,region[1]-sp));out=[]
    for i in range(0,len(data)-7,8):
        word=int.from_bytes(data[i:i+8],'little')
        if executable_file(maps,word) is not None:
            out.append(word)
            if len(out)>=limit:break
    return out


class Symbols:
    def __init__(self,addresses,names,segments):
        self.addresses,self.names,self.segments=addresses,names,segments
    @classmethod
    def from_text(cls,nm_text,readelf_text):
        table=[]
        for line in nm_text.splitlines():
            parts=line.split(' ',2)
            if len(parts)==3 and parts[1] in ('T','t','W','w'):
                try:table.append((int(parts[0],16),parts[2]))
                except ValueError:pass
        table.sort(key=lambda x:x[0])
        segments=[]
        for line in readelf_text.splitlines():
            fields=line.split()
            if fields and fields[0]=='LOAD':
                try:segments.append((int(fields[1],16),int(fields[2],16),int(fields[4],16),int(fields[-1],16)))
                except (ValueError,IndexError):pass
        return cls([a for a,_ in table],[n for _,n in table],segments)
    @classmethod
    def load(cls,path):
        def run(*args):return subprocess.run(args,capture_output=True,text=True,timeout=60,errors='replace').stdout
        nm=run('nm','--defined-only','-C','-n',path)
        if not any(len(l.split(' ',2))==3 and l.split(' ',2)[1] in 'TtWw' for l in nm.splitlines()):
            nm=run('nm','-D','--defined-only','-C','-n',path)
        return cls.from_text(nm,run('readelf','-lW',path))
    def vaddr(self,map_start,map_offset,address):
        delta=0
        for offset,vaddr,filesz,align in self.segments:
            low=offset-(offset%align) if align else offset
            if low<=map_offset<offset+filesz:delta=vaddr-offset;break
        return address-map_start+map_offset+delta
    def name(self,vaddr,call=True):
        target=vaddr-4 if call else vaddr  # a return address follows its aarch64 call
        i=bisect.bisect_right(self.addresses,target)-1
        return '?' if i<0 else f'{self.names[i]}+{hex(target-self.addresses[i])}'


def resolve(maps,address,symbols,started,call=True):
    hit=executable_file(maps,address)
    if hit is None:return hex(address)
    start,offset,path=hit
    table=symbols.get(path)
    if table is None:
        if time.monotonic()-started>SYMBOL_BUDGET_S:return f'{Path(path).name}+{hex(address-start+offset)}'
        try:table=Symbols.load(path)
        except (OSError,subprocess.SubprocessError):table=Symbols([],[],[])
        symbols[path]=table
    return f'{Path(path).name}!{table.name(table.vaddr(start,offset,address),call)}'


def thread_sample(pid,proc_root):
    out=[]
    for task in sorted((Path(proc_root)/str(pid)/'task').iterdir(),key=lambda p:int(p.name)):
        info=dict(tid=int(task.name))
        for name in ('comm','wchan','syscall'):
            try:info[name]=(task/name).read_text(errors='replace').strip()
            except OSError as error:info[name]='unreadable: '+type(error).__name__
        try:stat=(task/'stat').read_text();info['state']=stat[stat.rindex(')')+2:].split()[0]
        except (OSError,ValueError,IndexError):info['state']='?'
        out.append(info)
    return out


def sample_process(node,pid,proc_root,symbols,started):
    base=Path(proc_root)/str(pid)
    maps=parse_maps((base/'maps').read_text())
    threads=thread_sample(pid,proc_root)
    with open(base/'mem','rb',buffering=0) as memory:
        def read(address,size):
            try:memory.seek(address);return memory.read(size) or b''
            except (OSError,OverflowError,ValueError):return b''
        for thread in threads:
            found=registers(thread.get('syscall',''))
            if found is None:thread['frames']=[];continue
            sp,pc=found
            thread['pc']=resolve(maps,pc,symbols,started,call=False)
            thread['frames']=[resolve(maps,a,symbols,started) for a in scan_stack(read,sp,maps)]
    return dict(node=node,pid=pid,threads=threads)


def sample_startup_stall(owned,graph_dir,out_dir,proc_root=Path('/proc')):
    """Sample each owned node that never became ready; write startup-stall.json. Never raises."""
    started=time.monotonic()
    report=dict(kind='startup_stall_sample',stalled_nodes={},processes=[],errors=[])
    try:
        try:log=(Path(graph_dir)/'processes/dora.log').read_text(errors='replace')
        except OSError as error:report['errors'].append('dora.log: '+type(error).__name__);log=''
        report['stalled_nodes']=stalled=stalled_nodes(log);symbols={}
        for node,pid in sorted(stalled.items()):
            identity=owned.get(pid)
            if identity is None:report['errors'].append(f'{node}: pid {pid} is not owned');continue
            if iso.task_state(identity,proc_root) is None:report['errors'].append(f'{node}: pid {pid} exited or was reused');continue
            try:sample=sample_process(node,pid,proc_root,symbols,started)
            except Exception as error:report['errors'].append(f'{node}: {type(error).__name__}: {error}');continue
            if iso.task_state(identity,proc_root) is None:report['errors'].append(f'{node}: pid {pid} changed during the sample');continue
            report['processes'].append(sample)
    except Exception as error:report['errors'].append(f'sample: {type(error).__name__}: {error}')
    report['seconds']=round(time.monotonic()-started,3)
    try:
        out=Path(out_dir);out.mkdir(parents=True,exist_ok=True)
        (out/'startup-stall.json').write_text(json.dumps(report,indent=1))
    except OSError as error:report['errors'].append('write: '+type(error).__name__)
    return report
