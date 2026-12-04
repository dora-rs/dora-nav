"""Unprivileged CAN observation; never opens CAN/vcan or changes a link.

ip is used only for RTM_GETLINK metadata. Interface names do not identify vcan.
A monitor latches activity/unknown evidence for its lifetime (one runner/batch).
"""
from pathlib import Path
import json
import subprocess
import time

LISTS=('all','eff','err','fil','inv','sff')


def read_links():
    return json.loads(subprocess.run(['/usr/sbin/ip','-j','-d','link','show'],check=True,capture_output=True,text=True,timeout=3).stdout)


class CanMonitor:
    def __init__(self,proc_root=Path('/proc'),sys_net=Path('/sys/class/net'),*,link_reader=read_links,sleep=time.sleep):
        self.proc_root=Path(proc_root);self.sys_net=Path(sys_net);self.link_reader=link_reader;self.sleep=sleep
        self.previous=None;self.latched=[]

    def read(self):
        interfaces={};receivers=[]
        # Cross-check netlink kind/index against sysfs: a partial/renamed view is unknown.
        links={x['ifname']:x for x in self.link_reader() if x['link_type']=='can'}
        for path in self.sys_net.iterdir():
            if int((path/'type').read_text())!=280:continue
            link=links.pop(path.name)
            index=int((path/'ifindex').read_text());kind=link['linkinfo']['info_kind']
            if index!=link['ifindex'] or kind not in ('can','vcan','vxcan'):raise ValueError('CAN kind/index unknown')
            counts={k:int((path/'statistics'/(k+'_packets')).read_text()) for k in ('rx','tx')}
            if min(counts.values())<0:raise ValueError('negative CAN counters')
            interfaces[path.name]=dict(index=index,kind=kind,**counts)
        if links:raise ValueError('CAN interface view changed')
        directory=self.proc_root/'net/can'
        if interfaces or directory.exists():
            for kind in LISTS:
                lines=(directory/('rcvlist_'+kind)).read_text().splitlines()
                if not any(x.strip()==f"receive list 'rx_{kind}':" for x in lines):raise ValueError('CAN receive list header')
                for line in lines:
                    line=line.strip()
                    if not line or line==f"receive list 'rx_{kind}':" or line.startswith('device '):continue
                    if line.startswith('(') and line.endswith(': no entry)'):continue
                    fields=line.split()
                    if len(fields)!=7:raise ValueError('CAN receive list row')
                    int(fields[1],16);int(fields[2],16);int(fields[5])
                    receivers.append(dict(device=fields[0],list=kind,can_id=fields[1],mask=fields[2],ident=fields[6]))
        return dict(at_ns=time.monotonic_ns(),interfaces=interfaces,receivers=receivers)

    def inspect(self):
        evidence={};reasons=[];complete=True
        try:
            first=self.previous or self.read()
            if self.previous is None:self.sleep(2.)  # initial bounded quiet observation
            second=self.read();self.previous=second
            delta={};evidence=dict(before=first,after=second,receivers=first['receivers']+second['receivers'],delta=delta)
            if set(first['interfaces'])!=set(second['interfaces']):raise ValueError('CAN interface set changed')
            for name,current in second['interfaces'].items():
                old=first['interfaces'][name]
                if (old['index'],old['kind'])!=(current['index'],current['kind']):raise ValueError('CAN interface identity changed')
                change={k:current[k]-old[k] for k in ('rx','tx')};delta[name]=change
                if min(change.values())<0:raise ValueError('CAN counter reset')
                if current['kind']!='vcan' and any(change.values()):reasons.append('physical/unknown CAN traffic: '+name)
            for row in evidence['receivers']:
                device=row['device'];info=second['interfaces'].get(device)
                if info is None or info['kind']!='vcan':reasons.append('physical/unknown CAN receiver: '+device+' '+row['list'])
        except (OSError,ValueError,KeyError,TypeError,subprocess.SubprocessError) as error:
            complete=False;reasons.append('CAN evidence incomplete: '+str(error))
        self.latched=list(dict.fromkeys(self.latched+reasons))
        evidence.update(complete=complete,latched_refusals=self.latched)
        return evidence,tuple(self.latched)


_MONITOR=CanMonitor()


def inspect_can():return _MONITOR.inspect()
