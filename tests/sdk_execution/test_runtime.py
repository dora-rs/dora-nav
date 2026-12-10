"""Opt-in actual Dora process test, using only synthetic chassis feedback."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import uuid
import pytest
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/profile'))
from profile_lib.render_configs import render_execution_configs
from profile_lib.wiring import check_safety,Port,wire_execution_ports

def free_udp():
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1',0));return sock.getsockname()[1]

def prepare(tmp,python,*,planner=False):
    profile=yaml.safe_load((ROOT/'tests/sdk_execution/profile.yaml').read_text())
    # Runtime margins differ from the deterministic 100ms fake-clock vector.
    profile['gate']['lease_ns']='300000000'
    profile['gate']['source_max_age_ns']='500000000'
    profile['navcmd']['port']=free_udp()
    profile['navcmd']['relay_timeout_ns']=2000000000
    config=render_execution_configs(profile)
    for name,value in config.items():
        path=tmp/(name+'.json');path.write_text(json.dumps(value));path.chmod(0o600)
    py=lambda name,script,inputs,outputs,**extra:dict(id=name,path=python,args=str(script),inputs=inputs,outputs=outputs,**extra)
    node=lambda name,binary,inputs,outputs:dict(id=name,path=str(ROOT/'build-sdk-contract'/binary),args=str(tmp/(name+'.json')),inputs=inputs,outputs=outputs)
    nodes=[
      py('navcmd',ROOT/'modules/interface/nav_command/nav_command.py',dict(tick='dora/timer/millis/10',goal_status='tracker/goal_status',trust='world/trust',pose='world/pose',gate='cmd_gate/state',chassis='world/state',execution_reply='cmd_gate/execution_reply'),['arm','estop','goal','initialpose','cancel_request','execution_control'],env=dict(NAV_EXECUTION_CONFIG=str(tmp/'navcmd.json'),NAV_COMMAND_PORT=str(free_udp()))),
      node('goal_resume','modules/interface/goal_resume_dora/goal_resume_dora_node',dict(goal='navcmd/goal',goal_status='tracker/goal_status',trust='world/trust',refine_state='world/refine_state',gate_cancel='cmd_gate/cancel',tick='dora/timer/millis/20'),['goal']),
      py('tracker',ROOT/'tests/sdk_execution/constant_tracker.py',dict(goal='goal_resume/goal',cancel='cmd_gate/cancel',tick='dora/timer/millis/20'),['cmd_vel','goal_status']),
      node('cmd_gate','modules/safety/cmd_gate_dora/cmd_gate_dora_node',dict(cmd_vel='tracker/cmd_vel',status='world/trust',chassis='world/state',arm='navcmd/arm',estop='navcmd/estop',cancel_request='navcmd/cancel_request',execution_control='navcmd/execution_control',tick='dora/timer/millis/20'),['cmd_vel','state','cancel','execution_reply']),
      py('world',ROOT/'tests/sdk_execution/sim_world.py',dict(cmd_vel='cmd_gate/cmd_vel',arm='navcmd/arm',estop='navcmd/estop',tick='dora/timer/millis/10'),['state','trust','pose','refine_state'],env=dict(SDK_SIM_LOG=str(tmp/'velocity.jsonl'))),
    ]
    if planner:
        # Empty synthetic map: real planning/controller software, no sensor or
        # physical clearance claim. Existing fixtures keep the faulty tracker.
        (tmp/'map.pgm').write_bytes(b'P5\n100 100\n255\n'+bytes([255])*10000)
        (tmp/'map.yaml').write_text('image: map.pgm\nresolution: 0.1\norigin: [-5.0, -5.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        astar=json.loads((ROOT/'modules/planner/global_planner/astar_planner_dora/config/astar_planner_config.json').read_text())
        astar.update(map_yaml=str(tmp/'map.yaml'),robot_radius=.1,inflation_radius=.1,resample_m=.1)
        (tmp/'planner.json').write_text(json.dumps(astar))
        rpp=json.loads((ROOT/'modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_default.json').read_text())
        rpp.update(xy_goal_tolerance=.05,desired_linear_vel=.2,lookahead_dist=.2,min_lookahead_dist=.2,approach_velocity_scaling_dist=.15)
        (tmp/'tracker.json').write_text(json.dumps(rpp))
        nodes=[n for n in nodes if n['id']!='tracker']
        nodes.append(node('planner','modules/planner/global_planner/astar_planner_dora/astar_planner_dora_node',dict(pose='world/pose',goal='goal_resume/goal',cancel='cmd_gate/cancel',goal_status='tracker/goal_status',tick='dora/timer/millis/50'),['path']))
        nodes.append(node('tracker','modules/planner/local_planner/pure_pursuit_dora/pure_pursuit_dora_node',dict(goal='goal_resume/goal',path='planner/path',pose='world/pose',cancel='cmd_gate/cancel',tick='dora/timer/millis/20'),['cmd_vel','goal_status']))
    roles=dict(navcmd='spine.navcmd' ,goal_resume='spine.resume',tracker='tracker',cmd_gate='spine.gate',world='chassis')
    if planner:roles['planner']='path_source'
    nodes,ports=wire_execution_ports(nodes,roles,'world',{'tracker.cmd_vel':Port('tracker/cmd_vel','cmd_vel/v1','fixture')})
    check_safety(nodes,roles,'world',ports)
    flow=tmp/'dataflow.yaml';flow.write_text(yaml.safe_dump(dict(nodes=nodes),sort_keys=False))
    return flow,config['navcmd']

class Rpc:
    def __init__(self,config):
        self.config=config;self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.sock.settimeout(.25)
    def call(self,op,params=None):
        rid=str(uuid.uuid4());payload=dict(v='nav-exec/1',id=rid,token=self.config['token'],op=op,params=params or {})
        self.sock.sendto(json.dumps(payload).encode(),('127.0.0.1',self.config['port']))
        end=time.monotonic()+3
        while time.monotonic()<end:
            try:value=json.loads(self.sock.recv(65535))
            except socket.timeout:continue
            if value.get('id')==rid:return value
        raise TimeoutError(op)
    def close(self):self.sock.close()

def until(fn,timeout=8):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        result=fn()
        if result:return result
        time.sleep(.02)
    raise AssertionError('condition did not converge')

def test_real_gate_stops_after_issuer_disappears_while_tracker_keeps_sending(tmp_path):
    missing=[k for k in ('DORA_SDK_CLI','DORA_SDK_PYTHON') if not os.environ.get(k)]   # empty counts as unset
    if missing:pytest.skip(f"set {' and '.join(missing)} and build build-sdk-contract first (tests/sdk_execution/README.md)")
    cli=os.environ['DORA_SDK_CLI'];python=os.environ['DORA_SDK_PYTHON']
    flow,config=prepare(tmp_path,python)
    log=(tmp_path/'dora.log').open('w')
    proc=subprocess.Popen([cli,'run',str(flow),'--stop-after','25s'],cwd=tmp_path,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rpc=Rpc(config)
    try:
        def ready():
            assert proc.poll() is None,(tmp_path/'dora.log').read_text()
            try:return rpc.call('describe')['value']
            except TimeoutError:return None
        description=until(ready,15)
        state=until(lambda:rpc.call('read_state')['value']['sources'].get('chassis'))
        assert state['value']['source_id']=='simulated-encoder' and state['value']['simulated'] is True
        assert state['value']['source_timestamp']['clock_domain']==description['boot_id']
        assert rpc.call('revoke',dict(control_epoch='1'))['ok']
        until(lambda:rpc.call('evidence')['ok'])
        assert rpc.call('rearm',dict(expected_epoch='1',new_epoch='2',reason='simulation contract test'))['ok']
        context=dict(robot_id='sdk-sim-base',resource='base',task_id='task-runtime',backend_goal_id='goal-runtime',backend_instance=description['backend_instance'],control_epoch='2',boot_id=description['boot_id'],hard_deadline_ns=str(time.monotonic_ns()+5000000000),limits=dict(linear_speed_m_s=.2,angular_speed_rad_s=.3))
        assert rpc.call('dispatch',dict(goal=dict(id='goal-runtime',source='sdk',frame='map',x=1.,y=0.,execution=context)))['ok']
        renewal=dict(context,sequence='1',valid_until_ns=str(time.monotonic_ns()+300000000))
        # A separate lease issuer sends exactly once and exits. Persistent
        # tracker output remains alive in the dataflow after issuer death.
        packet=json.dumps(dict(v='nav-exec/1',id='single-renewal',token=config['token'],op='renew',params=renewal))
        child_code='import socket,sys; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.sendto(sys.argv[2].encode(),("127.0.0.1",int(sys.argv[1])))'
        subprocess.run([python,'-c',child_code,str(config['port']),packet],check=True,timeout=5)
        def values():
            p=tmp_path/'velocity.jsonl'
            return [json.loads(line) for line in p.read_text().splitlines()] if p.exists() else []
        until(lambda:any(v['linear']>0 for v in values()))
        until(lambda:rpc.call('state').get('value',{}).get('armed') is False)
        until(lambda:bool(values()) and values()[-1]['linear']==0 and values()[-1]['angular']==0)
        v=values();moving=[x for x in v if x['linear']>0]
        assert moving and all(x['linear']<=.2 and abs(x['angular'])<=.3 for x in moving)
        assert v[-1]['linear']==0 and v[-1]['angular']==0
        assert moving[-1]['at_ns']<=int(renewal['valid_until_ns'])+300000000 # software scheduling margin only
        assert rpc.call('renew',dict(renewal,sequence='2',valid_until_ns=str(time.monotonic_ns()+200000000)))['ok'] is False
        assert proc.poll() is None # graph and faulty tracker still alive
        (tmp_path/'result.json').write_text(json.dumps(dict(simulated=True,moving_samples=len(moving),lease_issuer_exited=True,final_zero=True)))
    finally:
        rpc.close()
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=3)
        log.close()


def test_planner_fixture_uses_actual_astar_and_rpp(tmp_path):
    flow,_=prepare(tmp_path,sys.executable,planner=True)
    nodes={n['id']:n for n in yaml.safe_load(flow.read_text())['nodes']}
    assert nodes['planner']['path'].endswith('/astar_planner_dora_node')
    assert nodes['tracker']['path'].endswith('/pure_pursuit_dora_node')
    assert nodes['tracker']['inputs']['path']=='planner/path'
    assert nodes['cmd_gate']['inputs']['cmd_vel']=='tracker/cmd_vel'
