"""navcmd startup-stall evidence (Orin P4A shakedown 4 scan_silent).

Once in about 84 graph starts, navcmd never initialized its Dora connection: 12 nodes
were ready, the dataflow never started and the barrier timed out after 19 s, with no
output from navcmd. Its trace writer existed, so the stall was between the wrapper's
setup and Dora's Node(). The wrapper now dumps every thread's Python stack beside the
trace if Node() has not returned within STARTUP_DUMP_S, and leaves no file otherwise.
No product code changes; no graph is launched here.
"""
import sys
import time
import types
from . import navcmd_node


def test_startup_stall_dumps_every_thread_stack(tmp_path):
    disarm=navcmd_node.arm_startup_dump(tmp_path,0.2)
    time.sleep(0.6)
    disarm()
    text=(tmp_path/'startup-stack.txt').read_text()
    assert 'test_startup_stall_dumps_every_thread_stack' in text and 'Thread' in text


def test_connected_startup_leaves_no_dump(tmp_path):
    disarm=navcmd_node.arm_startup_dump(tmp_path,0.3)
    disarm()
    time.sleep(0.5)
    assert not (tmp_path/'startup-stack.txt').exists()


def test_wrapper_arms_before_imports_and_disarms_once_dora_connects(tmp_path,monkeypatch):
    trace=tmp_path/'trace/navcmd/receive.jsonl'
    monkeypatch.setenv('NAV_TEST_TRACE_PATH',str(trace))
    seen={}
    class Node:
        def __iter__(self):return iter(())
    dora=types.ModuleType('dora');dora.Node=Node
    def main():
        import dora as module
        seen['before']=(trace.parent/'startup-stack.txt').exists()
        module.Node()
        seen['after']=(trace.parent/'startup-stack.txt').exists()
    nav_command=types.ModuleType('nav_command');nav_command.main=main
    execution_v2=types.ModuleType('execution_v2')
    class ExecutionRelayV2:
        def _abort(self,reason):pass
        def _reply(self,peer,rid,ok,value=None,error=None):pass
    execution_v2.ExecutionRelayV2=ExecutionRelayV2
    for name,module in (('dora',dora),('nav_command',nav_command),('execution_v2',execution_v2)):
        monkeypatch.setitem(sys.modules,name,module)
    navcmd_node.main()
    assert navcmd_node.STARTUP_DUMP_S==10
    assert seen=={'before':True,'after':False}
    assert (trace.parent/'manifest.json').is_file() and dora.Node is Node
