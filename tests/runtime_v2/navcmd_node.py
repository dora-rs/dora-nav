"""Test-only transparent Node tracing around the unchanged production navcmd main."""
# Orin P4A shakedown 4: once in ~84 starts navcmd never reached its Dora connection and
# left no output. If Node() has not returned by then, dump every thread's Python stack.
STARTUP_DUMP_S=10


def arm_startup_dump(directory,timeout_s):
    """Dump all thread stacks to directory/startup-stack.txt unless disarmed in time."""
    import faulthandler
    from pathlib import Path
    path=Path(directory)/'startup-stack.txt';path.parent.mkdir(parents=True,exist_ok=True)
    out=path.open('w');faulthandler.dump_traceback_later(timeout_s,exit=False,file=out)
    def disarm():
        if out.closed:return
        faulthandler.cancel_dump_traceback_later();out.close()
        if path.stat().st_size==0:path.unlink()
    return disarm


def main():
    import os
    from pathlib import Path
    disarm=arm_startup_dump(Path(os.environ['NAV_TEST_TRACE_PATH']).parent,STARTUP_DUMP_S)
    import time
    import dora
    import nav_command
    from .trace import TracedNode
    from .artifacts import ArtifactWriter
    path=Path(os.environ['NAV_TEST_TRACE_PATH']);writer=ArtifactWriter(path.parent)
    from execution_v2 import ExecutionRelayV2
    original_abort=ExecutionRelayV2._abort
    original_reply=ExecutionRelayV2._reply
    def observed_reply(self,peer,rid,ok,value=None,error=None):
        original_reply(self,peer,rid,ok,value,error)
        if ok and isinstance(value,dict) and 'sources' in value:
            stamps={key: sample['value'].get('source_timestamp')
                    for key,sample in value['sources'].items()}
            writer.record(dict(kind='state_reply',at_ns=time.monotonic_ns(),sources=stamps))
    def observed_abort(self,reason):
        was_failed=self.failed
        original_abort(self,reason)
        if not was_failed:writer.record(dict(kind='relay_abort',reason=self.reason,at_ns=time.monotonic_ns()))
    ExecutionRelayV2._abort=observed_abort
    ExecutionRelayV2._reply=observed_reply
    original=dora.Node
    def connected():
        node=original();disarm()
        return TracedNode(node,'navcmd',writer.record,time.monotonic_ns)
    dora.Node=connected
    clean=False
    try:
        nav_command.main();clean=True
    finally:
        disarm()
        dora.Node=original
        ExecutionRelayV2._abort=original_abort
        ExecutionRelayV2._reply=original_reply
        writer.finalize(dict(passed=False,node_exit_clean=clean,runtime_acceptance=False))

if __name__=='__main__':main()
