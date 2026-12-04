"""Test-only transparent Node tracing around the unchanged production navcmd main."""
def main():
    import os
    import time
    from pathlib import Path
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
    original=dora.Node;dora.Node=lambda:TracedNode(original(),'navcmd',writer.record,time.monotonic_ns)
    clean=False
    try:
        nav_command.main();clean=True
    finally:
        dora.Node=original
        ExecutionRelayV2._abort=original_abort
        ExecutionRelayV2._reply=original_reply
        writer.finalize(dict(passed=False,node_exit_clean=clean,runtime_acceptance=False))

if __name__=='__main__':main()
