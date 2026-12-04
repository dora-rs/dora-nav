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
    original=dora.Node;dora.Node=lambda:TracedNode(original(),'navcmd',writer.record,time.monotonic_ns)
    clean=False
    try:
        nav_command.main();clean=True
    finally:
        dora.Node=original;writer.finalize(dict(passed=False,node_exit_clean=clean,runtime_acceptance=False))

if __name__=='__main__':main()
