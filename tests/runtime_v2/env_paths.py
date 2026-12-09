"""Where the offline runtime tests find the checkouts and interpreters next to this Nav checkout.

Each comes from the environment variable of its name, else from the Orin path that P4A/P4B were accepted with, so an
Orin run with no variable set is unchanged; an empty variable counts as unset. Another host (Xavier's dnx) sets the
variables. The names are the ones the P4 runtime runner tools/sdk/test_runtime_v2.py reads (DORA_SDK_ROOT,
DORA_SDK_PYTHON, DORA_NODE_PYTHON, DORA_HUNTER_ROOT, DORA_HUNTER_PYTHON; build_execution_v2_tests.sh requires four of
them). The interpreters do not follow DORA_SDK_ROOT: a checkout need not hold its own .venv.
"""
import os
from pathlib import Path

NAV_ROOT = Path(__file__).resolve().parents[2]
_SDK = '/home/nvidia/.codex/worktrees/123c/open-robot-stack'
ORIN = {
    'DORA_SDK_ROOT': _SDK,
    'DORA_SDK_PYTHON': _SDK + '/.venv/sdk311/bin/python',
    'DORA_NODE_PYTHON': _SDK + '/.venv/nav311/bin/python',
    'DORA_HUNTER_ROOT': '/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1',
    'DORA_HUNTER_PYTHON': '/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python',
}
WHAT = {
    'DORA_SDK_ROOT': 'the open-robot-stack SDK checkout',
    'DORA_SDK_PYTHON': "the SDK's Python 3.11 interpreter",
    'DORA_NODE_PYTHON': "the Python 3.11 interpreter with dora-rs for the graphs' Python nodes",
    'DORA_HUNTER_ROOT': 'the hunter-se-dora-node checkout',
    'DORA_HUNTER_PYTHON': "the Hunter package's test interpreter",
}
GRAPH_KEYS = {'DORA_SDK_ROOT': 'sdk_root', 'DORA_HUNTER_ROOT': 'hunter_root', 'DORA_NODE_PYTHON': 'node_python',
              'DORA_SDK_PYTHON': 'sdk_python', 'DORA_HUNTER_PYTHON': 'hunter_python'}


TRACER_STANDIN = NAV_ROOT / 'tests/execution_v2/packages/tracer_mini_standin'


def tracer_root():
    """DORA_TRACER_ROOT, the tracer-mini-dora-node checkout the Tracer graph (graph.TRACER_MINI) takes its robot profile,
    driver description and chassis node (tests/runtime_v2/node.py) from; else the in-tree stand-in package, which has
    the descriptions but no chassis node, so its graph prepares and validates but cannot run. Not a runner name."""
    value = os.environ.get('DORA_TRACER_ROOT') or str(TRACER_STANDIN)
    if not os.path.isabs(value):
        raise ValueError('DORA_TRACER_ROOT=%s: an absolute path is required' % value)
    return Path(value)


def path(name):
    """The path in environment variable name, else its Orin default; KeyError for a name this module does not own,
    ValueError for a value that is not an absolute path (the graphs write these paths into their nodes)."""
    default = ORIN[name]
    value = os.environ.get(name) or default
    if not os.path.isabs(value):
        raise ValueError('%s=%s: an absolute path is required' % (name, value))
    return Path(value)


def require(name, module=False):
    """path(name), skipping the test (the whole module with module=True) when it is not there, naming the variable."""
    p = path(name)
    if not p.exists():
        import pytest
        pytest.skip('%s=%s is not there: set %s to %s' % (name, p, name, WHAT[name]), allow_module_level=module)
    return p


def _graph_paths(get):
    return dict(nav_root=NAV_ROOT, **{key: get(name) for name, key in GRAPH_KEYS.items()},
                dora_cli=NAV_ROOT / 'build-sdk-dora/debug/dora')


def graph_paths():
    """The paths prepare_graph / prepare_graph_p4b take, from the environment (the runtime runner requires them all
    explicitly instead, and its own DORA_SDK_CLI)."""
    return _graph_paths(path)


def orin_graph_paths():
    """The same with every Orin default, whatever the environment says."""
    return _graph_paths(lambda name: Path(ORIN[name]))
