"""The offline tests' sibling checkouts and interpreters come from the environment, with the Orin defaults P4A/P4B were
accepted with (env_paths.py); another host (Xavier's dnx) sets the variables. Never launches Dora."""
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from . import env_paths
from .site_map import load_fixture,site_map_missing

N = Path(__file__).resolve().parents[2]
ORIN = {
    'DORA_SDK_ROOT': '/home/nvidia/.codex/worktrees/123c/open-robot-stack',
    'DORA_SDK_PYTHON': '/home/nvidia/.codex/worktrees/123c/open-robot-stack/.venv/sdk311/bin/python',
    'DORA_NODE_PYTHON': '/home/nvidia/.codex/worktrees/123c/open-robot-stack/.venv/nav311/bin/python',
    'DORA_HUNTER_ROOT': '/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1',
    'DORA_HUNTER_PYTHON': '/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python',
}


@pytest.fixture
def no_env(monkeypatch):
    for name in ORIN:
        monkeypatch.delenv(name, raising=False)
    monkeypatch.delenv('DORA_P4B_SITE_MAP', raising=False)
    return monkeypatch


def test_without_the_environment_the_paths_are_the_orin_checkouts(no_env):
    assert {name: str(env_paths.path(name)) for name in ORIN} == ORIN
    p = env_paths.graph_paths()
    assert p == dict(nav_root=N, sdk_root=Path(ORIN['DORA_SDK_ROOT']), hunter_root=Path(ORIN['DORA_HUNTER_ROOT']),
                     node_python=Path(ORIN['DORA_NODE_PYTHON']), sdk_python=Path(ORIN['DORA_SDK_PYTHON']),
                     hunter_python=Path(ORIN['DORA_HUNTER_PYTHON']), dora_cli=N / 'build-sdk-dora/debug/dora')


@pytest.mark.parametrize('name', sorted(ORIN))
def test_the_environment_overrides_each_path(no_env, name):
    no_env.setenv(name, '/elsewhere/' + name.lower())
    assert env_paths.path(name) == Path('/elsewhere/' + name.lower())
    others = {k: str(env_paths.path(k)) for k in ORIN if k != name}
    assert others == {k: v for k, v in ORIN.items() if k != name}


def test_the_interpreters_do_not_follow_the_sdk_root(no_env):
    # build_execution_v2_tests.sh exports DORA_SDK_ROOT for its SDK pipeline; the nodes' interpreter stays the same
    no_env.setenv('DORA_SDK_ROOT', '/elsewhere/sdk')
    assert str(env_paths.path('DORA_NODE_PYTHON')) == ORIN['DORA_NODE_PYTHON']
    assert str(env_paths.path('DORA_SDK_PYTHON')) == ORIN['DORA_SDK_PYTHON']


def test_the_names_are_the_runtime_runner_s():
    # tools/sdk/test_runtime_v2.py takes the same paths from the same variables (explicit there, defaulted here)
    import ast
    tree = ast.parse((N / 'tools/sdk/test_runtime_v2.py').read_text())
    runner = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign) and n.targets[0].id == 'PATH_ENV')
    assert {name: runner[name] for name in ORIN} == env_paths.GRAPH_KEYS


@pytest.mark.parametrize('value', ['relative/hunter', '~/hunter'])
def test_a_path_that_is_not_absolute_is_an_error(no_env, value):
    no_env.setenv('DORA_HUNTER_ROOT', value)
    with pytest.raises(ValueError, match='DORA_HUNTER_ROOT=%s: an absolute path is required' % value):
        env_paths.path('DORA_HUNTER_ROOT')


def test_an_empty_variable_is_unset(no_env):
    no_env.setenv('DORA_HUNTER_ROOT', '')
    assert str(env_paths.path('DORA_HUNTER_ROOT')) == ORIN['DORA_HUNTER_ROOT']


def test_an_unknown_name_is_an_error():
    with pytest.raises(KeyError):
        env_paths.path('DORA_ROOT')


def test_a_missing_path_skips_naming_its_variable(no_env, tmp_path):
    no_env.setenv('DORA_HUNTER_ROOT', str(tmp_path / 'no-hunter'))
    with pytest.raises(pytest.skip.Exception) as e:
        env_paths.require('DORA_HUNTER_ROOT')
    assert str(e.value) == ('DORA_HUNTER_ROOT=%s is not there: set DORA_HUNTER_ROOT to the hunter-se-dora-node checkout'
                            % (tmp_path / 'no-hunter'))
    no_env.setenv('DORA_HUNTER_ROOT', str(tmp_path))
    assert env_paths.require('DORA_HUNTER_ROOT') == tmp_path


def test_the_p4b_site_map_can_come_from_the_environment(no_env, tmp_path):
    frozen = load_fixture('p4b-v1')['map']['source_dir']
    assert frozen == '/home/nvidia/nvme/dora-lab/tmp/hunter_check/maps/area_3p2x4p6_20261127/site'
    no_env.setenv('DORA_P4B_SITE_MAP', str(tmp_path))
    fix = load_fixture('p4b-v1')
    assert fix['map']['source_dir'] == str(tmp_path)          # prepare_site still checks every file's hash
    assert load_fixture('p4a-v1') == __import__('json').loads((N / 'tests/runtime_v2/fixtures/p4a-v1.json').read_text())


def test_a_missing_site_map_is_a_reason_naming_its_variable(no_env, tmp_path):
    no_env.setenv('DORA_P4B_SITE_MAP', str(tmp_path / 'no-map'))
    assert site_map_missing(load_fixture('p4b-v1')) == (
        'P4B site map %s is not there: set DORA_P4B_SITE_MAP to a copy of it' % (tmp_path / 'no-map'))
    no_env.setenv('DORA_P4B_SITE_MAP', str(tmp_path))
    assert site_map_missing(load_fixture('p4b-v1')) is None


# --- no other host path is hard-coded where the offline suites and their builds read it ---

HOME = '/home/nvidia/'
SCANNED = sorted(p for p in N.glob('tests/runtime_v2/*.py') if p.name != Path(__file__).name) + [N / 'tests/execution_v2/CMakeLists.txt',
                                                     N / 'tests/source_provenance/CMakeLists.txt',
                                                     N / 'tools/profile/tests/test_execution_v2_profile.py']
DATA = {   # test data, not a path the test reads: a refused CLI fallback and a process identity's argv
    'test_isolation_offline.py': ("Path('/home/nvidia/.local/bin/dora')", "'/home/nvidia/nvme/dora-lab/tmp/DORA_NAV-sdk-local/"),
}


def _allowed(path, line):
    if path.name == 'env_paths.py':
        return True                                             # the defaults live here
    if path.name == 'CMakeLists.txt':
        return bool(re.search(r'\bCACHE (PATH|FILEPATH|STRING)\b', line))   # a cache default: -D overrides it
    return any(s in line for s in DATA.get(path.name, ()))


def test_no_hard_coded_home_path_outside_the_defaults():
    bad = ['%s:%d: %s' % (p.relative_to(N), i, line.strip()[:120])
           for p in SCANNED for i, line in enumerate(p.read_text().splitlines(), 1)
           if HOME in line and not _allowed(p, line)]
    assert bad == []


def test_the_graph_modules_keep_the_names_other_modules_import():
    from . import test_graph_p4b_offline as p4b
    assert (p4b.N, p4b.H) == (p4b.PATHS['nav_root'], p4b.PATHS['hunter_root'])


def test_the_source_tests_script_follows_the_hunter_variables():
    text = (N / 'tools/sdk/build_source_tests.sh').read_text()
    assert '"${DORA_HUNTER_P1_ROOT:-${DORA_HUNTER_ROOT:-/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1}}"' in text
    assert '"${DORA_HUNTER_P1_PYTHON:-${DORA_HUNTER_PYTHON:-/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python}}"' in text


def test_the_builds_take_dora_and_python_from_cache_variables():
    ev2 = (N / 'tests/execution_v2/CMakeLists.txt').read_text()
    assert re.search(r'set\(NAV_TEST_PYTHON "[^"]+" CACHE FILEPATH ', ev2)
    assert 'add_test(NAME runtime_v2_routes COMMAND "${NAV_TEST_PYTHON}" "${NAV_ROOT}/tests/runtime_v2/check_routes.py")' in ev2
    assert 'target_include_directories(test_source_bootstrap PRIVATE "${NAV_ROOT}/contracts/cpp/include" ' \
           '"${DORA_ROOT}/include")' in ev2
    # DORA_ROOT is a cache variable before its first use (source_provenance sets the same default)
    first_use = ev2.index('${DORA_ROOT}')
    assert re.search(r'set\(DORA_ROOT "[^"]+" CACHE PATH ', ev2[:first_use])
    sp = (N / 'tests/source_provenance/CMakeLists.txt').read_text()
    for var in ('NAV_DEPENDENCY_PREFIX', 'DORA_ROOT'):
        assert re.search(r'set\(%s "[^"]+" CACHE PATH ' % var, sp)


# --- the CMake builds: -D, else the environment, else the Orin default (configure only, nothing is built) ---

CMAKE = shutil.which('cmake')
needs_cmake = pytest.mark.skipif(CMAKE is None, reason='cmake not on PATH')
HOST_VARS = ('DORA_ROOT', 'NAV_TEST_PYTHON', 'NAV_DEPENDENCY_PREFIX')


def configure(src, build, env, *defs):
    env = {k: v for k, v in os.environ.items() if k not in HOST_VARS} | env
    return subprocess.run([CMAKE, '-S', str(N / src), '-B', str(build), *defs], env=env, capture_output=True, text=True,
                          timeout=300)


def cached(build, name):
    for line in (build / 'CMakeCache.txt').read_text().splitlines():
        if line.startswith(name + ':'):
            return line.split('=', 1)[1]


@needs_cmake
def test_execution_v2_takes_dora_root_and_python_from_the_environment_unless_given(tmp_path):
    env = dict(DORA_ROOT=str(tmp_path / 'env-dora'), NAV_TEST_PYTHON=str(tmp_path / 'env-python'))
    r = configure('tests/execution_v2', tmp_path / 'env', env, '-DNAV_EXEC_STAGE=1')
    assert r.returncode == 0, r.stderr[-2000:]
    assert (cached(tmp_path / 'env', 'DORA_ROOT'), cached(tmp_path / 'env', 'NAV_TEST_PYTHON')) == tuple(env.values())
    r = configure('tests/execution_v2', tmp_path / 'cli', env, '-DNAV_EXEC_STAGE=1', '-DDORA_ROOT=/cli/dora',
                  '-DNAV_TEST_PYTHON=/cli/python')
    assert r.returncode == 0, r.stderr[-2000:]
    assert (cached(tmp_path / 'cli', 'DORA_ROOT'), cached(tmp_path / 'cli', 'NAV_TEST_PYTHON')) == ('/cli/dora', '/cli/python')
    r = configure('tests/execution_v2', tmp_path / 'orin', dict(DORA_ROOT='', NAV_TEST_PYTHON=''), '-DNAV_EXEC_STAGE=1')
    assert r.returncode == 0, r.stderr[-2000:]
    assert (cached(tmp_path / 'orin', 'DORA_ROOT'), cached(tmp_path / 'orin', 'NAV_TEST_PYTHON')) == (
        '/home/nvidia/nvme/dora-lab/deps/install/dora', ORIN['DORA_NODE_PYTHON'])


@needs_cmake
def test_source_provenance_takes_its_prefixes_from_the_environment(tmp_path):
    deps = Path(os.environ.get('NAV_DEPENDENCY_PREFIX') or '/home/nvidia/nvme/dora-lab/deps/install')
    if not deps.is_dir():
        pytest.skip('no native dependency prefix: set NAV_DEPENDENCY_PREFIX')
    (tmp_path / 'deps').symlink_to(deps)
    env = dict(NAV_DEPENDENCY_PREFIX=str(tmp_path / 'deps'), DORA_ROOT=str(tmp_path / 'no-dora'))
    r = configure('tests/source_provenance', tmp_path / 'b', env, '-DNAV_SOURCE_TASK=2')
    assert r.returncode != 0 and cached(tmp_path / 'b', 'NAV_DEPENDENCY_PREFIX') == str(tmp_path / 'deps')
    message = ' '.join(r.stderr.split())
    assert 'Dora C SDK unavailable at %s:' % (tmp_path / 'no-dora') in message, r.stderr[-2000:]
    assert 'a build directory keeps the DORA_ROOT it was first configured with' in message
