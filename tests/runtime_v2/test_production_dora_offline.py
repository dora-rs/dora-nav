"""P4B's Dora fixes A and B as the production render carries them (robot_profile 1.5 dora:), against the P4B graph's
own values, and the P4A/P4B graphs kept as they were accepted. Never launches Dora."""
import json
from pathlib import Path

import yaml

from . import graph, graph_p4b
from profile_lib.render_dataflow import zenoh_overlay

N = Path(__file__).resolve().parents[2]
HUNTER_NAV = N / 'tests/render_baseline/90c80de-packages/agilex_hunter_se__agilex_hunter_lab_20261127__nav'
P4B_BLOCK = 'dora:\n  shared_memory_pool_size: {rslidar: 64MiB, super_lio: 64MiB}\n  zenoh_real_time_queue: 16\n'


def test_the_hunter_package_render_carries_p4b_s_pools_and_overlay():
    # the render oracle of the Hunter package (tests/render_baseline/90c80de-packages.json names its commit)
    text = (HUNTER_NAV / 'hunter-nav.gen.yml').read_text()
    for token in ('@CORE@', '@PKG@', '@WS@'):     # the snapshot's root tokens (profile_lib.matrix.normalize_text)
        text = text.replace(token, '/' + token.strip('@').lower())
    flow = yaml.safe_load(text)
    pools = {n['id']: n['shared_memory_pool_size'] for n in flow['nodes'] if 'shared_memory_pool_size' in n}
    assert pools == graph_p4b.SHM_POOL_BYTES
    assert json.loads((HUNTER_NAV / 'gen' / graph_p4b.OVERLAY_FILE).read_text()) == graph_p4b.ZENOH_OVERLAY
    assert 'ZENOH_OVERLAY=gen/%s\n' % graph_p4b.OVERLAY_FILE in (HUNTER_NAV / 'gen/bringup.env').read_text()
    assert all('DORA_ZENOH_CONFIG_OVERLAY' not in (n.get('env') or {}) for n in flow['nodes'])


def test_the_renderer_s_overlay_is_p4b_s():
    assert zenoh_overlay({'dora': {'zenoh_real_time_queue': 16}}) == graph_p4b.ZENOH_OVERLAY


def test_the_p4_graphs_leave_the_profile_s_dora_block_out(tmp_path):
    # P4A keeps Dora's defaults; P4B keeps the settings it was accepted with (its pools, the overlay in `dora run`'s
    # launch env), whatever the Hunter package's profile says
    src = Path(__file__).resolve().parents[2] / 'robots/hunter_se/robot.yaml'
    robots = tmp_path / 'robots' / 'agilex_hunter_se'
    robots.mkdir(parents=True)
    (robots / 'robot.yaml').write_text(src.read_text().replace('robot: hunter_se\n', 'robot: agilex_hunter_se\n', 1)
                                       + '\n' + P4B_BLOCK)
    robot = graph.hunter_robot(tmp_path)
    assert robot['robot'] == 'agilex_hunter_se' and robot['dora'] is None
    assert graph_p4b.hunter_robot is graph.hunter_robot
