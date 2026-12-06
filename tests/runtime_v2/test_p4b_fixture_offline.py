"""P4B frozen fixture (design §19.6): safety values are P4A's, only the LiDAR role is renamed."""
from .site_map import load_fixture

HARNESS_KEYS={'source_bootstrap','startup','task','graph'}


def test_p4b_safety_values_equal_p4a():
    a,b=load_fixture('p4a-v1'),load_fixture('p4b-v1')
    for key in ('periods_ns','feedback','stop','queues','geometry','repeats','trace_caps_bytes'):
        assert b[key]==a[key],key
    # The one P4B difference (user decision 2026-12-05, shakedown 7): the final_heading case's yaw tolerance, 0.02 rad
    # in P4A with exact simulated localization, is 0.04 rad against the real localization (heading error up to 2 deg).
    final={'final_heading_yaw_tolerance','final_heading_planner_yaw_tolerance'}
    assert {k:v for k,v in b['controller'].items() if k not in final}=={k:v for k,v in a['controller'].items() if k not in final}
    assert set(b['controller'])==set(a['controller']) and {k:(a['controller'][k],b['controller'][k]) for k in final}=={k:(.02,.04) for k in final}
    roles=dict(a['source_roles']);roles['scan']=roles.pop('lidar')
    assert b['source_roles']==roles
    safety={k:v for k,v in a['budgets_ns'].items() if k not in HARNESS_KEYS}
    assert {k:b['budgets_ns'][k] for k in safety}==safety
    assert set(b['budgets_ns'])==set(a['budgets_ns'])


def test_harness_limits_name_only_harness_budgets():
    b=load_fixture('p4b-v1')
    # Frozen after the shakedowns (Task 11 Step 3): the unchanged graph 240 / source_bootstrap 10 / startup 20 / task
    # 180 s are >=2x the maxima measured in shakedowns 6 and 9 (77.2 / 2.42 / 5.22 / 67.6 s).
    assert set(b['harness_limits']['keys'])==HARNESS_KEYS and b['harness_limits']['frozen'] is True


def test_p4b_identity_and_simulation_constants():
    b=load_fixture('p4b-v1')
    assert (b['schema'],b['revision'],b['simulated'],b['runtime_window_approved'])==('test.p4b.fixture/v1','p4b-v1',True,False)
    assert b['noise']['gyro_rad_s']<=0.001
    assert b['pose_gross']=={'xy_m':0.20,'yaw_deg':5.0} and b['reloc_offset']=={'xy_m':1.0,'yaw_deg':90.0}
    assert b['map']['sha256']['pcd']=='c4d077b72f1991fd1b370e6e6f29e496ade5d8e3ead8dbafa563baa7dd3d6a0e'
    assert b['map']['sha256']['pgm']=='5b835f6e174d98dc8b55e17f18a026a16043c0ccdbfce56ed07ccb0ff219f876'
    assert b['map']['sha256']['yaml']=='e2bfcd4cdfc505a7a6554865efadd9579bbf17c63f5d886f4aec30ee46e1df90'
    assert b['map']['clear_boxes']==[[-0.40,-1.10,0.45,-0.40],[-0.55,0.05,-0.40,0.20]]
    assert b['map']['clear_z_min']==0.10 and b['map']['obstacle_band']==[0.10,0.60]
