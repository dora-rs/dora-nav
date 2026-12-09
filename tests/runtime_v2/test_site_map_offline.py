"""Site map preparation for P4B (design §19.5): hash-pinned copy, fitted floor, cleaned point cloud."""
import shutil
from pathlib import Path
import numpy as np
import pytest
from .site_map import load_fixture,prepare_site,clean_points,floor_z,floor_attitude,read_pcd,site_map_missing

FIX=load_fixture('p4b-v1')
SRC=Path(FIX['map']['source_dir'])
needs_map=pytest.mark.skipif(site_map_missing(FIX) is not None,reason=str(site_map_missing(FIX)))


def test_floor_z_and_attitude_follow_the_plane():
    plane=(0.01665,0.01720,-0.09394)
    assert floor_z(plane,1.0,2.0)==pytest.approx(0.01665+0.0344-0.09394)
    roll,pitch=floor_attitude(plane,0.0)
    # facing +x: nose up the +x slope is negative pitch in ROS (z-up, y-left) convention
    assert pitch==pytest.approx(-np.arctan(0.01665),abs=1e-4) and roll==pytest.approx(np.arctan(0.01720),abs=1e-4)
    roll90,pitch90=floor_attitude(plane,np.pi/2)
    assert pitch90==pytest.approx(-np.arctan(0.01720),abs=1e-4) and roll90==pytest.approx(-np.arctan(0.01665),abs=1e-4)


def test_clean_removes_only_boxed_points_above_floor():
    plane=(0.0,0.0,-0.1)
    # heights above the floor: 0, 0.08 (kept), 0.6 (dropped), 0.6 outside the box (kept), exactly 0.10 (dropped)
    pts=np.array([[0,0,-0.1,1],[0,0,-0.02,1],[0,0,0.5,1],[2,2,0.5,1],[0.05,0.05,0.0,1]],float)
    out=clean_points(pts,[[-0.1,-0.1,0.1,0.1]],plane,0.10)
    assert out.tolist()==[[0,0,-0.1,1],[0,0,-0.02,1],[2,2,0.5,1]]
    assert clean_points(pts,[],plane,0.10).shape==pts.shape


@needs_map
def test_floor_fit_matches_reviewed_plane():
    a,b,c=FIX['map']['floor_plane']
    assert abs(a-0.01665)<=0.002 and abs(b-0.01720)<=0.002 and abs(c+0.09394)<=0.005
    import sys
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools/map'))
    from pcd_to_grid import fit_floor_plane
    pts=read_pcd(SRC/'map.pcd')[:,:3]
    fa,fb,fc,_=fit_floor_plane(pts,FIX['map']['floor_plane_bounds'])
    assert (fa,fb,fc)==pytest.approx((a,b,c),abs=1e-9)


@needs_map
def test_prepare_site_writes_pinned_clean_cloud(tmp_path):
    site=prepare_site(tmp_path/'site',FIX)
    raw=read_pcd(site.raw_pcd);clean=read_pcd(site.clean_pcd)
    assert site.sha256['clean_pcd']==FIX['map']['sha256']['clean_pcd']
    assert len(raw)-len(clean)==FIX['map']['clean_removed_points']>0
    assert site.plane==tuple(FIX['map']['floor_plane'])
    assert {p.name for p in (tmp_path/'site').iterdir()}>={'map.pcd','map.pgm','map.yaml'}
    assert site.clean_pcd==tmp_path/'site/map.pcd'


@needs_map
def test_prepare_site_refuses_hash_mismatch(tmp_path):
    bad=tmp_path/'src';shutil.copytree(SRC,bad)
    data=bytearray((bad/'map.pgm').read_bytes());data[-1]^=1;(bad/'map.pgm').write_bytes(bytes(data))
    fix=dict(FIX,map=dict(FIX['map'],source_dir=str(bad)))
    with pytest.raises(ValueError,match='map hash'):
        prepare_site(tmp_path/'site',fix)
    assert not (tmp_path/'site/map.pcd').exists()
