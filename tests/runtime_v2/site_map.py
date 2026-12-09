"""The P4B site (design §19.5): a hash-pinned copy of the Hunter test-area map, its fitted floor plane and the
cleaned point cloud that rendering, HDL and loc_refine share (the planner keeps map.pgm).

The map is never committed: prepare_site copies it from the Orin copy named in the fixture (or from
DORA_P4B_SITE_MAP, the same files on another host), checks every hash before and after the copy, and refuses on any
mismatch. The cleaned cloud drops the points at least clear_z_min
above the fitted floor inside the site's two clear boxes (a person beside the start and one stray cell, both
already cleared from map.pgm), the same rule as pcd_to_grid.py --clear-box with --z-min 0.10.
"""
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import numpy as np

FIXTURES=Path(__file__).resolve().parent/'fixtures'
PCD_FIELDS=('x','y','z','intensity')


def load_fixture(name):
    """A frozen runtime fixture by revision name ('p4a-v1' / 'p4b-v1'). DORA_P4B_SITE_MAP replaces only where the P4B
    map is read from: the fixture file and the hashes prepare_site checks stay as they are."""
    fixture=json.loads((FIXTURES/f'{name}.json').read_text())
    override=os.environ.get('DORA_P4B_SITE_MAP')
    if 'source_dir' in fixture.get('map',{}) and override:
        if not os.path.isabs(override):raise ValueError(f'DORA_P4B_SITE_MAP={override}: an absolute path is required')
        fixture['map']['source_dir']=override
    return fixture


def site_map_missing(fixture):
    """Why the fixture's site map cannot be read on this host (a test's skip reason), or None."""
    src=Path(fixture['map']['source_dir'])
    return None if src.is_dir() else f'P4B site map {src} is not there: set DORA_P4B_SITE_MAP to a copy of it'


def floor_z(plane,x,y):
    a,b,c=plane
    return a*x+b*y+c


def floor_attitude(plane,yaw):
    """(roll, pitch) of a body resting on the plane z = a x + b y + c with heading yaw (ROS z-up, ZYX)."""
    a,b,_=plane
    z=np.array([-a,-b,1.0]);z/=np.linalg.norm(z)
    f=np.array([math.cos(yaw),math.sin(yaw),a*math.cos(yaw)+b*math.sin(yaw)]);x=f/np.linalg.norm(f)
    y=np.cross(z,x)
    pitch=-math.asin(max(-1.0,min(1.0,x[2])))
    roll=math.atan2(y[2],z[2])
    return roll,pitch


def floor_attitudes(plane,yaw):
    """floor_attitude for an array of headings at once: (roll, pitch) arrays (P4B review C2: one closed-form pass per
    scan instead of one scalar solve per column)."""
    a,b,_=plane
    z=np.array([-a,-b,1.0]);z/=np.linalg.norm(z)
    c,s=np.cos(yaw),np.sin(yaw)
    f=np.stack([c,s,a*c+b*s],axis=-1);x=f/np.linalg.norm(f,axis=-1,keepdims=True)
    y=np.cross(z,x)
    return np.arctan2(y[:,2],z[2]),-np.arcsin(np.clip(x[:,2],-1.0,1.0))


def clean_points(points,boxes,plane,z_min):
    """points (N, >=3) without those inside any box [xmin, ymin, xmax, ymax] at least z_min above the plane."""
    a,b,c=plane
    rel=points[:,2]-(a*points[:,0]+b*points[:,1]+c)
    drop=np.zeros(len(points),bool)
    for x0,y0,x1,y1 in boxes:
        drop|=(points[:,0]>=x0)&(points[:,0]<=x1)&(points[:,1]>=y0)&(points[:,1]<=y1)&(rel>=z_min)
    return points[~drop]


def _sha256(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_pcd(path):
    """(N, 4) float64 x y z intensity of a binary float32 PCD with exactly those fields (the map's format)."""
    data=Path(path).read_bytes();header={};offset=0
    while True:
        end=data.index(b'\n',offset);line=data[offset:end].decode('ascii');offset=end+1
        parts=line.split()
        if parts and not parts[0].startswith('#'):header[parts[0].upper()]=parts[1:]
        if parts and parts[0].upper()=='DATA':break
    if (tuple(header.get('FIELDS',())),header.get('SIZE'),header.get('TYPE'),header.get('DATA'))!=(PCD_FIELDS,['4']*4,['F']*4,['binary']):
        raise ValueError(f'{path}: expected binary float32 x y z intensity PCD')
    n=int(header['POINTS'][0])
    body=data[offset:offset+n*16]
    if len(body)!=n*16:raise ValueError(f'{path}: truncated PCD')
    return np.frombuffer(body,'<f4').reshape(n,4).astype(np.float64)


def write_pcd(path,points):
    """Binary float32 x y z intensity PCD; the same bytes for the same points."""
    n=len(points)
    header=('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
            f'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n')
    Path(path).write_bytes(header.encode('ascii')+np.ascontiguousarray(points[:,:4],dtype='<f4').tobytes())


@dataclass(frozen=True)
class SiteFiles:
    raw_pcd:Path
    clean_pcd:Path
    pgm:Path
    yaml:Path
    plane:tuple
    sha256:dict


def prepare_site(dest,fixture):
    """Copy the pinned map into dest (map.pcd = the cleaned cloud, raw.pcd, map.pgm, map.yaml); refuse on any hash
    mismatch, leaving no map.pcd behind."""
    m=fixture['map'];src=Path(m['source_dir']);dest=Path(dest)
    names={'pcd':'map.pcd','pgm':'map.pgm','yaml':'map.yaml'}
    for key,name in names.items():
        if _sha256(src/name)!=m['sha256'][key]:raise ValueError(f'map hash mismatch: {src/name}')
    dest.mkdir(parents=True,exist_ok=True)
    staging=dest/'.staging';shutil.rmtree(staging,ignore_errors=True);staging.mkdir()
    try:
        shutil.copyfile(src/'map.pcd',staging/'raw.pcd')
        for key in ('pgm','yaml'):shutil.copyfile(src/names[key],staging/names[key])
        for key,name in (('pcd','raw.pcd'),('pgm','map.pgm'),('yaml','map.yaml')):
            if _sha256(staging/name)!=m['sha256'][key]:raise ValueError(f'map hash mismatch after copy: {name}')
        plane=tuple(float(v) for v in m['floor_plane'])
        write_pcd(staging/'map.pcd',clean_points(read_pcd(staging/'raw.pcd'),m['clear_boxes'],plane,m['clear_z_min']))
        if _sha256(staging/'map.pcd')!=m['sha256']['clean_pcd']:raise ValueError('map hash mismatch: cleaned map.pcd')
        for name in ('raw.pcd','map.pgm','map.yaml','map.pcd'):(staging/name).replace(dest/name)
    finally:shutil.rmtree(staging,ignore_errors=True)
    hashes={'pcd':m['sha256']['pcd'],'pgm':m['sha256']['pgm'],'yaml':m['sha256']['yaml'],'clean_pcd':m['sha256']['clean_pcd']}
    return SiteFiles(dest/'raw.pcd',dest/'map.pcd',dest/'map.pgm',dest/'map.yaml',plane,hashes)
