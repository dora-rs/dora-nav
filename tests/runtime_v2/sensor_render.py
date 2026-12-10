"""Pure rendering for the P4B sensor stand-ins (design §19.5); no Dora, no sockets, no devices.

LiDAR: a Helios-16P (16 rings, clockwise azimuth columns, 10 Hz) ray-cast against a voxel surface built from the
cleaned site cloud. Every azimuth column uses the plant pose at its own firing time, and points are reported in
the sensor frame at that time (no deskew), with times relative to the first column (rslidar ts_first_point: true).
Rays that hit nothing within range, or leave the surface grid, give no point.

IMU: a WIT HWT9073 at its mount: gyro in rad/s, specific force in g, with the body resting on the fitted floor
plane (roll/pitch from the plane), the plant's own acceleration and the mount's lever arm.
"""
from dataclasses import dataclass
import math
import struct
import numpy as np
from .site_map import floor_attitude,floor_z,read_pcd
import ctypes
from pathlib import Path

G=9.80665
NATIVE=Path(__file__).resolve().parents[2]/'build-execution-v2/libsensor_ray_cast.so'
_LIB=None


def native_missing():
    """Why the native ray cast cannot run on this host, or None. Its tests skip with this (README: a host without the
    build-execution-v2 targets skips them and names the target)."""
    if NATIVE.is_file():return None
    return 'build-execution-v2/libsensor_ray_cast.so not built (build-execution-v2 target sensor_ray_cast)'


def _native():
    global _LIB
    if _LIB is None:
        if not NATIVE.is_file():raise RuntimeError(f'{NATIVE} not built (build-execution-v2 target sensor_ray_cast)')
        lib=ctypes.CDLL(str(NATIVE));fn=lib.sensor_ray_cast
        fn.argtypes=[ctypes.POINTER(ctypes.c_uint8),ctypes.c_int64,ctypes.c_int64,ctypes.c_int64,ctypes.POINTER(ctypes.c_double),ctypes.c_double,
                     ctypes.POINTER(ctypes.c_double),ctypes.POINTER(ctypes.c_double),ctypes.c_int64,ctypes.c_double,ctypes.c_double,ctypes.c_int64,
                     ctypes.POINTER(ctypes.c_double)]
        fn.restype=ctypes.c_int;_LIB=lib
    return _LIB
MAX_STEPS=64
SCAN_BINS=360
SCAN_RANGE=(.01,10.)


@dataclass(frozen=True)
class Pose3:
    x:float
    y:float
    z:float
    roll:float
    pitch:float
    yaw:float


def pose3_from_truth(truth,plane):
    """The plant's 2D pose placed on the floor plane: z, roll and pitch from the plane."""
    p=truth['pose'];roll,pitch=floor_attitude(plane,p['yaw'])
    return Pose3(p['x'],p['y'],floor_z(plane,p['x'],p['y']),roll,pitch,p['yaw'])


def rotation(roll,pitch,yaw):
    cr,sr,cp,sp,cy,sy=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])


def _rotations(roll,pitch,yaw):
    """(N, 3, 3) ZYX rotations for arrays of angles."""
    cr,sr,cp,sp,cy,sy=np.cos(roll),np.sin(roll),np.cos(pitch),np.sin(pitch),np.cos(yaw),np.sin(yaw)
    return np.stack([np.stack([cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],-1),np.stack([sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],-1),
                     np.stack([-sp,cp*sr,cp*cr],-1)],-2)


class SurfaceModel:
    """Voxel occupancy of a point cloud plus a chessboard distance field (in voxels, capped)."""
    def __init__(self,origin,voxel,distance):
        self.origin,self.voxel,self.df=np.asarray(origin,float),float(voxel),distance
        self.shape=np.array(distance.shape)

    @classmethod
    def from_points(cls,points,voxel_m=.05,max_distance=40):
        pts=np.asarray(points,float)[:,:3]
        origin=pts.min(0)-2*voxel_m
        idx=np.floor((pts-origin)/voxel_m).astype(np.int64)
        shape=idx.max(0)+3
        occupied=np.zeros(shape,bool);occupied[idx[:,0],idx[:,1],idx[:,2]]=True
        distance=np.full(shape,max_distance,np.uint8);distance[occupied]=0
        grown=occupied
        for k in range(1,max_distance):
            nxt=grown.copy()
            for axis in range(3):
                lo=[slice(None)]*3;hi=[slice(None)]*3;lo[axis]=slice(0,-1);hi[axis]=slice(1,None)
                step=nxt.copy();step[tuple(lo)]|=nxt[tuple(hi)];step[tuple(hi)]|=nxt[tuple(lo)];nxt=step
            distance[nxt&~grown]=k;grown=nxt
        return cls(origin,voxel_m,distance)

    @classmethod
    def from_pcd(cls,path,voxel_m=.05):return cls.from_points(read_pcd(path),voxel_m)

    def lookup(self,xyz):
        """Distance field values (voxels) at points; -1 outside the grid."""
        idx=np.floor((xyz-self.origin)/self.voxel).astype(np.int64)
        inside=np.all((idx>=0)&(idx<self.shape),axis=1)
        out=np.full(len(xyz),-1,np.int64)
        i=idx[inside];out[inside]=self.df[i[:,0],i[:,1],i[:,2]]
        return out

    def distance(self,xyz):
        """Lower bound of the distance (m) from each point to the surface; inf outside the grid."""
        k=self.lookup(np.asarray(xyz,float)).astype(float)
        return np.where(k<0,np.inf,np.maximum(k-1,0)*self.voxel)

    def cast(self,origins,directions,min_range,max_range):
        """cast_reference in C++ (build-execution-v2/libsensor_ray_cast.so, design §19.5 render budget): identical
        ranges, about 20x faster. Refuses when the library is not built."""
        lib=_native()
        o=np.ascontiguousarray(origins,np.float64);d=np.ascontiguousarray(directions,np.float64);out=np.empty(len(o))
        df=np.ascontiguousarray(self.df,np.uint8);origin=np.ascontiguousarray(self.origin,np.float64)
        ptr=lambda a,t:a.ctypes.data_as(ctypes.POINTER(t))
        rc=lib.sensor_ray_cast(ptr(df,ctypes.c_uint8),*(int(x) for x in self.shape),ptr(origin,ctypes.c_double),self.voxel,
                               ptr(o,ctypes.c_double),ptr(d,ctypes.c_double),len(o),float(min_range),float(max_range),MAX_STEPS,ptr(out,ctypes.c_double))
        if rc:raise ValueError('sensor_ray_cast rejected its input')
        return out

    def cast_reference(self,origins,directions,min_range,max_range):
        """Range of each ray's first occupied voxel, NaN when it leaves the grid, passes max_range or runs out of steps.
        Works in voxel units on compacted arrays: a step is (distance - 1) voxels, at least half a voxel."""
        n=len(origins);hit=np.full(n,np.nan)
        o=(np.asarray(origins,float)-self.origin)/self.voxel;d=np.asarray(directions,float)
        # enter the grid's box first (slab method); a ray that never meets the box, or only behind it, has no hit
        with np.errstate(divide='ignore',invalid='ignore'):
            inv=1/d;t1=(0-o)*inv;t2=(self.shape-o)*inv
        t1=np.where(np.isnan(t1),-np.inf,t1);t2=np.where(np.isnan(t2),np.inf,t2)
        enter=np.max(np.minimum(t1,t2),axis=1);leave=np.minimum(np.min(np.maximum(t1,t2),axis=1)-1e-6,max_range/self.voxel)
        t=np.maximum(min_range/self.voxel,enter+1e-6)
        ids=np.flatnonzero(t<leave)
        oa=o[ids].astype(np.float32);da=d[ids].astype(np.float32);ta=t[ids].astype(np.float32);la=leave[ids].astype(np.float32)
        flat=self.df.ravel();top=(self.shape-1).astype(np.int32);strides=np.array([self.shape[1]*self.shape[2],self.shape[2],1],np.int32)
        for _ in range(MAX_STEPS):
            if not len(ids):break
            ijk=np.minimum((oa+ta[:,None]*da).astype(np.int32),top)
            k=flat[ijk@strides]
            done=k==0
            if done.any():hit[ids[done]]=ta[done].astype(np.float64)*self.voxel
            ta=ta+np.maximum(k.astype(np.float32)-1,.5)
            keep=(~done)&(ta<la)
            if not keep.all():ids,oa,da,ta,la=ids[keep],oa[keep],da[keep],ta[keep],la[keep]
        return hit


class HeliosModel:
    def __init__(self,cfg):
        self.cfg=dict(cfg)
        self.elevations_rad=np.radians(np.asarray(cfg['elevations_deg'],float))
        if len(self.elevations_rad)!=cfg['rings']:raise ValueError('helios rings')
        self.columns=int(round(360./cfg['h_res_deg']))
        self.rate_hz=float(cfg['rate_hz']);self.min_range=float(cfg['min_range_m']);self.max_range=float(cfg['max_range_m'])
        az=np.radians(np.arange(self.columns)*cfg['h_res_deg'])
        ce=np.cos(self.elevations_rad);se=np.sin(self.elevations_rad)
        # rs_driver: x = d cos(el) cos(az), y = -d cos(el) sin(az), z = d sin(el); azimuth grows clockwise
        self.offsets_s=np.arange(self.columns)/(self.columns*self.rate_hz)
        self.offsets_ns=np.round(self.offsets_s*1e9).astype(np.int64)
        self.directions=np.stack([np.cos(az)[:,None]*ce[None,:],-np.sin(az)[:,None]*ce[None,:],np.broadcast_to(se,(self.columns,len(se)))],-1)

    def column_offset_s(self,i):return i/(self.columns*self.rate_hz)


@dataclass(frozen=True)
class RenderedScan:
    points:np.ndarray      # (N, 6): x y z intensity t_rel ring, sensor frame at each column's time
    first_ns:int
    last_ns:int
    base_xy:np.ndarray     # (N, 2): the hit in the base frame at its column's time
    z_rel:np.ndarray       # (N,): the hit's height above the floor plane


def _mount(mount):
    return np.asarray(mount['xyz'],float),rotation(*mount['rpy'])


def columns(pose_at):
    """A per-time pose function (Pose3 or None) as the vectorized poses_at that render_scan takes."""
    def poses_at(times):
        poses=[pose_at(int(t)) for t in times]
        if any(p is None for p in poses):return None
        return np.array([(p.x,p.y,p.z,p.roll,p.pitch,p.yaw) for p in poses])
    return poses_at


def render_scan(surface,helios,mount,poses_at,scan_start_ns,rng,*,noise,plane):
    """One scan whose column i fires at scan_start_ns + column_offset(i). poses_at(times) returns every column's
    (x, y, z, roll, pitch, yaw) as an (N, 6) array in one call, or None when any column has no pose (then None)."""
    cols=helios.columns;rings=helios.directions.shape[1]
    arr=poses_at(scan_start_ns+np.asarray(helios.offsets_ns,dtype=np.int64))
    if arr is None:return None
    arr=np.asarray(arr,dtype=float)
    R_base=_rotations(arr[:,3],arr[:,4],arr[:,5]);t_mount,R_mount=_mount(mount)
    origins=arr[:,:3]+R_base@t_mount
    d=np.matmul(helios.directions,np.transpose(R_base@R_mount,(0,2,1))).reshape(-1,3)
    o=np.repeat(origins,rings,axis=0)
    ranges=surface.cast(o,d,helios.min_range,helios.max_range)
    found=np.flatnonzero(np.isfinite(ranges))
    r=ranges[found]
    if noise['range_m']:r=r+rng.normal(0.,noise['range_m'],len(r))
    col=found//rings;ring=found%rings
    local=r[:,None]*helios.directions.reshape(-1,3)[found]
    world=o[found]+r[:,None]*d[found]
    base=local@R_mount.T+t_mount             # the mount is rigid: base frame at the column's own time
    t_rel=helios.offsets_s[col]
    points=np.empty((len(r),6));points[:,:3]=local;points[:,3]=1.;points[:,4]=t_rel;points[:,5]=ring
    first=scan_start_ns+int(helios.offsets_ns[col.min()]) if len(r) else scan_start_ns
    last=scan_start_ns+int(helios.offsets_ns[col.max()]) if len(r) else scan_start_ns
    a,b,c=plane
    return RenderedScan(points,first,last,base[:,:2],world[:,2]-(a*world[:,0]+b*world[:,1]+c))


def encode_xyzitrr(scan,header_stamp_s,seq=0):
    """FLIO v1 XYZITRR exactly as rslidar_sdk serializeXyzitrr: 40-byte header, 24-byte points."""
    n=len(scan.points)
    header=bytearray(40);header[0:4]=b'FLIO';header[4]=1;header[6]=1;header[7]=3;header[32]=3
    struct.pack_into('<HHIdII',header,8,40,24,seq,header_stamp_s,n,n*24)
    body=np.zeros(n,dtype=[('xyzit','<f4',5),('ring','<u2'),('reserved','<u2')])
    body['xyzit']=scan.points[:,:5];body['ring']=scan.points[:,5].astype(np.uint16)
    return bytes(header)+body.tobytes()


def obstacle_scan(scan,band,stamp_s):
    """Base-frame LaserScan wire ('<dffffI' + ranges, as source_values.scan) from the hits whose height above the
    floor plane lies in band; bins with no such hit are +inf (no return)."""
    keep=(scan.z_rel>=band[0])&(scan.z_rel<=band[1])
    xy=scan.base_xy[keep];r=np.hypot(xy[:,0],xy[:,1]);ang=np.arctan2(xy[:,1],xy[:,0])
    inc=2*math.pi/SCAN_BINS;b=np.clip(np.floor((ang+math.pi)/inc).astype(np.int64),0,SCAN_BINS-1)
    ranges=np.full(SCAN_BINS,np.inf);np.minimum.at(ranges,b,r)
    ranges[(ranges<SCAN_RANGE[0])|(ranges>SCAN_RANGE[1])]=np.inf
    return struct.pack('<dffffI',stamp_s,-math.pi,inc,*SCAN_RANGE,SCAN_BINS)+ranges.astype('<f4').tobytes()


def imu_sample(truth,plane,mount,rng,noise):
    """One WIT sample: accel_g (specific force, g) and gyro_rad_s in the IMU frame. A truth without accel (a
    plant without accel_limits) is taken as unaccelerated."""
    p=truth['pose'];roll,pitch=floor_attitude(plane,p['yaw'])
    accel=truth.get('accel') or {'linear_m_s2':0.,'yaw_rad_s2':0.}
    w=truth['yaw_rate'];alpha=accel['yaw_rad_s2'];r=np.asarray(mount['xyz'],float)
    omega=np.array([0.,0.,w])
    a_body=np.array([accel['linear_m_s2'],truth['v']*w,0.])+np.cross([0.,0.,alpha],r)+np.cross(omega,np.cross(omega,r))
    up=rotation(roll,pitch,0.).T@np.array([0.,0.,1.])
    R_imu=rotation(*mount['rpy'])
    f=R_imu.T@(a_body/G+up);g=R_imu.T@omega
    if noise['accel_g']:f=f+rng.normal(0.,noise['accel_g'],3)
    if noise['gyro_rad_s']:g=g+rng.normal(0.,noise['gyro_rad_s'],3)
    return dict(accel_g=tuple(float(x) for x in f),gyro_rad_s=tuple(float(x) for x in g))


@dataclass(frozen=True)
class RenderContext:
    surface:SurfaceModel
    helios:HeliosModel
    plane:tuple
    lidar_mount:dict
    imu_mount:dict
    noise:dict
    seed:int


def make_context(site,fixture,robot,seed):
    sensors=robot['sensors']
    return RenderContext(SurfaceModel.from_pcd(site.clean_pcd,fixture['map']['resolution']),HeliosModel(fixture['helios']),tuple(site.plane),
                         dict(sensors['lidar']['mount']),dict(sensors['imu']['mount']),dict(fixture['noise']),int(seed))
