"""Exact oriented simulator rectangle versus padded obstacle polygon."""
import math
import numpy as np
from scipy.spatial import ConvexHull,QhullError
from frenet_conversion.fitted_shapes import _polygon as validate_fitted_polygon

LENGTH, WIDTH, PARTS = .58, .31, 3
OFFSETS = np.linspace(-LENGTH/2+LENGTH/(2*PARTS), LENGTH/2-LENGTH/(2*PARTS), PARTS)
RADIUS = math.hypot(LENGTH/(2*PARTS), WIDTH/2)
DEPTH_UNCERTAINTY, GEOMETRY_UNCERTAINTY = .12, .03
BODY_CORNERS=np.array([[-LENGTH/2,-WIDTH/2],[LENGTH/2,-WIDTH/2],
                       [LENGTH/2,WIDTH/2],[-LENGTH/2,WIDTH/2]])


# _body_corners 함수는 이석규 담당
def _body_corners(vehicle_length,vehicle_width):
    vehicle_length,vehicle_width=float(vehicle_length),float(vehicle_width)
    if not np.isfinite([vehicle_length,vehicle_width]).all() or min(vehicle_length,vehicle_width)<=0:
        raise ValueError('Vehicle dimensions must be finite and positive')
    return np.array([[-vehicle_length/2,-vehicle_width/2],[vehicle_length/2,-vehicle_width/2],
                     [vehicle_length/2,vehicle_width/2],[-vehicle_length/2,vehicle_width/2]])


# declare_vehicle_dimensions 함수는 이석규 담당
def declare_vehicle_dimensions(node):
    """Use explicit startup dimensions; preserve legacy defaults otherwise."""
    from rcl_interfaces.msg import ParameterDescriptor,FloatingPointRange,ParameterType
    values=[]
    for name,default in [('vehicle_length',LENGTH),('vehicle_width',WIDTH)]:
        descriptor=ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,read_only=True,
            description='Fixed startup collision-model dimension in meters',
            floating_point_range=[FloatingPointRange(from_value=.01,to_value=5.,step=0.)])
        if node.has_parameter(name):node.set_descriptor(name,descriptor)
        else:node.declare_parameter(name,default,descriptor)
        values.append(float(node.get_parameter(name).value))
    _body_corners(*values)
    return tuple(values)


# declare_collision_extensions 함수는 이석규 담당
def declare_collision_extensions(node):
    """Optional planning envelope; original physical dimensions stay separate."""
    from rcl_interfaces.msg import ParameterDescriptor,FloatingPointRange,ParameterType
    values=[]
    for name in ['collision_front_extension_m','collision_side_extension_m','collision_motion_extent_m']:
        descriptor=ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,read_only=True,
            description='Additional original-simulator TTC reach in meters',
            floating_point_range=[FloatingPointRange(from_value=0.,to_value=2.,step=0.)])
        if node.has_parameter(name):node.set_descriptor(name,descriptor)
        else:node.declare_parameter(name,0.,descriptor)
        values.append(float(node.get_parameter(name).value))
    if not np.isfinite(values).all() or min(values)<0:
        raise ValueError('Invalid collision extensions')
    return tuple(values)


# FootprintChecker 클래스는 이석규 담당
class FootprintChecker:
    """Transform all four true body corners, then measure polygon distance.

    Keep requested clearance plus3cm projection uncertainty. Measured
    raw obstacle polygons retain12cm extra depth at each end. Complete
    validated fitted envelopes include their own explicit uncertainty.
    Inspired by
    TEB's PolygonRobotFootprint; this NumPy implementation is independent.
    """
    # __init__ 함수는 이석규 담당
    def __init__(self, converter, length, vehicle_length=LENGTH,vehicle_width=WIDTH,obstacle_polygons=None,
                 front_extension=0.,side_extension=0.,motion_extent=0.):
        self.converter, self.length = converter, length
        _body_corners(vehicle_length,vehicle_width)
        if (not np.isfinite([front_extension,side_extension,motion_extent]).all() or min(front_extension,side_extension,motion_extent)<0
                or motion_extent>min(front_extension,2*side_extension)+1e-12):
            raise ValueError('Collision extensions must be finite and nonnegative')
        self.physical_vehicle_length,self.physical_vehicle_width=float(vehicle_length),float(vehicle_width)
        self.motion_extent=float(motion_extent)
        self.wall_vehicle_length=float(vehicle_length)+front_extension
        self.wall_vehicle_width=float(vehicle_width)+2*side_extension
        self.wall_body_center_offset=front_extension/2
        self.wall_body_corners=_body_corners(self.wall_vehicle_length,self.wall_vehicle_width)
        self.wall_body_corners[:,0]+=self.wall_body_center_offset
        # Existing obstacle clearance pays for the TTC motion disk. Keeping
        # physical body in this nominal union preserves its full clearance.
        self.vehicle_length=self.wall_vehicle_length-motion_extent
        self.vehicle_width=self.wall_vehicle_width-motion_extent
        self.body_center_offset=(front_extension-motion_extent)/2
        self.body_corners=_body_corners(self.vehicle_length,self.vehicle_width)
        self.body_corners[:,0]+=self.body_center_offset
        self._fitted_polygons={int(i):validate_fitted_polygon(p).copy() for i,p in (obstacle_polygons or {}).items()}

    # polygon 함수는 이석규 담당
    def polygon(self, obs):
        if obs.is_static and int(obs.id) in self._fitted_polygons:
            return self._fitted_polygons[int(obs.id)].copy()
        span = (obs.s_end-obs.s_start) % self.length
        ss = np.linspace(obs.s_start-DEPTH_UNCERTAINTY,
                         obs.s_start+span+DEPTH_UNCERTAINTY, 9)
        s = np.r_[ss,ss] % self.length
        d = np.r_[np.full(9,obs.d_right),np.full(9,obs.d_left)]
        xy = self.converter.get_cartesian(s,d).T
        return xy[ConvexHull(xy).vertices]

    # blocked 함수는 이석규 담당
    def blocked(self, xy, psi, obs, clearance=.10):
        xy, psi = np.asarray(xy), np.asarray(psi)
        if (xy.shape != (2,len(psi)) or not np.isfinite(xy).all()
                or not np.isfinite(psi).all() or not np.isfinite(clearance) or clearance < 0):
            return np.ones(len(psi),dtype=bool)
        try:
            poly = self.polygon(obs)
        except (ValueError,ArithmeticError,QhullError):
            return np.ones(len(psi),dtype=bool)
        if not np.isfinite(poly).all():
            return np.ones(len(psi),dtype=bool)
        corners=self.body_corners if clearance>=self.motion_extent else self.wall_body_corners
        cs,sn=np.cos(psi),np.sin(psi)
        rect=np.empty((len(psi),4,2))
        rect[:,:,0]=xy[0,:,None]+cs[:,None]*corners[:,0]-sn[:,None]*corners[:,1]
        rect[:,:,1]=xy[1,:,None]+sn[:,None]*corners[:,0]+cs[:,None]*corners[:,1]
        # AABB distance is a lower bound on the exact convex distance.
        # Only provably distant poses skip SAT/edge work; near and boundary
        # poses still use the unchanged exact expression below.
        threshold=(clearance+GEOMETRY_UNCERTAINTY)**2
        lower,upper=rect.min(axis=1),rect.max(axis=1)
        gap=np.maximum(np.maximum(poly.min(axis=0)-upper,lower-poly.max(axis=0)),0.)
        gap_squared=np.sum(gap**2,axis=1)
        coordinate_scale=max(1.,float(np.max(np.abs(poly))))
        slack=1e-12*np.maximum(coordinate_scale**2,np.maximum(1.,gap_squared))
        near=np.flatnonzero(gap_squared<=threshold+slack)
        result=np.zeros(len(psi),dtype=bool)
        if not len(near):return result
        rect=rect[near]
        edge=np.roll(poly,-1,axis=0)-poly
        redge=np.roll(rect,-1,axis=1)-rect
        # Separating-axis intersection test for both convex polygons.
        onorm=np.stack((-edge[:,1],edge[:,0]),axis=-1)
        rnorm=np.stack((-redge[:,:2,1],redge[:,:2,0]),axis=-1)
        axes=np.concatenate([np.broadcast_to(onorm,(len(near),*onorm.shape)),rnorm],axis=1)
        rp=np.einsum('nvd,nad->nva',rect,axes)
        op=np.einsum('vd,nad->nva',poly,axes)
        separated=np.any((rp.max(axis=1)<op.min(axis=1)) | (op.max(axis=1)<rp.min(axis=1)),axis=1)
        # Disjoint polygon distance is the minimum endpoint-to-edge distance
        # in both directions; this also covers parallel and crossing edges.
        rel=rect[:,:,None,:]-poly[None,None,:,:]
        t=np.clip(np.sum(rel*edge,axis=-1)/np.maximum(np.sum(edge**2,axis=-1),1e-15),0.,1.)
        r_to_o=np.min(np.sum((rel-t[:,:,:,None]*edge)**2,axis=-1),axis=(1,2))
        rel2=poly[None,:,None,:]-rect[:,None,:,:]
        t2=np.clip(np.sum(rel2*redge[:,None,:,:],axis=-1)/
                   np.maximum(np.sum(redge**2,axis=-1)[:,None,:],1e-15),0.,1.)
        o_to_r=np.min(np.sum((rel2-t2[:,:,:,None]*redge[:,None,:,:])**2,axis=-1),axis=(1,2))
        result[near]=~separated | (np.minimum(r_to_o,o_to_r)<threshold)
        return result

    # clear 함수는 이석규 담당
    def clear(self, xy, psi, obstacles, clearance=.10):
        return all(not self.blocked(xy,psi,obs,clearance).any() for obs in obstacles)

    # clear_walls 함수는 이석규 담당
    def clear_walls(self,xy,psi,wpnts,clearance=.03):
        """Exact rectangle/road-border segment distance after broad phase.

        Borders use the same supplied Frenet road widths as the old circle
        band. Check crossings and contained segments as well as distances.
        """
        xy,psi=np.asarray(xy),np.asarray(psi)
        if (xy.shape!=(2,len(psi)) or len(psi)==0 or len(wpnts)<3 or not np.isfinite(clearance) or clearance<0
                or not np.isfinite(xy).all() or not np.isfinite(psi).all()):return False
        road=wpnts[:-1]
        ss=np.array([w.s_m for w in road])
        left=np.array([w.d_left for w in road]);right=np.array([w.d_right for w in road])
        if not np.isfinite([ss,left,right]).all():return False
        l=self.converter.get_cartesian(ss,left).T;r=self.converter.get_cartesian(ss,-right).T
        a=np.concatenate([l,r]);b=np.concatenate([np.roll(l,-1,axis=0),np.roll(r,-1,axis=0)])
        cs,sn=np.cos(psi),np.sin(psi)
        rect=np.stack([xy[0,:,None]+cs[:,None]*self.wall_body_corners[:,0]-sn[:,None]*self.wall_body_corners[:,1],
                       xy[1,:,None]+sn[:,None]*self.wall_body_corners[:,0]+cs[:,None]*self.wall_body_corners[:,1]],axis=-1)
        rlo,rhi=rect.min(axis=1)-clearance,rect.max(axis=1)+clearance
        alo,ahi=np.minimum(a,b),np.maximum(a,b)
        pi,si=np.nonzero(np.all((rhi[:,None,:]>=alo)&(rlo[:,None,:]<=ahi),axis=2))
        if len(pi)==0:return True
        rect=rect[pi];a,b=a[si],b[si];edge=np.roll(rect,-1,axis=1)-rect;ab=b-a
        cross=lambda x,y:x[...,0]*y[...,1]-x[...,1]*y[...,0]
        rel=a[:,None,:]-rect;den=cross(edge,ab[:,None,:]);valid=np.abs(den)>1e-12
        safe=np.where(valid,den,1.);t=cross(rel,ab[:,None,:])/safe;u=cross(rel,edge)/safe
        if np.any(valid&(t>=0)&(t<=1)&(u>=0)&(u<=1)):return False
        offset=a-xy[:,pi].T
        along=offset[:,0]*cs[pi]+offset[:,1]*sn[pi]-self.wall_body_center_offset
        across=-offset[:,0]*sn[pi]+offset[:,1]*cs[pi]
        if np.any((np.abs(along)<=self.wall_vehicle_length/2)&(np.abs(across)<=self.wall_vehicle_width/2)):return False
        rel=rect-a[:,None,:]
        t=np.clip(np.sum(rel*ab[:,None,:],axis=2)/np.maximum(np.sum(ab**2,axis=1)[:,None],1e-15),0.,1.)
        v_to_wall=np.min(np.sum((rel-t[:,:,None]*ab[:,None,:])**2,axis=2),axis=1)
        rel=np.stack([a,b],axis=1)[:,:,None,:]-rect[:,None,:,:]
        t=np.clip(np.sum(rel*edge[:,None,:,:],axis=3)/np.maximum(np.sum(edge**2,axis=2)[:,None,:],1e-15),0.,1.)
        wall_to_v=np.min(np.sum((rel-t[:,:,:,None]*edge[:,None,:,:])**2,axis=3),axis=(1,2))
        return bool(np.all(np.minimum(v_to_wall,wall_to_v)>=clearance**2-1e-12))
