"""Known-square extension of search-based L-shape fitting; offline prototype.

Only observed points, sensor position and a declared side length are inputs.
Insufficient two-face evidence is rejected instead of inventing a center.
Reference: Zhang et al., IEEE IV2017; PythonRobotics rectangle fitting.
"""
from dataclasses import dataclass
import math
import numpy as np


# SquareFit 클래스는 이석규 담당
@dataclass(frozen=True)
class SquareFit:
    center: tuple
    yaw: float
    corners: tuple
    rms: float
    face_counts: tuple
    face_spans: tuple
    center_ambiguity: float
    envelope: tuple
    envelope_padding: float
    corner_ambiguity: float
    association_proven: bool = False


# _convex_hull 함수는 이석규 담당
def _convex_hull(points):
    points=sorted(set(map(tuple,points)))
    # cross 함수는 이석규 담당
    def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    # half 함수는 이석규 담당
    def half(sequence):
        out=[]
        for point in sequence:
            while len(out)>=2 and cross(out[-2],out[-1],point)<=1e-10:out.pop()
            out.append(point)
        return out
    return tuple(half(points)[:-1]+half(reversed(points))[:-1])


# _row_nanmedian 함수는 이석규 담당
def _row_nanmedian(a):
    """np.nanmedian(a, axis=1) for 2-D a, without the masked-array path numpy uses for short rows."""
    s=np.sort(a,axis=1);c=np.sum(~np.isnan(a),axis=1);r=np.arange(len(a))
    m=(s[r,np.maximum(c-1,0)//2]+s[r,c//2])/2.
    return np.where(c>0,m,np.nan)

# fit_visible_square 함수는 이석규 담당
def fit_visible_square(points,sensor,side):
    """Return a geometric hypothesis orNone; object association is external.

    Indistinguishable perpendicular fragments from different objects cannot
    be disambiguated by this function. The envelope accounts for credible
    fitted corners and an explicit empirical measurement allowance; it is
    not a universal error bound or permission to discard fallback geometry.
    """
    try:
        points=np.asarray(points,dtype=float);sensor=np.asarray(sensor,dtype=float);side=float(side)
    except (TypeError,ValueError):
        return None
    if (points.ndim!=2 or points.shape[1]!=2 or not 8<=len(points)<=4096 or sensor.shape!=(2,)
            or not np.isfinite(points).all() or not np.isfinite(sensor).all()
            or not np.isfinite(side) or not .01<=side<=5.):
        return None
    half=side/2.;span_min=min(.06,.2*side)
    yaws=np.arange(0.,math.pi/2.,math.pi/360.)
    c,s=np.cos(yaws),np.sin(yaws)
    rotations=np.stack([np.stack([c,-s],axis=1),np.stack([s,c],axis=1)],axis=1)
    xy=np.einsum('nd,kde->kne',points,rotations)
    origin=np.einsum('d,kde->ke',sensor,rotations)
    low,high=xy.min(axis=1),xy.max(axis=1)
    valid=~np.any((origin>=low)&(origin<=high),axis=1)
    # A final accepted row contains every projected point within
    # center +/- (half+0.012). Wider rows can never pass that unchanged
    # containment check; discard them before the costly masked medians.
    valid &= np.all(high-low<=side+.024+1e-12,axis=1)
    indices=np.flatnonzero(valid)
    xy,origin,low,high=xy[valid],origin[valid],low[valid],high[valid]
    signs=np.where(origin<low,1.,-1.);planes=np.where(signs>0.,low,high)
    # All angle hypotheses share the same three bounded refinement steps.
    # Prune missing-face rows before masked medians to avoid NaN estimates.
    for _ in range(3):
        if not len(indices):return None
        distances=np.abs(xy-planes[:,None,:])
        assignment=distances[:,:,0]<=distances[:,:,1]
        counts=assignment.sum(axis=1)
        valid=(counts>=3)&(counts<=len(points)-3)
        indices,xy,origin,signs,planes,assignment=[a[valid] for a in [indices,xy,origin,signs,planes,assignment]]
        if not len(indices):return None
        planes=np.column_stack([_row_nanmedian(np.where(assignment,xy[:,:,0],np.nan)),
                                _row_nanmedian(np.where(~assignment,xy[:,:,1],np.nan))])
    distances=np.abs(xy-planes[:,None,:])
    assignment=distances[:,:,0]<=distances[:,:,1]
    count=assignment.sum(axis=1);valid=(count>=3)&(count<=len(points)-3)
    indices,xy,origin,signs,planes,assignment=[a[valid] for a in [indices,xy,origin,signs,planes,assignment]]
    if not len(indices):return None
    counts=np.column_stack([assignment.sum(axis=1),(~assignment).sum(axis=1)])
    face1=np.where(assignment,xy[:,:,1],np.nan);face2=np.where(~assignment,xy[:,:,0],np.nan)
    spans=np.column_stack([np.nanmax(face1,axis=1)-np.nanmin(face1,axis=1),
                           np.nanmax(face2,axis=1)-np.nanmin(face2,axis=1)])
    center_local=planes+signs*half
    residual=np.min(np.abs(xy-planes[:,None,:]),axis=2)
    rms=np.sqrt(np.mean(residual**2,axis=1))
    valid=(np.min(spans,axis=1)>=span_min)&(rms<=.006)&(np.max(residual,axis=1)<=.016)
    valid &= ~np.any(np.abs(xy-center_local[:,None,:])>half+.012,axis=(1,2))
    valid &= ~np.any(signs*(origin-planes)>=0.,axis=1)
    indices,center_local,rms,counts,spans=[a[valid] for a in [indices,center_local,rms,counts,spans]]
    if not len(indices):return None
    rotations=rotations[indices];centers=np.einsum('kd,ked->ke',center_local,rotations)
    best=int(np.argmin(rms));credible=rms<=rms[best]+.001
    ambiguity=float(np.max(np.linalg.norm(centers[credible]-centers[best],axis=1)))
    if ambiguity>.02:
        return None
    offsets=np.array([[-half,-half],[-half,half],[half,half],[half,-half]])
    corners=(offsets+center_local[best])@rotations[best].T
    cloud=np.einsum('kvd,ked->kve',offsets[None,:,:]+center_local[credible,None,:],rotations[credible])
    separation=np.linalg.norm(cloud[:,:,None,:]-corners[None,None,:,:],axis=3)
    corner_ambiguity=float(np.max(np.min(separation,axis=2)))
    if corner_ambiguity>.04:return None
    # The padding is explicit and additive to downstream clearance. It
    # includes1cm measurement allowance, residual dispersion and half-grid
    # yaw quantization displacement; external pose uncertainty remains an
    # integration responsibility, as do association and temporal support.
    padding=.01+3*float(rms[best])+math.sqrt(2.)*half*math.sin(math.pi/720.)
    noise=np.array([[-padding,-padding],[-padding,padding],[padding,padding],[padding,-padding]])
    envelope=_convex_hull((cloud.reshape(-1,1,2)+noise).reshape(-1,2))
    return SquareFit(tuple(map(float,centers[best])),float(yaws[indices[best]]),tuple(map(tuple,corners)),
                     float(rms[best]),tuple(map(int,counts[best])),tuple(map(float,spans[best])),ambiguity,
                     envelope,padding,corner_ambiguity)
