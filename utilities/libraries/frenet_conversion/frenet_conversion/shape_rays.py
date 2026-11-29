"""Complete visible-square range confirmation for the known static scene."""
import math
import numpy as np


# confirmation_padding 함수는 이석규 담당
def confirmation_padding(proof):
    """Validate proof metadata and bound angular/range quantization."""
    try:
        if (not isinstance(proof,dict) or proof.get('method')!='full_visible_square_rays_v1'
                or proof.get('complete') is not True or proof.get('roi_covered') is not True
                or type(proof.get('ray_count')) is not int or not 16<=proof['ray_count']<=4096):return None
        residual,distance,step=[float(proof[k]) for k in ['max_residual_m','range_bound_m','angular_step_rad']]
        if not np.isfinite([residual,distance,step]).all() or not 0<=residual<=.016 or distance<=.05 or not 0<step<=.05:return None
        padding=distance*math.tan(step)+residual
        return padding if 0<=padding<=.08 else None
    except (ValueError,TypeError,KeyError,OverflowError):return None


# confirm_visible_square 함수는 이석규 담당
def confirm_visible_square(corners,sensor,ranges,angle_min,angle_increment,range_min,range_max,roi_beams):
    return _confirm_square(corners,sensor,ranges,angle_min,angle_increment,range_min,range_max,roi_beams,False)


# prior_confirmation_padding 함수는 이석규 담당
def prior_confirmation_padding(proof):
    if (not isinstance(proof,dict) or proof.get('method')!='visible_prior_square_rays_v1'
            or type(proof.get('fov_clipped')) is not bool):return None
    original=dict(proof,method='full_visible_square_rays_v1')
    return confirmation_padding(original)


# confirm_prior_square 함수는 이석규 담당
def confirm_prior_square(corners,sensor,ranges,angle_min,angle_increment,range_min,range_max,roi_beams):
    """Confirm observable rays of an EXISTING static certificate, including FOV edges.

    This cannot initialize geometry. Unobserved geometry comes exclusively from
    the independently validated original certificate and known static assumption.
    """
    return _confirm_square(corners,sensor,ranges,angle_min,angle_increment,range_min,range_max,roi_beams,True)


# _confirm_square 함수는 이석규 담당
def _confirm_square(corners,sensor,ranges,angle_min,angle_increment,range_min,range_max,roi_beams,allow_clipped):
    polygon=np.asarray(corners,dtype=float);origin=np.asarray(sensor,dtype=float);ranges=np.asarray(ranges,dtype=float)
    if (polygon.shape!=(4,2) or origin.shape!=(3,) or ranges.ndim!=1 or not 8<=len(ranges)<=4096
            or not np.isfinite(polygon).all() or not np.isfinite(origin).all()
            or not np.isfinite([angle_min,angle_increment,range_min,range_max]).all()
            or angle_increment<=0 or not 0<=range_min<range_max):return None
    edges=np.roll(polygon,-1,axis=0)-polygon
    cross=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
    turns=cross(edges,np.roll(edges,-1,axis=0))
    if not (np.all(turns>1e-12) or np.all(turns<-1e-12)):return None
    inside=cross(edges,origin[:2]-polygon)
    if np.all(inside>=-1e-12) or np.all(inside<=1e-12):return None
    angles=angle_min+np.arange(len(ranges))*angle_increment+origin[2]
    direction=np.column_stack([np.cos(angles),np.sin(angles)])
    edge=np.roll(polygon,-1,axis=0)-polygon;offset=polygon-origin[:2]
    denominator=cross(direction[:,None,:],edge[None,:,:])
    safe=np.where(abs(denominator)>1e-10,denominator,1.)
    distance=cross(offset,edge)[None,:]/safe
    along=cross(offset[None,:,:],direction[:,None,:])/safe
    hit=(abs(denominator)>1e-10)&(distance>0)&(along>=0)&(along<=1)
    expected=np.min(np.where(hit,distance,np.inf),axis=1)
    beams=np.flatnonzero(np.isfinite(expected))
    if (len(beams)<16 or np.any(np.diff(beams)!=1) or not set(beams)<=set(roi_beams)
            or (not allow_clipped and (beams[0]==0 or beams[-1]==len(ranges)-1))
            or np.any(expected[beams]<=max(.05,range_min)) or np.any(expected[beams]>=range_max)):return None
    observed=ranges[beams]
    if not np.isfinite(observed).all() or np.any(observed<range_min) or np.any(observed>=range_max):return None
    residual=np.abs(observed-expected[beams])
    if np.max(residual)>.016:return None
    proof=dict(method='full_visible_square_rays_v1',complete=True,roi_covered=True,ray_count=int(len(beams)),
               max_residual_m=float(np.max(residual)),range_bound_m=float(np.max(expected[beams])),
               angular_step_rad=float(angle_increment))
    if confirmation_padding(proof) is None:return None
    if allow_clipped:
        proof['method']='visible_prior_square_rays_v1'
        proof['fov_clipped']=bool(beams[0]==0 or beams[-1]==len(ranges)-1)
    return proof
