"""Conservative lateral collision interval for a convex observed polygon.

Separating axes of the polygon and oriented vehicle bound their Minkowski
sum. Offsetting every supporting plane by clearance gives an outer bound;
the exact Cartesian polygon-distance check must still admit final paths.
"""
import numpy as np


# forbidden_lateral_band 함수는 이석규 담당
def forbidden_lateral_band(reference,normals,yaw,length,width,polygon,clearance,center_offset=0.):
    reference,normals,yaw,polygon=[np.asarray(x,dtype=float) for x in [reference,normals,yaw,polygon]]
    if (reference.ndim!=2 or reference.shape[1]!=2 or normals.shape!=reference.shape
            or yaw.shape!=(len(reference),) or polygon.ndim!=2 or polygon.shape[1]!=2 or len(polygon)<3
            or not all(np.isfinite(x).all() for x in [reference,normals,yaw,polygon])
            or not np.isfinite([length,width,clearance,center_offset]).all() or min(length,width)<=0 or clearance<0
            or not np.allclose(np.linalg.norm(normals,axis=1),1.,rtol=0.,atol=1e-6)):
        raise ValueError('Finite polygon, unit normals and positive vehicle dimensions required')
    edges=np.roll(polygon,-1,axis=0)-polygon
    following=np.roll(edges,-1,axis=0);turn=edges[:,0]*following[:,1]-edges[:,1]*following[:,0]
    edge_length=np.linalg.norm(edges,axis=1)
    relative=polygon[None,:,:]-polygon[:,None,:]
    sidedness=edges[:,None,0]*relative[:,:,1]-edges[:,None,1]*relative[:,:,0]
    supports_all=np.all(sidedness>=-1e-10) or np.all(sidedness<=1e-10)
    if min(edge_length)<=1e-10 or not supports_all or not (np.all(turn>1e-10) or np.all(turn< -1e-10)):
        raise ValueError('A nondegenerate convex polygon in boundary order is required')
    object_axes=np.column_stack([-edges[:,1],edges[:,0]])/edge_length[:,None]
    along=np.column_stack([np.cos(yaw),np.sin(yaw)])
    across=np.column_stack([-np.sin(yaw),np.cos(yaw)])
    axes=np.concatenate([np.broadcast_to(object_axes,(len(reference),*object_axes.shape)),
                         along[:,None,:],across[:,None,:]],axis=1)
    projected=np.einsum('vd,nad->nav',polygon,axes)
    body_radius=length/2*np.abs(np.einsum('nd,nad->na',along,axes))
    body_radius+=width/2*np.abs(np.einsum('nd,nad->na',across,axes))
    origin=np.einsum('nd,nad->na',reference+center_offset*along,axes)
    coefficient=np.einsum('nd,nad->na',normals,axes)
    lower=projected.min(axis=2)-body_radius-clearance-origin
    upper=projected.max(axis=2)+body_radius+clearance-origin
    nonparallel=np.abs(coefficient)>1e-9
    first=np.divide(lower,coefficient,out=np.zeros_like(lower),where=nonparallel)
    second=np.divide(upper,coefficient,out=np.zeros_like(upper),where=nonparallel)
    low=np.where(nonparallel,np.minimum(first,second),-np.inf)
    high=np.where(nonparallel,np.maximum(first,second),np.inf)
    impossible=(~nonparallel)&((lower>0.)|(upper<0.))
    low=np.max(np.where(impossible,np.inf,low),axis=1)
    high=np.min(np.where(impossible,-np.inf,high),axis=1)
    active=low<=high
    return np.where(active,low,np.inf),np.where(active,high,-np.inf),active
