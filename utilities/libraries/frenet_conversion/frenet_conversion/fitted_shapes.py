"""Sensor-only temporal support and shared fitted-static-shape validation.

Geometric hypotheses alone are not association evidence. Accepted records
require compatible tracked ROIs and independent viewpoints or complete
visible-ray confirmation on three scans. These empirical
gates apply to the explicitly known square scene, not arbitrary clutter.
"""
import copy,json,math
import numpy as np
from .square_fit import _convex_hull
from .shape_rays import confirmation_padding,prior_confirmation_padding

LIFETIME_NS=2_000_000_000
CERTIFICATE_LIFETIME_NS=30_000_000_000


# declare_shape_usage 함수는 이석규 담당
def declare_shape_usage(node):
    """Opt-in fixed startup configuration shared by both path consumers."""
    from rcl_interfaces.msg import ParameterDescriptor,ParameterType,FloatingPointRange
    fields=[('use_fitted_shapes',False,ParameterDescriptor(type=ParameterType.PARAMETER_BOOL,read_only=True)),
            ('known_square_side',.30,ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE,read_only=True,
                floating_point_range=[FloatingPointRange(from_value=.01,to_value=1.,step=0.)]))]
    for name,default,descriptor in fields:
        if node.has_parameter(name):node.set_descriptor(name,descriptor)
        else:node.declare_parameter(name,default,descriptor)
    enabled=bool(node.get_parameter('use_fitted_shapes').value)
    return enabled,ShapeCache(float(node.get_parameter('known_square_side').value)) if enabled else None


# _integer 함수는 이석규 담당
def _integer(value):
    return type(value) is int and 0<=value<10**19


# _polygon 함수는 이석규 담당
def _polygon(value):
    p=np.asarray(value,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or not 3<=len(p)<=64 or not np.isfinite(p).all() or np.max(np.abs(p))>1e5:
        raise ValueError('Invalid polygon')
    edges=np.roll(p,-1,axis=0)-p
    rel=p[None,:,:]-p[:,None,:]
    cross=edges[:,None,0]*rel[:,:,1]-edges[:,None,1]*rel[:,:,0]
    nxt=np.roll(edges,-1,axis=0);turn=edges[:,0]*nxt[:,1]-edges[:,1]*nxt[:,0]
    if (min(np.linalg.norm(edges,axis=1))<1e-8 or not (np.all(cross>=-1e-9) or np.all(cross<=1e-9))
            or not (np.all(turn>1e-10) or np.all(turn< -1e-10))):
        raise ValueError('Nonconvex or degenerate polygon')
    return p


# _contains 함수는 이석규 담당
def _contains(poly,points):
    edges=np.roll(poly,-1,axis=0)-poly;rel=points[None,:,:]-poly[:,None,:]
    cross=edges[:,None,0]*rel[:,:,1]-edges[:,None,1]*rel[:,:,0]
    return bool(np.all(cross>=-1e-8) or np.all(cross<=1e-8))


# _span 함수는 이석규 담당
def _span(points):
    return float(np.max(np.linalg.norm(points[:,None,:]-points[None,:,:],axis=2)))


# _reject_constant 함수는 이석규 담당
def _reject_constant(value):
    raise ValueError('Nonfinite JSON value')


# shape_packet 함수는 이석규 담당
def shape_packet(records,invalidated,side=.30):
    return json.dumps(dict(schema=1,frame='map',side=side,objects=records,invalidated=invalidated),allow_nan=False)


# roi_regions 함수는 이석규 담당
def roi_regions(ss,ds,beams,boxes,length,padding=.10):
    """Keep raw beam identity and expose association conflicts explicitly."""
    ss,ds=np.asarray(ss,dtype=float),np.asarray(ds,dtype=float)
    try:padding=float(padding)
    except (ValueError,TypeError,OverflowError):return []
    if (ss.ndim!=1 or ds.shape!=ss.shape or len(beams)!=len(ss) or len(boxes)>32
            or not np.isfinite([ss,ds]).all() or not np.isfinite(length) or length<=0
            or not np.isfinite(padding) or not 0<=padding<=1.):return []
    wrap=lambda x:(x+length/2)%length-length/2
    valid=[];masks=[]
    for box in boxes:
        try:
            start,end,right,left=[float(box[k]) for k in ['start','end','right','left']]
            if (not _integer(box['id']) or not np.isfinite([start,end,right,left]).all()
                    or not 0<(end-start)%length<=1. or not 0<left-right<=1.):continue
            mask=(wrap(ss-start)>=-padding)&(wrap(end-ss)>=-padding)&(ds>=right-padding)&(ds<=left+padding)
            valid.append(box);masks.append(mask)
        except (TypeError,ValueError,KeyError):continue
    if not masks:return []
    count=np.sum(masks,axis=0)
    return [dict(id=b['id'],indices=np.flatnonzero(mask).tolist(),beams=[int(beams[j]) for j in np.flatnonzero(mask)],
                 unique=bool(np.all(count[mask]==1))) for b,mask in zip(valid,masks)]


# TemporalShapeGate 클래스는 이석규 담당
class TemporalShapeGate:
    # __init__ 함수는 이석규 담당
    def __init__(self,side=.30):
        if not np.isfinite(side) or not .01<=side<=5.:raise ValueError('Invalid known side')
        self.side=float(side);self.history={};self.accepted={}
        self.certificates={};self.confirmation_history={}

    # invalidate 함수는 이석규 담당
    def invalidate(self,ident):
        self.history.pop(ident,None);self.accepted.pop(ident,None)
        self.certificates.pop(ident,None);self.confirmation_history.pop(ident,None)

    # quarantine 함수는 이석규 담당
    def quarantine(self,ident,keep_fit_history=False):
        """Revoke public admission; retain bounded evidence only for NEW proof.

        A certificate is not a usable object record by itself. Neither its
        stamp nor its original30s cap is renewed, and publication still needs
        three fresh complete current confirmations through the same validator.
        """
        if not keep_fit_history:self.history.pop(ident,None)
        self.accepted.pop(ident,None)
        self.confirmation_history.pop(ident,None)

    # get 함수는 이석규 담당
    def get(self,ident,now_ns):
        record=self.accepted.get(ident)
        if record is None:return None
        evidence=record.get('geometry_evidence')
        if evidence is not None and not 0<=now_ns-evidence['stamp_ns']<=CERTIFICATE_LIFETIME_NS:
            self.invalidate(ident);return None
        if not 0<=now_ns-record['stamp_ns']<=LIFETIME_NS:
            if now_ns>=record['stamp_ns']:self.accepted.pop(ident,None)
            return None
        return copy.deepcopy(record)

    # records 함수는 이석규 담당
    def records(self,now_ns):
        for ident,record in list(self.certificates.items()):
            if now_ns-record['stamp_ns']>CERTIFICATE_LIFETIME_NS:self.invalidate(ident)
        records=[r for ident in list(self.accepted) if (r:=self.get(ident,now_ns)) is not None]
        # Complete public snapshots obey the consumer's16-object contract.
        # Eviction returns that ID to raw geometry; private evidence alone
        # never supplies collision geometry.
        for record in sorted(records,key=lambda r:r['stamp_ns'])[:-16]:
            self.accepted.pop(record['id'],None)
        return [r for r in records if r['id'] in self.accepted]

    # confirm 함수는 이석규 담당
    def confirm(self,ident,stamp_ns,sensor,beams,points,track_center,now_ns,static,unique,pose_error,ray_support):
        """Fresh measurements of a previously fitted, bounded static object.

        A partial FOV never creates geometry. All ROI points and every predicted
        visible ray must agree with the original, nonrecursive certificate.
        """
        certificate=self.certificates.get(ident)
        if certificate is None:return None
        if static is not True or unique is not True:
            self.invalidate(ident);return None
        try:
            if (not _integer(stamp_ns) or not _integer(now_ns) or not 0<=now_ns-stamp_ns<=300_000_000
                    or not 0<=stamp_ns-certificate['stamp_ns']<=CERTIFICATE_LIFETIME_NS):return None
            sensor=np.asarray(sensor,dtype=float);points=np.asarray(points,dtype=float);track=np.asarray(track_center,dtype=float)
            if (sensor.shape!=(2,) or track.shape!=(2,) or points.ndim!=2 or points.shape[1]!=2
                    or not np.isfinite(sensor).all() or not np.isfinite(track).all() or not np.isfinite(points).all()
                    or not np.isfinite(pose_error) or not 0<=pose_error<=.02
                    or np.linalg.norm(track-certificate['center'])>.35
                    or len(points)!=len(beams) or len(beams)<8
                    or any(type(b) is not int or b<0 for b in beams)
                    or any(b-a!=1 for a,b in zip(beams,beams[1:]))):
                self.invalidate(ident);return None
            if not _contains(np.asarray(certificate['polygon']),points):
                # Once public admission is gone, allow a NEW consistent
                # three-fit sequence to replace a bad prior. Do not erase
                # that new sequence on every still-conflicting old prior.
                self.quarantine(ident,keep_fit_history=ident not in self.accepted);return None
            padding=prior_confirmation_padding(ray_support)
            if padding is None:
                self.confirmation_history.pop(ident,None);return None
            history=self.confirmation_history.get(ident,[])
            if history and stamp_ns<=history[-1]['stamp_ns']:return None
            if history and stamp_ns-history[-1]['stamp_ns']>350_000_000:history=[]
            item=dict(stamp_ns=stamp_ns,sensor=sensor.tolist(),pose_error=float(pose_error),
                      proof=dict(copy.deepcopy(ray_support),stamp_ns=stamp_ns))
            history=(history+[item])[-3:];self.confirmation_history[ident]=history
            if len(history)<2 or not 40_000_000<=stamp_ns-history[0]['stamp_ns']<=500_000_000:return None  # EXPERIMENTAL (was 3, 80ms)
            sensors=np.array([r['sensor'] for r in history]);padding=max(prior_confirmation_padding(r['proof']) for r in history)
            pose=max(r['pose_error'] for r in history);total=padding+pose
            noise=np.array([[-total,-total],[-total,total],[total,total],[total,-total]])
            polygon=_convex_hull((np.asarray(certificate['polygon'])[:,None,:]+noise).reshape(-1,2))
            record=dict(id=ident,stamp_ns=stamp_ns,center=copy.deepcopy(certificate['center']),
                nominal=copy.deepcopy(certificate['nominal']),polygon=[list(p) for p in polygon],
                support_stamps_ns=[r['stamp_ns'] for r in history],sensors=sensors.tolist(),
                rms=certificate['rms'],pose_error=pose,geometry_evidence=copy.deepcopy(certificate),
                ray_supports=[r['proof'] for r in history],ray_padding_m=padding,
                association=dict(method='tracked_roi_static_confirmation_v3',roi_unique=True,
                    contiguous=True,static=True,viewpoint_span_m=_span(sensors)))
            # Apply the same consumer protocol validator before publication.
            if ShapeCache(self.side).update(shape_packet([record],[]),now_ns)!=1:return None
            self.accepted[ident]=record
            return copy.deepcopy(record)
        except (ValueError,TypeError,KeyError,OverflowError):
            self.invalidate(ident);return None

    # observe 함수는 이석규 담당
    def observe(self,ident,stamp_ns,fit,sensor,beams,track_center,now_ns,static,unique,pose_error,frame='map',ray_support=None):
        if not _integer(ident) or not _integer(stamp_ns) or not _integer(now_ns):return None
        if static is not True or unique is not True or frame!='map':
            self.invalidate(ident);return None
        if not 0<=now_ns-stamp_ns<=300_000_000:return None
        if fit is None:return None
        try:
            sensor=np.asarray(sensor,dtype=float);track=np.asarray(track_center,dtype=float)
            center=np.asarray(fit.center,dtype=float);nominal=_polygon(fit.corners);poly=_polygon(fit.envelope)
            if (sensor.shape!=(2,) or track.shape!=(2,) or center.shape!=(2,) or not np.isfinite([sensor,track,center]).all()
                    or not np.isfinite(pose_error) or not 0<=pose_error<=.02
                    or np.linalg.norm(center-track)>.35 or not _contains(poly,nominal)):
                self.invalidate(ident);return None
            if (len(beams)<8 or len(beams)!=sum(fit.face_counts) or any(type(b) is not int or b<0 for b in beams)
                    or any(b-a!=1 for a,b in zip(beams,beams[1:]))):
                self.invalidate(ident);return None
        except (TypeError,ValueError,AttributeError):
            self.invalidate(ident);return None
        history=self.history.get(ident,[])
        if history and stamp_ns<=history[-1]['stamp_ns']:return None
        if history:
            last=history[-1]
            old=np.asarray(last['nominal']);distance=np.linalg.norm(nominal[:,None,:]-old[None,:,:],axis=2)
            conflict=(np.linalg.norm(center-last['center'])>.035 or max(distance.min(axis=1))>.05)
            if conflict or stamp_ns-last['stamp_ns']>350_000_000:
                self.quarantine(ident);history=[]
        noise=np.array([[-pose_error,-pose_error],[-pose_error,pose_error],[pose_error,pose_error],[pose_error,-pose_error]])
        expanded=_convex_hull((poly[:,None,:]+noise).reshape(-1,2))
        item=dict(stamp_ns=stamp_ns,center=center.tolist(),nominal=nominal.tolist(),polygon=[list(p) for p in expanded],
                  sensor=sensor.tolist(),pose_error=float(pose_error),rms=float(fit.rms))
        if confirmation_padding(ray_support) is not None:
            item['ray_support']=dict(copy.deepcopy(ray_support),stamp_ns=stamp_ns)
        history=(history+[item])[-3:];self.history[ident]=history
        if len(self.history)>128:
            oldest=min(self.history,key=lambda i:self.history[i][-1]['stamp_ns']);self.invalidate(oldest)
        if len(history)<2 or not 40_000_000<=stamp_ns-history[0]['stamp_ns']<=500_000_000:return None  # EXPERIMENTAL (was 3, 80ms)
        sensors=np.array([r['sensor'] for r in history]);span=_span(sensors)
        method='tracked_roi_temporal_v1';ray_padding=None
        if span<.03:
            paddings=[confirmation_padding(r.get('ray_support')) for r in history]
            if any(v is None for v in paddings):return None
            method='tracked_roi_temporal_rays_v2';ray_padding=max(paddings)
        envelope=_convex_hull(np.concatenate([r['polygon'] for r in history]))
        if ray_padding is not None:
            noise=np.array([[-ray_padding,-ray_padding],[-ray_padding,ray_padding],
                            [ray_padding,ray_padding],[ray_padding,-ray_padding]])
            envelope=_convex_hull((np.asarray(envelope)[:,None,:]+noise).reshape(-1,2))
        record=dict(id=ident,stamp_ns=stamp_ns,center=center.tolist(),nominal=nominal.tolist(),polygon=[list(p) for p in envelope],
            support_stamps_ns=[r['stamp_ns'] for r in history],sensors=sensors.tolist(),rms=max(r['rms'] for r in history),
            pose_error=max(r['pose_error'] for r in history),association=dict(method=method,
                roi_unique=True,contiguous=True,static=True,viewpoint_span_m=span))
        if ray_padding is not None:
            record['ray_supports']=[copy.deepcopy(r['ray_support']) for r in history]
            record['ray_padding_m']=ray_padding
        self.accepted[ident]=record
        self.certificates[ident]=copy.deepcopy(record);self.confirmation_history.pop(ident,None)
        for old in sorted(self.certificates,key=lambda i:self.certificates[i]['stamp_ns'])[:-128]:self.invalidate(old)
        if ident not in self.accepted:return None
        return copy.deepcopy(record)


# ShapeCache 클래스는 이석규 담당
class ShapeCache:
    # __init__ 함수는 이석규 담당
    def __init__(self,side=.30):
        self.side=float(side);self.entries={};self.snapshot_stamp_ns=-1

    # get 함수는 이석규 담당
    def get(self,ident,now_ns):
        r=self.entries.get(ident)
        if r is None or not 0<=now_ns-r['stamp_ns']<=LIFETIME_NS:return None
        evidence=r.get('geometry_evidence')
        if evidence is not None and not 0<=now_ns-evidence['stamp_ns']<=CERTIFICATE_LIFETIME_NS:return None
        return copy.deepcopy(r)

    # geometry 함수는 이석규 담당
    def geometry(self,obstacles,converter,length,now_ns):
        """One immutable geometry snapshot for admission and planning bounds."""
        originals=list(obstacles);adjusted=copy.deepcopy(originals);polygons={};blocked=set();records={}
        if not np.isfinite(length) or length<=0:return adjusted,polygons
        wrap=lambda x:(x+length/2)%length-length/2
        # A conflicting current detection must invalidate this ID for the
        # entire snapshot, including an older retained encounter member.
        for original in originals:
            ident=int(original.id);record=self.get(ident,now_ns)
            if record is None:continue
            try:
                raw=np.asarray(converter.get_cartesian([original.s_center],[original.d_center]))[:,0]
                if not original.is_static or not np.isfinite(raw).all() or np.linalg.norm(raw-record['center'])>.35:
                    blocked.add(ident)
                else:records[ident]=record
            except (ValueError,TypeError,AttributeError,IndexError):blocked.add(ident)
        for original,target in zip(originals,adjusted):
            if int(original.id) in blocked:continue
            record=records.get(int(original.id))
            if record is None or not original.is_static:continue
            try:
                center=np.asarray(record['center']);raw=np.asarray(converter.get_cartesian([original.s_center],[original.d_center]))[:,0]
                if not np.isfinite(raw).all() or np.linalg.norm(raw-center)>.35:continue
                polygon=np.asarray(record['polygon']);cs,cd=converter.get_frenet([center[0]],[center[1]])
                ps,pd=converter.get_frenet(polygon[:,0],polygon[:,1])
                if not np.isfinite(np.r_[cs,cd,ps,pd]).all():continue
                station=float(cs[0])%length;relative=wrap(np.asarray(ps)-station)
                target.s_center=station;target.d_center=float(cd[0])
                target.s_start=float((station+min(relative))%length);target.s_end=float((station+max(relative))%length)
                target.d_right=float(min(pd));target.d_left=float(max(pd))
                target.size=float(max(max(relative)-min(relative),max(pd)-min(pd)))
                polygons[int(original.id)]=polygon.copy()
            except (ValueError,TypeError,AttributeError,IndexError):continue
        return adjusted,polygons

    # update 함수는 이석규 담당
    def update(self,text,now_ns):
        if not isinstance(text,str) or len(text)>65536 or not _integer(now_ns):return 0
        try:
            data=json.loads(text,parse_constant=_reject_constant)
            if (data.get('schema')!=1 or data.get('frame')!='map' or not math.isclose(float(data['side']),self.side,rel_tol=0.,abs_tol=1e-9)
                    or not isinstance(data['objects'],list) or len(data['objects'])>16
                    or not isinstance(data.get('invalidated',[]),list) or len(data.get('invalidated',[]))>128):return 0
            ids=[r['id'] for r in data['objects']]
            if len(set(ids))!=len(ids) or any(not _integer(i) for i in ids+data.get('invalidated',[])):return 0
            authoritative=data.get('authoritative',False)
            if type(authoritative) is not bool:return 0
            snapshot=data.get('snapshot_stamp_ns')
            if authoritative and (not _integer(snapshot) or not 0<=now_ns-snapshot<=LIFETIME_NS
                                  or snapshot<=self.snapshot_stamp_ns):return 0
        except (ValueError,TypeError,KeyError,AttributeError,OverflowError):return 0
        for ident in data.get('invalidated',[]):self.entries.pop(ident,None)
        accepted=0;valid_ids=set()
        for record in data['objects']:
            try:
                ident=record['id'];stamp=record['stamp_ns'];support=record['support_stamps_ns']
                sensor=np.asarray(record['sensors'],dtype=float);center=np.asarray(record['center'],dtype=float)
                nominal=_polygon(record['nominal']);polygon=_polygon(record['polygon']);assoc=record['association']
                if (not _integer(stamp) or not 0<=now_ns-stamp<=LIFETIME_NS or len(nominal)!=4
                    or not isinstance(support,list) or not 3<=len(support)<=5 or any(not _integer(t) for t in support)
                    or any(b<=a for a,b in zip(support,support[1:])) or support[-1]!=stamp
                    or not 80_000_000<=support[-1]-support[0]<=500_000_000
                    or sensor.shape!=(len(support),2) or not np.isfinite(sensor).all()
                    or center.shape!=(2,) or not np.isfinite(center).all() or np.linalg.norm(center-nominal.mean(axis=0))>.01
                    or not _contains(polygon,nominal) or max(np.linalg.norm(polygon-center,axis=1))>self.side/math.sqrt(2)+.12
                    or not 0<=float(record['rms'])<=.006 or not 0<=float(record['pose_error'])<=.02
                    or any(assoc.get(k) is not True for k in ['roi_unique','contiguous','static'])
                    or not math.isclose(float(assoc['viewpoint_span_m']),_span(sensor),rel_tol=0.,abs_tol=1e-7)):
                    continue
                if assoc.get('method')=='tracked_roi_temporal_v1':
                    if _span(sensor)<.03:continue
                elif assoc.get('method')=='tracked_roi_temporal_rays_v2':
                    proofs=record.get('ray_supports')
                    if not isinstance(proofs,list) or len(proofs)!=len(support):continue
                    pads=[confirmation_padding(proof) for proof in proofs]
                    if any(v is None for v in pads) or any(proof.get('stamp_ns')!=stamp for proof,stamp in zip(proofs,support)):continue
                    padding=max(pads)
                    if not math.isclose(float(record.get('ray_padding_m',-1)),padding,rel_tol=0.,abs_tol=1e-9):continue
                    noise=np.array([[-padding,-padding],[-padding,padding],[padding,padding],[padding,-padding]])
                    if not _contains(polygon,(nominal[:,None,:]+noise).reshape(-1,2)):continue
                elif assoc.get('method')=='tracked_roi_static_confirmation_v3':
                    certificate=record.get('geometry_evidence')
                    if (not isinstance(certificate,dict) or certificate.get('id')!=ident
                            or certificate.get('association',{}).get('method') not in
                                ['tracked_roi_temporal_v1','tracked_roi_temporal_rays_v2']):continue
                    original_stamp=certificate.get('stamp_ns')
                    if (not _integer(original_stamp) or not 0<=stamp-original_stamp<=CERTIFICATE_LIFETIME_NS
                            or not 0<=now_ns-original_stamp<=CERTIFICATE_LIFETIME_NS
                            or ShapeCache(self.side).update(shape_packet([certificate],[]),original_stamp)!=1
                            or not np.array_equal(nominal,np.asarray(certificate['nominal']))
                            or not np.array_equal(center,np.asarray(certificate['center']))
                            or record['rms']!=certificate['rms']):continue
                    proofs=record.get('ray_supports')
                    if not isinstance(proofs,list) or len(proofs)!=len(support):continue
                    pads=[prior_confirmation_padding(proof) for proof in proofs]
                    if any(v is None for v in pads) or any(proof.get('stamp_ns')!=t for proof,t in zip(proofs,support)):continue
                    padding=max(pads)
                    if not math.isclose(float(record.get('ray_padding_m',-1)),padding,rel_tol=0.,abs_tol=1e-9):continue
                    total=padding+float(record['pose_error'])
                    noise=np.array([[-total,-total],[-total,total],[total,total],[total,-total]])
                    if not _contains(polygon,(np.asarray(certificate['polygon'])[:,None,:]+noise).reshape(-1,2)):continue
                else:continue
                edges=np.roll(nominal,-1,axis=0)-nominal
                if np.any(np.abs(np.linalg.norm(edges,axis=1)-self.side)>.015):continue
                if np.max(np.abs(np.sum(edges*np.roll(edges,-1,axis=0),axis=1)))>.002:continue
                valid_ids.add(ident)
                old=self.entries.get(ident)
                if old is not None and stamp<=old['stamp_ns']:continue
                self.entries[ident]=copy.deepcopy(record);accepted+=1
            except (ValueError,TypeError,KeyError,AttributeError,OverflowError):continue
        if authoritative:
            # The publisher sends its COMPLETE admitted set each cycle.
            # Missing or invalid records revoke old admission even when a
            # prior one-shot invalidation packet was lost at depth one.
            self.entries={ident:r for ident,r in self.entries.items() if ident in valid_ids}
            self.snapshot_stamp_ns=snapshot
        if len(self.entries)>128:
            for ident in sorted(self.entries,key=lambda i:self.entries[i]['stamp_ns'])[:-128]:self.entries.pop(ident)
        return accepted
