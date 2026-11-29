"""Bounded per-obstacle passing patterns with stable candidate metadata."""
import itertools


# CorridorCandidate 클래스는 이석규 담당
class CorridorCandidate(tuple):
    # __new__ 함수는 이석규 담당
    def __new__(cls,side,ds,ss,indices,apex,topology=None,observation_end=None):
        value=tuple.__new__(cls,(side,ds,ss,indices,apex))
        value.topology=dict(topology or {})
        value.observation_end=observation_end
        return value


# passing_side 함수는 이석규 담당
def passing_side(topology,boxes,cur_s,cur_d,length,body_radius):
    wrap=lambda s:(s+length/2)%length-length/2
    future=[o for o in boxes if o.id in topology and wrap(o.s_end-cur_s)>=-body_radius-.13]
    if future:
        nearest=min(future,key=lambda o:wrap(o.s_center-cur_s))
        return 'left' if topology[nearest.id] else 'right'
    return 'left' if cur_d>0. else 'right'


# passing_patterns 함수는 이석규 담당
def passing_patterns(boxes,cur_s,cur_d,length):
    if not 1<=len(boxes)<=4 or len({o.id for o in boxes})!=len(boxes):return []
    wrap=lambda s:(s+length/2)%length-length/2
    boxes=sorted(boxes,key=lambda o:wrap(o.s_center-cur_s))
    patterns=[{o.id:left for o,left in zip(boxes,values)} for values in itertools.product([False,True],repeat=len(boxes))]
    # cost 함수는 이석규 담당
    def cost(pattern):
        future=[o for o in boxes if wrap(o.s_end-cur_s)>=-.45]
        values=[o.d_left+.24 if pattern[o.id] else o.d_right-.24 for o in future]
        changes=sum(pattern[a.id]!=pattern[b.id] for a,b in zip(future,future[1:]))
        return sum(abs(v) for v in values)+.3*changes+(.2*abs(values[0]-cur_d) if values else 0.)
    return sorted(patterns,key=cost)
