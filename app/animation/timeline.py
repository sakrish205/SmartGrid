"""Distance clock and cached rotation interpolation."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def frozen(a):
    a = np.asarray(a, dtype=float)
    if not np.isfinite(a).all():
        raise ValueError('Nonfinite animation geometry')
    return np.frombuffer(a.tobytes(), dtype=float).reshape(a.shape)


def frame(normal, tangent):
    n = np.asarray(normal, float)
    if n.shape != (3,) or not np.isfinite(n).all() or np.linalg.norm(n) < 1e-9:
        raise ValueError('Missing or invalid spray direction')
    z = -n / np.linalg.norm(n)
    x = np.asarray(tangent, float)
    if x.shape != (3,) or not np.isfinite(x).all():
        raise ValueError('Invalid tangent')
    x = x - np.dot(x, z)*z
    if np.linalg.norm(x) < 1e-6:
        ref = np.array([0.,1.,0.]) if abs(z[1]) < .9 else np.array([1.,0.,0.])
        x = np.cross(z, ref)
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(z,x), z))


@dataclass(frozen=True)
class Segment:
    points: np.ndarray
    matrices: np.ndarray
    speed: float
    on: bool
    width: float
    standoff: float
    owner: str
    kind: str
    face_ids: object = None

    def __post_init__(self):
        p, r = frozen(self.points), frozen(self.matrices)
        if p.ndim != 2 or p.shape[1:] != (3,) or len(p) < 2 or r.shape != (len(p),3,3):
            raise ValueError('Invalid animation segment shape')
        if not np.allclose(r.transpose(0,2,1) @ r, np.eye(3), atol=1e-6, rtol=0) or not np.allclose(np.linalg.det(r),1,atol=1e-6,rtol=0):
            raise ValueError('Invalid animation rotation')
        if not np.isfinite([self.speed,self.width,self.standoff]).all() or self.speed <= 0 or self.width <= 0 or self.standoff < 0:
            raise ValueError('Invalid animation parameters')
        object.__setattr__(self,'points',p); object.__setattr__(self,'matrices',r)
        if self.face_ids is not None:
            ids=np.asarray(self.face_ids,dtype=np.int64); object.__setattr__(self,'face_ids',np.frombuffer(ids.tobytes(),dtype=np.int64))


def transit(points, left, right, kind='travel'):
    p=np.asarray(points,float)
    if len(p)<2 or not np.allclose(p[0],left.points[-1],atol=1e-6,rtol=0) or not np.allclose(p[-1],right.points[0],atol=1e-6,rtol=0):
        raise ValueError('Connector endpoint mismatch')
    d=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    u=d/d[-1] if d[-1]>1e-9 else np.linspace(0,1,len(p))
    r=Slerp([0.,1.],Rotation.from_matrix(np.stack([left.matrices[-1],right.matrices[0]])))(u).as_matrix()
    return Segment(p,r,left.speed,False,left.width,left.standoff,left.owner,kind)


class Timeline:
    def __init__(self, segments, warning=''):
        self.segments=tuple(segments); self.warning=warning
        self.edges=[]; ends=[]; self.starts=[]; t=0.; previous=None
        for s in self.segments:
            if previous is not None and not np.allclose(previous,s.points[0],atol=1e-6,rtol=0):
                raise ValueError('Disconnected animation snapshot')
            self.starts.append(t)
            for i,d in enumerate(np.linalg.norm(np.diff(s.points,axis=0),axis=1)):
                if d<=1e-9: continue
                self.edges.append((s,i)); t+=float(d)/s.speed; ends.append(t)
            previous=s.points[-1]
        if not self.edges: raise ValueError('No nonzero animation movements')
        self.ends=frozen(ends); self.total=t
        # Cache one vectorized quaternion conversion per segment; sample via normalized SLERP.
        self.quats={id(s):Rotation.from_matrix(s.matrices).as_quat() for s in self.segments}

    def sample(self,t):
        t=float(np.clip(t,0,self.total)); k=min(int(np.searchsorted(self.ends,t,side='right')),len(self.edges)-1)
        s,i=self.edges[k]; start=0. if k==0 else self.ends[k-1]; u=(t-start)/(self.ends[k]-start)
        p=s.points[i]+u*(s.points[i+1]-s.points[i]); a,b=self.quats[id(s)][i:i+2]
        dot=float(np.dot(a,b))
        if dot<0: b=-b; dot=-dot
        dot=np.clip(dot,0.,1.)
        if dot>.9995: q=a+u*(b-a)
        else:
            angle=np.arccos(dot); q=(np.sin((1-u)*angle)*a+np.sin(u*angle)*b)/np.sin(angle)
        r=Rotation.from_quat(q/np.linalg.norm(q)).as_matrix()
        if t>=self.total: p=self.segments[-1].points[-1]; r=self.segments[-1].matrices[-1]
        return p,r,s,k,bool(s.on and t<self.total)
