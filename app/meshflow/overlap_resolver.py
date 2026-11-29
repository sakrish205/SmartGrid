"""Conservative duplicate suppression. Never infer coating footprint from pitch."""
import numpy as np

def unique_strokes(records,eps):
    seen=set();out=[]
    for rec in records:
        pts=np.asarray(rec[3],float)
        # Exact geometry at numerical resolution, invariant to traversal sign.
        q=tuple(map(tuple,np.rint(pts/max(eps,1e-9)).astype(np.int64)))
        key=min(q,q[::-1])
        if key not in seen:
            seen.add(key);out.append(rec)
    return out,len(records)-len(out)
