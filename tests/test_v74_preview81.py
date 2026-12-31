from types import SimpleNamespace as NS

import numpy as np

from app.animation.video import frame_times
from app.factory.v74_exterior import meshflow_upper_search


def test_early_upper_search_uses_all_directions_and_validates():
    a=np.array([0.,2.,5.]); b=np.array([10.,8.,5.])
    g=NS(mesh=NS(bounds=np.array([[0.,0.,0.],[10.,10.,10.]])),eps=1e-7,checkpoint=lambda:None,validate=lambda *args:True)
    down=np.array([0.,0.,-1.]); left=np.array([-1.,0.,0.]); right=-left
    pts,length,count,_,_=meshflow_upper_search(a,b,[(down,down)]*9+[(left,right)],g,1.)
    assert count==10 and length>0 and np.array_equal(pts[0],a) and np.array_equal(pts[-1],b)
    g.validate=lambda *args:False
    assert meshflow_upper_search(a,b,[(left,right)],g,1.)[0] is None


def test_upper_timeout_and_video_timing():
    def timeout(): raise TimeoutError('limit')
    g=NS(checkpoint=timeout)
    assert meshflow_upper_search(None,None,[(None,None)],g,1.)[-1]
    assert len(list(frame_times(110.5,30,1)))==3316
