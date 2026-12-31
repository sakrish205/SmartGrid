from types import SimpleNamespace as NS

import numpy as np
import pytest

from app.animation.adapters import capture
from app.animation.demo_surface import demo_first_hits
from app.animation.timeline import Segment, Timeline, frame


def factory_capture(mode, status='valid'):
    def paint(x):
        return NS(gun_on=True,points=np.array([[x,0.,1.],[x+1.,0.,1.]]),
                  normals=np.array([[0.,0.,1.]]*2),tangents=np.array([[1.,0.,0.]]*2),speed_mmpm=60.)
    results=tuple(NS(model_id=mid,world=(paint(x),),animation_world=(paint(x),),
                     animation_warnings=(),coverage_states=None) for mid,x in [('a',0.),('b',5.)])
    models={mid:NS(model_id=mid,settings=NS(mode=mode,standoff_mm=1.,pitch_mm=2.)) for mid in ('a','b')}
    points=np.array([[1.,0.,1.],[2.,0.,3.],[5.,0.,1.]])
    if status=='mismatch': points[0,0]=2.
    tr=NS(source='a',target='b',points=None if status=='missing' else points,gun_on=False,reason='No certified exterior transfer')
    ui=NS(transfer_key='stale' if status=='stale' else 'current',current_transfer_key=lambda:'current',transfers=(tr,))
    proxy=NS(_factory=NS(c2_ui=ui,workspace=NS(get=models.__getitem__)))
    return capture(proxy,'All',captured=(None,None,results),captured_profile=NS())[2],points


@pytest.mark.parametrize('mode',['Adaptive','Conform','Mesh Flow'])
def test_checked_transfer_all_modes(mode):
    timeline,points=factory_capture(mode)
    assert not timeline.warning and '1/1 transfers' in timeline.pass_summary
    assert [s.kind for s in timeline.segments]==['paint','transfer','paint']
    tr=timeline.segments[1]
    np.testing.assert_array_equal(tr.points,points)
    assert not tr.on
    assert not timeline.sample(timeline.starts[1]+.01)[-1]


@pytest.mark.parametrize('status,reason',[('missing','No certified exterior transfer'),('stale','stale'),('mismatch','endpoint mismatch')])
def test_invalid_transfer_never_invented(status,reason):
    timeline,_=factory_capture('Mesh Flow',status)
    assert reason in timeline.warning and '0/1 transfers' in timeline.pass_summary
    assert len(timeline.segments)==1


def test_curved_connected_strip():
    # A connected cylindrical strip with noticeably curved local normals.
    import trimesh
    angles=np.linspace(-.6,.6,25); radius=10.
    vertices=np.array([[radius*np.sin(a),y,radius*np.cos(a)] for a in angles for y in [-.5,.5]])
    faces=np.array([[2*i,2*i+2,2*i+1] for i in range(24)]+[[2*i+1,2*i+2,2*i+3] for i in range(24)])
    mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    points=np.array([[0.,-.1,20.],[0.,.1,20.]])
    seg=Segment(points,np.stack([frame([0.,0.,1.],[0.,1.,0.])]*2),1.,True,12.,10.,'part','paint')
    stats={}; _,hits=demo_first_hits(mesh,np.eye(4),np.full(len(faces),3),Timeline([seg]),'part',unsigned=True,metrics=stats)
    assert np.isfinite(hits).any() and stats['rays']<=9*stats['poses']
    assert stats['painted_sides'] >= 32
