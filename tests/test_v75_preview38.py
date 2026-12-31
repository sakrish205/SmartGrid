import numpy as np
import trimesh
from scipy.spatial import cKDTree

from app.meshflow.recovery_topology import missed_components, topology_windows
from app.path.coverage_candidates import compatible_hits


def test_fixed_normal_matches_independent_radius_oracle():
    rng=np.random.default_rng(38)
    xyz=rng.normal(size=(100,3)); pts=rng.normal(size=(300,3)); ns=np.tile([0.,0.,1.],(100,1))
    normals=rng.normal(size=(300,3)); normals[:4]=[[0,0,.5],[0,0,-.5],[0,0,np.nextafter(.5,1)],[0,0,np.nextafter(.5,0)]]
    for unsigned in (False,True):
        align=normals@ns.T
        expected=np.any((np.linalg.norm(pts[:,None]-xyz,axis=2)<2)&((abs(align) if unsigned else align)>.5),axis=1)
        np.testing.assert_array_equal(compatible_hits(cKDTree(xyz),ns,pts,normals,2,unsigned),expected)

def test_topology_window_order_matches_reference():
    mesh=trimesh.creation.icosphere(subdivisions=3); ids=np.arange(len(mesh.faces)); points=mesh.triangles_center; w=mesh.area_faces
    d,s=np.eye(3)[:2]; pitch=.2; uv=np.column_stack((points@d,points@s)); labels=missed_components(mesh,ids)
    _,inv=np.unique(np.column_stack((labels,np.floor(uv/(pitch*.5)).astype(np.int64))),axis=0,return_inverse=True)
    expected=[]
    for k in np.argsort(-np.bincount(inv,weights=w),kind='stable')[:24]:
        mask=inv==k; v=uv[mask]; expected.append((np.average(v[:,1],weights=w[mask]),v[:,0].min()-pitch*.25,v[:,0].max()+pitch*.25))
    np.testing.assert_array_equal(topology_windows(mesh,ids,points,w,d,s,pitch),expected)
