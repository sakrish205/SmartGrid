"""Run in your real SmartGrid installation before opening the GUI.
Uses real app modules; no stubs, writes no project files, actuates no hardware.
Usage: python verify_smartgrid_v4.py --project-root C:\\path\\SmartGrid
"""
from pathlib import Path
import argparse,sys,inspect,json,time
import numpy as np
import trimesh


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--project-root',default='.')
    args=parser.parse_args();root=Path(args.project_root).resolve()
    if not (root/'app'/'meshflow'/'core_generator.py').is_file():raise SystemExit(f'SmartGrid project not found: {root}')
    sys.path.insert(0,str(root))
    from app.meshflow import core_generator,region_manager,transition_planner,geometry
    from app.mesh.preprocessor import preprocess
    from app.path.path_model import PaintRoute,PaintPass,Connection
    from app.meshflow.open_decisions import LanePitchStrategy
    print('Loaded Mesh Flow:',core_generator.__file__)
    print('Generator signature:',inspect.signature(core_generator.generate_mesh_flow_route))
    box=trimesh.creation.box(extents=[240,160,100]);keep=box.face_normals[:,2]>-.9
    shell=trimesh.Trimesh(vertices=box.vertices,faces=box.faces[keep],process=False)
    for inverted in (False,True):
        m=shell.copy()
        if inverted:m.invert()
        md=preprocess(m,'meshflow_v4_preflight_synthetic',up_axis=2)
        for label in ('LEFT','RIGHT','TOP'):
            region=region_manager.build_regions(md,[label])[0]
            r=core_generator.generate_mesh_flow_route(md,region,LanePitchStrategy.EXPLICIT_SETTING,30.,0.,np.array([1.,0.,0.]),20.)
            assert isinstance(r,PaintRoute) and r.passes
            assert all(isinstance(p,PaintPass) and len(p.points)==2 for p in r.passes)
            assert all(p.normals.shape==p.points.shape and len(p.tangent)==len(p.points) for p in r.passes)
            assert all(isinstance(c,Connection) and not c.process_state.gun_on for c in r.connections)
            n=region_manager.side_vectors(2)[label]
            assert np.allclose(r.spray_normal,n)
            assert all(np.min(p.points@n)>np.max(m.vertices@n) for p in r.passes)
            assert all(np.allclose(c.points[0],r.passes[c.from_pass_id].points[-1]) and np.allclose(c.points[-1],r.passes[c.to_pass_id].points[0]) for c in r.connections)
            print(f'PASS {label} inverted={inverted}: {len(r.passes)} passes, {len(r.connections)} connections')
    from app.meshflow.global_route_planner import generate_global_route
    md=preprocess(shell,'meshflow_v4_multi_region',up_axis=2)
    regs=region_manager.build_regions(md,['LEFT','RIGHT','TOP'])
    masks=[set(r.face_indices) for r in regs]
    assert sum(map(len,masks))==len(set().union(*masks))
    route=generate_global_route(md,regs,LanePitchStrategy.EXPLICIT_SETTING,30.,user_direction=np.array([1.,0.,0.]),standoff_mm=20.)
    assert len(route.connections)==len(route.passes)-1
    assert all(c.from_pass_id==p.id and c.to_pass_id==q.id and np.allclose(c.points[0],p.points[-1]) and np.allclose(c.points[-1],q.points[0]) for p,q,c in zip(route.passes,route.passes[1:],route.connections))
    print('PASS V4 exclusive face ownership and global preview continuity')
    print('V4 actual-host synthetic preflight PASSED. GUI and real workpiece still require testing.')
if __name__=='__main__':main()
