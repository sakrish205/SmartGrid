"""Factory indexed OBJ preservation; uncertainty is never resolved by index identity."""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest
import trimesh

from app.factory.topology import analyze_mesh
from app.factory.units import normalize_mesh_mm, source_unit_for
from app.factory.validation import Finding, Report, Status, preview_eligibility
from app.mesh.loader import load_mesh
from tests.test_factory_b3_shutdown import method


def fixture_mesh():
    a=trimesh.creation.box(extents=[10.,10.,10.])
    b=a.copy(); b.apply_translation([10.,10.,0.])  # exact edge contact
    cavity=trimesh.creation.box(extents=[2.,2.,2.]); cavity.invert()
    return trimesh.util.concatenate([a,b,cavity])


def export_obj(tmp_path,mesh):
    p=tmp_path/'test.obj'; mesh.export(p); return p


@pytest.mark.parametrize('repair',[True,False])
def test_closed_indexed_obj_keeps_indices_orientation_and_ambiguity(tmp_path,repair):
    original=fixture_mesh(); path=export_obj(tmp_path,original); before=path.read_bytes()
    m=load_mesh(str(path),preserve_indexed_obj=True)
    assert m.is_watertight and m.is_winding_consistent
    np.testing.assert_array_equal(m.vertices,original.vertices)
    np.testing.assert_array_equal(m.faces,original.faces)
    r=analyze_mesh(normalize_mesh_mm(m,'mm'),repair=repair)
    assert r.source_vertices==24 and r.source_faces==36 and r.source_watertight
    assert r.merged_vertices==r.winding_repairs==r.sheet_edges_separated==0
    assert len(r.unresolved_components)==3 and not r.solid_components
    assert sorted(c.signed_volume_mm3 for c in r.components)==pytest.approx([-8.,1000.,1000.])
    assert sum(c.nonmanifold_edges for c in r.components)==0
    assert sum(c.nonmanifold_vertices for c in r.components)==4
    w,ids=r.working_mesh(); assert w.is_watertight
    np.testing.assert_array_equal(w.triangles,m.triangles[ids])
    assert path.read_bytes()==before


def test_same_coordinate_same_shell_is_unresolved():
    # A torus-like connected shell with geometrically repeated vertices is
    # represented here by a triangulated box with opposite corner positions
    # coincident. Test the conservative reporting path without trusting it.
    m=trimesh.creation.icosphere(subdivisions=1)
    # choose two nonadjacent vertices, move one to the other's coordinate
    adjacency=set(map(tuple,m.edges_unique.tolist()))
    a,b=next((a,b) for a in range(len(m.vertices)) for b in range(a+1,len(m.vertices)) if (a,b) not in adjacency)
    m.vertices[b]=m.vertices[a]
    assert m.is_watertight and np.all(m.area_faces>0)
    m.metadata['_smartgrid_preserve_indexed_obj']=True
    r=analyze_mesh(m)
    assert len(r.components)==1 and r.components[0].nonmanifold_vertices==2
    assert not r.solid_components and r.merged_vertices==0
    assert r.working_mesh()[0].is_watertight


def test_clean_positive_obj_still_closed(tmp_path):
    m=load_mesh(str(export_obj(tmp_path,trimesh.creation.box())),preserve_indexed_obj=True)
    r=analyze_mesh(m); assert len(r.solid_components)==1 and not r.unresolved_components


def test_clean_negative_shell_remains_unresolved(tmp_path):
    m=trimesh.creation.box(); m.invert()
    r=analyze_mesh(load_mesh(str(export_obj(tmp_path,m)),preserve_indexed_obj=True))
    assert r.components[0].signed_volume_mm3<0 and not r.solid_components


def test_standard_obj_and_factory_stl_legacy(tmp_path):
    m=fixture_mesh(); p=export_obj(tmp_path,m)
    standard=load_mesh(str(p)); assert len(standard.vertices)<len(m.vertices)
    assert not standard.metadata.get('_smartgrid_preserve_indexed_obj')
    s=tmp_path/'box.stl'; trimesh.creation.box().export(s)
    a=load_mesh(str(s)); b=load_mesh(str(s),preserve_indexed_obj=True)
    np.testing.assert_array_equal(a.vertices,b.vertices); np.testing.assert_array_equal(a.faces,b.faces)


def test_open_obj_keeps_legacy_repair(tmp_path):
    m=trimesh.creation.box(); m.update_faces(np.arange(1,len(m.faces)))
    p=export_obj(tmp_path,m); a=load_mesh(str(p)); b=load_mesh(str(p),preserve_indexed_obj=True)
    assert not b.metadata.get('_smartgrid_preserve_indexed_obj')
    np.testing.assert_array_equal(a.vertices,b.vertices); np.testing.assert_array_equal(a.faces,b.faces)


def test_factory_worker_opt_in_and_scaled_geometry(tmp_path):
    p=export_obj(tmp_path,fixture_mesh()); loader=Mock(wraps=load_mesh)
    run=method('app/factory/importer.py','ImportWorker','run',Path=Path,source_unit_for=source_unit_for,normalize_mesh_mm=normalize_mesh_mm,analyze_mesh=analyze_mesh)
    worker=NS(requests=(NS(path=str(p),source_unit='cm',quantity=1,up_axis=2),),dependencies=lambda:(None,loader,lambda m,*a,**k:NS(trimesh_mesh=m),None),repair=True,cache={},isInterruptionRequested=lambda:False,loaded=NS(emit=Mock()),failed=NS(emit=Mock()),progress=NS(emit=Mock()))
    run(worker); worker.failed.emit.assert_not_called()
    loader.assert_called_once_with(str(p.resolve()),preserve_indexed_obj=True)
    g=worker.loaded.emit.call_args.args[1]; r=g.topology_report
    assert r.source_vertices==24 and len(r.unresolved_components)==3
    assert sorted(c.signed_volume_mm3 for c in r.components)==pytest.approx([-8000.,1e6,1e6])
    assert g.factory_working_mesh.is_watertight
    assert len(g.factory_working_source_ids)==36
