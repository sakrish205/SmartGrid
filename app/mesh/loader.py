from __future__ import annotations

import os

import trimesh


def _load_step(filepath: str, mesh_size_factor: float = 0.05, *, target_unit: str | None = None) -> trimesh.Trimesh:
    """Tessellate a STEP file via gmsh.

    mesh_size_factor controls triangle density relative to the model bounding box:
      0.02 = fine  (slow, many triangles)
      0.05 = medium (default, good balance)
      0.10 = coarse (fast, fewer triangles)
    """
    import gmsh
    import numpy as np
    # interruptible=False: skip gmsh's SIGINT handler install, which only
    # works on the main thread — load_mesh runs in a background QThread.
    gmsh.initialize(interruptible=False)
    try:
        gmsh.option.setNumber('General.Verbosity', 0)
        if target_unit is not None:
            gmsh.option.setString('Geometry.OCCTargetUnit',target_unit)
        gmsh.model.occ.importShapes(filepath)
        gmsh.model.occ.synchronize()
        # Prevent over-tessellation on large/complex CAD by setting a minimum element size
        bbox = gmsh.model.getBoundingBox(-1, -1)  # (xmin,ymin,zmin,xmax,ymax,zmax)
        diagonal = ((bbox[3]-bbox[0])**2 + (bbox[4]-bbox[1])**2 + (bbox[5]-bbox[2])**2) ** 0.5
        min_size = max(diagonal * mesh_size_factor, 0.5)
        gmsh.option.setNumber('Mesh.CharacteristicLengthMin', min_size)
        gmsh.model.mesh.generate(2)
        _, coords, _ = gmsh.model.mesh.getNodes()
        verts = coords.reshape(-1, 3)
        _, _, conn = gmsh.model.mesh.getElements(2)   # triangles
        faces = conn[0].reshape(-1, 3).astype(np.int64) - 1  # gmsh is 1-indexed
    finally:
        gmsh.finalize()
    # gmsh output is already clean — skip expensive process=True repair
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    trimesh.repair.fix_normals(mesh)
    return mesh


def load_mesh(filepath: str, *, step_target_unit: str | None = None,
              preserve_indexed_obj: bool = False) -> trimesh.Trimesh:
    """Load STL, OBJ, or STEP, repair winding/normals, validate."""
    if os.path.splitext(filepath)[1].lower() in ('.step', '.stp'):
        return _load_step(filepath) if step_target_unit is None else _load_step(filepath, target_unit=step_target_unit)
    # Factory-only opt-in: retain explicit indices and signed shell winding
    # for already closed, consistently oriented OBJ sources. Open or damaged
    # OBJ inputs keep the existing repair path, as do STL and Standard Mode.
    raw = None
    indexed_fallback=False
    if preserve_indexed_obj and os.path.splitext(filepath)[1].lower() == '.obj':
        import numpy as np
        indexed = trimesh.load(filepath, force='mesh', process=False)
        if (isinstance(indexed, trimesh.Trimesh) and len(indexed.faces) >= 4
                and np.isfinite(indexed.vertices).all()
                and indexed.is_watertight and indexed.is_winding_consistent
                and np.all(indexed.area_faces > 0)):
            indexed.metadata['_smartgrid_preserve_indexed_obj'] = True
            return indexed
        raw=indexed
        indexed_fallback=True
    else:
        raw = trimesh.load(filepath, force='mesh')

    # OBJ with material groups returns a Scene; merge into one Trimesh
    if isinstance(raw, trimesh.Scene):
        raw = raw.dump(concatenate=True)

    if not isinstance(raw, trimesh.Trimesh):
        raise ValueError(f"Could not load a single mesh from: {filepath}")

    if indexed_fallback:raw.process(validate=False)
    if raw.is_empty or len(raw.faces) < 4:
        raise ValueError("Mesh has no usable faces — check the file.")

    # Real-world STL/OBJ exports commonly have inconsistent face winding
    # (flipped normals on a subset of triangles) — _load_step already repairs
    # this for STEP via gmsh tessellation; STL/OBJ never got the same repair.
    # Pure topology/orientation correction: never moves a vertex.
    trimesh.repair.fix_normals(raw, multibody=True)

    return raw
