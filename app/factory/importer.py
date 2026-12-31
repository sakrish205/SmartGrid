"""Sequential source loading, isolated from Standard Mode state."""
from dataclasses import dataclass
from pathlib import Path

from PySide6.QtCore import QThread, Signal

from .topology import analyze_mesh
from .units import normalize_mesh_mm, source_unit_for


@dataclass(frozen=True)
class ImportRequest:
    path: str
    quantity: int
    up_axis: int
    source_unit: str = "mm"
    review_units: bool = False  # compatibility: requests metadata resolution, never opens a dialog
    unit_resolution: object = None
    replacement_id: str | None = None
    previous_geometry: object = None
    previous_unit: str | None = None
    previous_resolution: object = None
    replacement_revision: int | None = None

class ImportWorker(QThread):
    loaded = Signal(object, object)
    failed = Signal(str, str)
    progress = Signal(str)

    def __init__(self, requests, dependencies, parent=None, *, repair=True, cache=None):
        super().__init__(parent)
        self.requests = tuple(requests)
        self.dependencies = dependencies
        self.repair = bool(repair)
        self.cache = cache

    def _auto_request(self,path,request,load_mesh,stat,cache):
        from dataclasses import replace

        from .unit_detector import (
            detect_unit,
            import_evidence,
            physical_dimensions_mm,
            resolve_import_unit,
        )
        from .units import SOURCE_UNITS, rescale_normalized_mesh
        detection=detect_unit(path,self.isInterruptionRequested)
        prefix=(str(path),stat.st_mtime_ns,stat.st_size,request.up_axis)
        def lookup(unit):
            key=(*prefix,unit,self.repair)
            g=cache.get(key)
            if g is None and self.cache is not None:g=self.cache.get(key)
            return g
        candidates=('STEP',) if detection.already_normalized else tuple(dict.fromkeys((detection.source_unit,*SOURCE_UNITS)))
        previous=None;previous_unit=None;raw=None
        for unit in candidates:
            if unit is not None:
                previous=lookup(unit)
                if previous is not None:previous_unit=unit;break
        if previous is None:
            if detection.already_normalized:raw=load_mesh(str(path),step_target_unit='MM')
            elif path.suffix.lower()=='.obj':raw=load_mesh(str(path),preserve_indexed_obj=True)
            else:raw=load_mesh(str(path))
            dims=physical_dimensions_mm(raw.vertices,'mm')
        else:
            dims=physical_dimensions_mm(previous.trimesh_mesh.vertices,'mm')/(1. if previous_unit=='STEP' else SOURCE_UNITS[previous_unit])
        if self.isInterruptionRequested():raise InterruptedError()
        resolution=resolve_import_unit(import_evidence(detection,dims),request.source_unit)
        unit=resolution.unit;key=(*prefix,unit,self.repair)
        ready=lookup(unit)
        if ready is not None:cache[key]=ready
        elif raw is None:
            # A cached, normalized variant supplies the geometry. Undo only
            # its old source scale; the normal branch will normalize once.
            raw=rescale_normalized_mesh(previous.trimesh_mesh,previous_unit,'mm')
        after=path.stat()
        if (after.st_mtime_ns,after.st_size)!=(stat.st_mtime_ns,stat.st_size):raise ValueError('Source changed while importing; reopen the file')
        return replace(request,source_unit=unit,unit_resolution=resolution),unit,key,raw

    def _replacement_request(self,request):
        from dataclasses import replace

        from .unit_detector import existing_unit_evidence, resolve_import_unit
        from .units import rescale_normalized_mesh
        old=request.previous_geometry
        evidence=existing_unit_evidence(request.previous_resolution,request.previous_unit,old.trimesh_mesh.vertices)
        resolution=resolve_import_unit(evidence,request.source_unit)
        if self.isInterruptionRequested():raise InterruptedError()
        mesh=rescale_normalized_mesh(old.trimesh_mesh,request.previous_unit,resolution.unit)
        return replace(request,source_unit=resolution.unit,unit_resolution=resolution),mesh

    def run(self):
        try:
            _, load_mesh, preprocess, _ = self.dependencies()
        except Exception as exc:
            self.failed.emit('Mesh libraries', str(exc))
            return
        cache = {}  # strong references for this batch
        for request in self.requests:
            if self.isInterruptionRequested():
                break
            try:
                replacing=getattr(request,'previous_geometry',None) is not None
                path = Path(request.path).resolve(strict=not replacing)
                if path.suffix.lower() not in {'.stl','.obj','.step','.stp'}:
                    raise ValueError('Unsupported mesh format')
                raw=None
                if replacing:
                    from dataclasses import replace

                    from .unit_detector import (
                        existing_unit_evidence,
                        resolve_import_unit,
                    )
                    old=request.previous_geometry
                    evidence=existing_unit_evidence(request.previous_resolution,request.previous_unit,old.trimesh_mesh.vertices)
                    resolution=resolve_import_unit(evidence,request.source_unit)
                    unit=resolution.unit
                    key=('replacement',id(old),request.previous_unit,unit,self.repair)
                    if key in cache:
                        request=replace(request,source_unit=unit,unit_resolution=resolution)
                    else:request,raw=self._replacement_request(request)
                else:
                    stat = path.stat()
                    if getattr(request,'review_units',False) or request.source_unit=='AUTO':
                        request,unit,key,raw=self._auto_request(path,request,load_mesh,stat,cache)
                    else:
                        unit=source_unit_for(path,request.source_unit)
                        key = (str(path), stat.st_mtime_ns, stat.st_size, request.up_axis, unit, self.repair)
                self.progress.emit(f'Loading {path.name}…')
                if key not in cache and self.cache is not None:
                    previous = self.cache.get(key)
                    if previous is not None: cache[key] = previous
                if key not in cache:
                    if raw is not None:
                        mesh=raw
                    elif unit=='STEP':
                        mesh = load_mesh(str(path), step_target_unit='MM')
                    elif path.suffix.lower()=='.obj':
                        mesh = load_mesh(str(path), preserve_indexed_obj=True)
                    else:
                        mesh = load_mesh(str(path))
                    if not replacing:
                        mesh = normalize_mesh_mm(mesh,unit,copy=False) if (getattr(request,"review_units",False) or getattr(request,"unit_resolution",None) is not None) else normalize_mesh_mm(mesh,unit)
                    self.progress.emit(f'Analyzing topology: {path.name}…')
                    topology = analyze_mesh(mesh, repair=self.repair, cancelled=self.isInterruptionRequested)
                    if self.isInterruptionRequested(): break
                    geometry = preprocess(mesh, str(path), up_axis=request.up_axis)
                    geometry.topology_report = topology
                    # Source triangles remain the authoritative paint/contact
                    # surface. The reconstructed mesh is a separate display
                    # representation with per-face source provenance.
                    if self.repair and topology.components:
                        working, provenance = topology.working_mesh()
                        provenance.setflags(write=False)
                        geometry.factory_working_mesh = working
                        geometry.factory_working_source_ids = provenance
                        if getattr(geometry,'pyvista_mesh',None) is not None:
                            import trimesh

                            from app.mesh.preprocessor import _to_pyvista
                            original = trimesh.Trimesh(vertices=working.vertices,faces=working.faces[provenance>=0],process=False)
                            geometry.factory_display_mesh = _to_pyvista(original)
                            if (provenance<0).any():
                                caps=trimesh.Trimesh(vertices=working.vertices,faces=working.faces[provenance<0],process=False)
                                caps.remove_unreferenced_vertices()
                                geometry.factory_inferred_mesh = _to_pyvista(caps)
                    if self.isInterruptionRequested(): break
                    cache[key] = geometry
                    if self.cache is not None and not replacing: self.cache[key] = geometry
                if not self.isInterruptionRequested():
                    self.loaded.emit(request, cache[key])
            except InterruptedError:
                break
            except Exception as exc:
                if getattr(request,'replacement_id',None) is not None:
                    import logging
                    logging.getLogger(__name__).exception('Factory source-scale preprocessing failed: %s',request.path)
                self.failed.emit(request.path, f'{type(exc).__name__}: {exc}')
