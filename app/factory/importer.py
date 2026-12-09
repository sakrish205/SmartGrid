"""Sequential source loading, isolated from Standard Mode state."""
from dataclasses import dataclass
from pathlib import Path
from PySide6.QtCore import QThread, Signal
from .units import source_unit_for, normalize_mesh_mm
from .topology import analyze_mesh

@dataclass(frozen=True)
class ImportRequest:
    path: str
    quantity: int
    up_axis: int
    source_unit: str = "mm"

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
                path = Path(request.path).resolve(strict=True)
                if path.suffix.lower() not in {'.stl','.obj','.step','.stp'}:
                    raise ValueError('Unsupported mesh format')
                stat = path.stat()
                unit=source_unit_for(path,request.source_unit)
                key = (str(path), stat.st_mtime_ns, stat.st_size, request.up_axis, unit, self.repair)
                self.progress.emit(f'Loading {path.name}…')
                if key not in cache and self.cache is not None:
                    previous = self.cache.get(key)
                    if previous is not None: cache[key] = previous
                if key not in cache:
                    if unit=='STEP':
                        mesh = load_mesh(str(path), step_target_unit='MM')
                    elif path.suffix.lower()=='.obj':
                        mesh = load_mesh(str(path), preserve_indexed_obj=True)
                    else:
                        mesh = load_mesh(str(path))
                    mesh = normalize_mesh_mm(mesh,unit)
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
                            from app.mesh.preprocessor import _to_pyvista
                            import trimesh
                            original = trimesh.Trimesh(vertices=working.vertices,faces=working.faces[provenance>=0],process=False)
                            geometry.factory_display_mesh = _to_pyvista(original)
                            if (provenance<0).any():
                                caps=trimesh.Trimesh(vertices=working.vertices,faces=working.faces[provenance<0],process=False)
                                caps.remove_unreferenced_vertices()
                                geometry.factory_inferred_mesh = _to_pyvista(caps)
                    if self.isInterruptionRequested(): break
                    cache[key] = geometry
                    if self.cache is not None: self.cache[key] = geometry
                if not self.isInterruptionRequested():
                    self.loaded.emit(request, cache[key])
            except InterruptedError:
                break
            except Exception as exc:
                self.failed.emit(request.path, f'{type(exc).__name__}: {exc}')
