"""Sequential source loading, isolated from Standard Mode state."""
from dataclasses import dataclass
from pathlib import Path
from PySide6.QtCore import QThread, Signal

@dataclass(frozen=True)
class ImportRequest:
    path: str
    quantity: int
    up_axis: int

class ImportWorker(QThread):
    loaded = Signal(object, object)
    failed = Signal(str, str)
    progress = Signal(str)

    def __init__(self, requests, dependencies, parent=None):
        super().__init__(parent)
        self.requests = tuple(requests)
        self.dependencies = dependencies

    def run(self):
        try:
            _, load_mesh, preprocess, _ = self.dependencies()
        except Exception as exc:
            self.failed.emit('Mesh libraries', str(exc))
            return
        cache = {}
        for request in self.requests:
            if self.isInterruptionRequested():
                break
            try:
                path = Path(request.path).resolve(strict=True)
                if path.suffix.lower() not in {'.stl','.obj','.step','.stp'}:
                    raise ValueError('Unsupported mesh format')
                stat = path.stat()
                key = (str(path), stat.st_mtime_ns, stat.st_size, request.up_axis)
                self.progress.emit(f'Loading {path.name}…')
                if key not in cache:
                    mesh = load_mesh(str(path))
                    cache[key] = preprocess(mesh, str(path), up_axis=request.up_axis)
                if not self.isInterruptionRequested():
                    self.loaded.emit(request, cache[key])
            except Exception as exc:
                self.failed.emit(request.path, f'{type(exc).__name__}: {exc}')
