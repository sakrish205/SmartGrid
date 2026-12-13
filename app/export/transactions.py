"""Stage exports on the destination filesystem; restore companions on failure."""
from functools import wraps
from pathlib import Path
from tempfile import mkdtemp
from inspect import signature
import os
import shutil


def transactional_export(*, companions=()):
    """Preserve the basename (native program names) and suffix in staging.

    Single-file replacement is atomic. Companion files are a rollback-protected
    sequence, not an atomic multi-file filesystem transaction.
    """
    def decorate(writer):
        sig = signature(writer)
        @wraps(writer)
        def wrapped(*args, **kwargs):
            bound = sig.bind(*args, **kwargs)
            target = Path(bound.arguments['filepath']).absolute()
            targets = [target.with_suffix(ext) for ext in companions] if companions else [target]
            if any(p.is_symlink() or (p.exists() and not p.is_file()) for p in targets):
                raise ValueError('Export destination must be a regular file.')
            root = Path(mkdtemp(prefix='.smartgrid-stage-', dir=target.parent))
            retain = False
            try:
                staged = root / target.name
                bound.arguments['filepath'] = str(staged)
                result = writer(*bound.args, **bound.kwargs)
                outputs = [root / p.name for p in targets]
                for p in outputs:
                    if not p.is_file() or not p.stat().st_size:
                        raise ValueError('Export produced an empty or missing file.')
                    with p.open('rb+') as stream:
                        os.fsync(stream.fileno())
                backups = {}
                if len(targets) > 1:
                    for i, p in enumerate(targets):
                        if p.exists():
                            backup = root / f'backup-{i}'
                            shutil.copy2(p, backup)
                            backups[p] = backup
                committed = []
                try:
                    for p, out in zip(targets, outputs):
                        os.replace(out, p)
                        committed.append(p)
                except BaseException as original:
                    failures = []
                    for p in reversed(committed):
                        try:
                            if p in backups:
                                os.replace(backups[p], p)
                            else:
                                p.unlink(missing_ok=True)
                        except BaseException as exc:
                            failures.append((str(p), str(exc)))
                    if failures:
                        retain = True
                        raise RuntimeError(f'Export rollback failed; recovery files retained at {root}; {failures}') from original
                    raise
                return result
            finally:
                if not retain:
                    shutil.rmtree(root, ignore_errors=True)
        return wrapped
    return decorate
