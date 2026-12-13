"""Local recent-model metadata; no mesh imports or file reads."""
import os

LIMIT = 10
PIN_LIMIT = 5
EXTENSIONS = ('.stl', '.obj', '.step', '.stp')


def clean_paths(values):
    if isinstance(values, str):
        values = [values]
    if not isinstance(values, (list, tuple)):
        return []
    result, seen = [], set()
    for value in values:
        if not isinstance(value, str) or not value.strip() or '\0' in value:
            continue
        if not os.path.isabs(value) or not value.lower().endswith(EXTENSIONS):
            continue
        path = os.path.normpath(value)
        key = os.path.normcase(path)
        if key not in seen:
            result.append(path)
            seen.add(key)
    return result


def ordered_paths(recent, pinned):
    return clean_paths(clean_paths(pinned)[:PIN_LIMIT] + clean_paths(recent))[:LIMIT]


def remember(recent, pinned, path):
    # Preserve pinned entries while keeping newest unpinned entries first.
    return ordered_paths([os.path.abspath(os.fspath(path))] + clean_paths(recent), pinned)


def toggle_pin(pinned, path):
    pins = clean_paths(pinned)[:PIN_LIMIT]
    key = os.path.normcase(os.path.normpath(path))
    if any(os.path.normcase(p) == key for p in pins):
        return [p for p in pins if os.path.normcase(p) != key]
    return clean_paths(pins + [path])[:PIN_LIMIT]


def path_status(path):
    """Check metadata only. Unknown access must not be treated as deletion."""
    import stat
    try:
        return 'available' if stat.S_ISREG(os.stat(path).st_mode) else 'missing'
    except (FileNotFoundError, NotADirectoryError):
        return 'missing'
    except (OSError, ValueError):
        return 'unavailable'
