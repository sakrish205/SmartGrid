"""Deterministic Factory layout. Pure numeric; no Qt or renderer dependencies."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class LayoutConfig:
    columns: int = 0  # 0 = auto
    gap_x: float | None = None  # None = relative preview gap
    gap_y: float | None = None
    aspect: float = 1.0
    balance: float = 0.8
    confirmed_mm: bool = False
    floor_x: float | None = None
    floor_y: float | None = None
    edge: float = 0.
    manual: bool = False
    manual_grid: tuple | None = None


@dataclass(frozen=True)
class GridPlan:
    centres: np.ndarray
    columns: int
    rows: int
    extent: tuple
    gaps: tuple
    order: tuple
    score: float


def validate_floor(config):
    fixed=config.floor_x is not None or config.floor_y is not None
    if fixed:
        if (config.floor_x is None or config.floor_y is None or
            not np.isfinite([config.floor_x,config.floor_y,config.edge]).all() or
            min(config.floor_x,config.floor_y)<=0 or config.edge<0 or
            2*config.edge>=min(config.floor_x,config.floor_y)):
            raise ValueError("Invalid fixed floor dimensions or edge clearance")
    return fixed


def grid_plan(sizes, config=LayoutConfig()):
    """Try stable import/area/longest-side orders and column counts.

    Bounds are conservative XY footprints of complete workpiece/fixture groups.
    No geometry rotation; returned centres indexed in original instance order.
    """
    sizes = np.asarray(sizes, dtype=float)
    if sizes.ndim != 2 or sizes.shape[1] != 2 or not len(sizes):
        raise ValueError('Expected nonempty Nx2 footprints')
    if not np.isfinite(sizes).all() or np.any(sizes < 0):
        raise ValueError('Invalid footprint dimensions')
    n = len(sizes)
    if type(config.columns) is not int or not 0 <= config.columns <= n:
        raise ValueError('Invalid column count')
    if not np.isfinite([config.aspect, config.balance]).all() or config.aspect <= 0 or config.balance < 0:
        raise ValueError('Invalid aspect or balance weight')
    span = max(float(sizes.max()), 1e-6)
    sizes = np.maximum(sizes, span * 1e-12)
    gx = span * .15 if config.gap_x is None else float(config.gap_x)
    gy = span * .15 if config.gap_y is None else float(config.gap_y)
    if not np.isfinite([gx, gy]).all() or min(gx, gy) < 0:
        raise ValueError('Clearances must be finite and nonnegative')
    # Positive relative gap for preview; explicit zero is accepted for geometry only.
    orders = [np.arange(n)]
    if config.columns == 0:
        orders += [np.argsort(-np.prod(sizes/span, axis=1), kind='stable'),
                   np.argsort(-sizes.max(axis=1), kind='stable')]
    # Bounded work for very large batches; normal batches search all counts.
    if config.columns:
        counts = [config.columns]
    elif n <= 256:
        counts = range(1, n+1)
    else:
        counts = sorted({1, n, *np.linspace(1, n, 128, dtype=int),
                         *range(max(1, int(np.sqrt(n))-16), min(n, int(np.sqrt(n))+16)+1)})
    fixed = validate_floor(config)
    if config.columns == 0 and n >= 3 and not fixed:
        counts = [c for c in counts if 2 <= c < n]
    area_ref = max(float(np.prod(sizes/span, axis=1).sum()), 1e-15)
    best = None
    ix = np.arange(n)
    for priority, order in enumerate(orders):
        data = sizes[order]
        for c in counts:
            c = int(c); r = (n+c-1)//c
            col, row = ix % c, ix // c
            widths = np.zeros(c); depths = np.zeros(r)
            np.maximum.at(widths, col, data[:,0]); np.maximum.at(depths, row, data[:,1])
            extent = np.array([widths.sum()+(c-1)*gx, depths.sum()+(r-1)*gy])
            if not np.isfinite(extent).all() or np.any(extent<=0):
                raise ValueError("Layout exceeds numeric range")
            if fixed and np.any(extent+2*config.edge > np.array([config.floor_x,config.floor_y])+1e-7): continue
            score = float(np.prod(extent/span)/area_ref + config.balance*abs(np.log(extent[0])-np.log(extent[1])-np.log(config.floor_x/config.floor_y if fixed else config.aspect)))
            if not np.isfinite(score): raise ValueError("Layout score exceeds numeric range")
            key = (score, priority, c)
            if best is None or key < best[0]:
                xs = np.r_[0., np.cumsum(widths[:-1]+gx)]
                ys = np.r_[0., np.cumsum(depths[:-1]+gy)]
                centres = np.empty((n,2))
                centres[order] = np.column_stack((xs[col]+widths[col]/2, ys[row]+depths[row]/2))-extent/2
                best = (key, GridPlan(centres,c,r,tuple(extent),(gx,gy),tuple(int(i) for i in order),score))
    if best is None: raise ValueError("No arrangement fits the fixed floor with the configured spacing")
    return best[1]


def group_bounds(model):
    from .workspace import world_bounds
    mesh = getattr(model.geometry, 'trimesh_mesh', None)
    if mesh is None:
        lo, hi = world_bounds(model)
    else:
        # Exact mesh bounds, cached by immutable source and orientation only.
        rotation = model.transform[:3,:3]
        cached = getattr(model, '_layout_bounds_cache', None)
        if cached is None or cached[0] is not mesh or not np.array_equal(cached[1], rotation):
            vertices = np.asarray(mesh.vertices, dtype=float) @ rotation.T
            cached = (mesh, rotation.copy(), vertices.min(axis=0), vertices.max(axis=0))
            model._layout_bounds_cache = cached
        lo = cached[2] + model.transform[:3,3]
        hi = cached[3] + model.transform[:3,3]
    fixture = getattr(model, 'fixture', None)
    if fixture is not None:
        for part in fixture.parts:
            vertices = part.vertices + fixture.translation(model.transform)
            lo = np.minimum(lo, vertices.min(axis=0))
            hi = np.maximum(hi, vertices.max(axis=0))
    if not np.isfinite([lo, hi]).all() or np.any(hi < lo):
        raise ValueError('Invalid group bounds')
    return lo, hi


def propose_transforms(models, config):
    validate_floor(config)
    models = tuple(models)
    if not models:
        return {}, None
    bounds = [group_bounds(m) for m in models]
    sizes = [(hi-lo)[:2] for lo,hi in bounds]
    # If visible model count falls below manually configured columns, retain
    # configuration and temporarily use the available column count.
    from dataclasses import replace
    plan = grid_plan(sizes, replace(config, columns=min(config.columns,len(models))))
    transforms = {}
    for model,(lo,hi),centre in zip(models,bounds,plan.centres):
        t = model.transform.copy()
        t[:2,3] += centre-(lo[:2]+hi[:2])/2
        transforms[model.model_id] = t
    return transforms,plan


def clearance_violations(bounds, gaps=(0.,0.), tol=1e-7):
    """Conservative projected AABB check, including hidden physical groups.

    One axis must meet its specified clearance. Zero gap permits touching,
    not positive-area overlap. Sweep on X, prune pairs outside X gap.
    """
    gx,gy = gaps
    ordered = sorted(bounds, key=lambda item: (item[1][0],item[0]))
    active = []
    bad = []
    for mid,lo,hi in ordered:
        active = [(i,l,h) for i,l,h in active if h[0]+gx > lo[0]+tol]
        for i,l,h in active:
            sx = max(lo[0]-h[0], l[0]-hi[0]); sy = max(lo[1]-h[1], l[1]-hi[1])
            if sx < gx-tol and sy < gy-tol:
                bad.append((i,mid))
        active.append((mid,lo,hi))
    return bad
