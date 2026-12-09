"""Normalize Factory geometry once, before creating shared instance data."""
from pathlib import Path
import numpy as np

SOURCE_UNITS={'mm':1.,'cm':10.,'m':1000.,'in':25.4,'ft':304.8}


def source_unit_for(path, unit):
    step=Path(path).suffix.lower() in ('.step','.stp')
    if step and unit!='STEP': raise ValueError('STEP uses its embedded units')
    if not step and unit not in SOURCE_UNITS: raise ValueError('Select a source unit')
    return unit


def normalize_mesh_mm(mesh, unit):
    """STEP mesh arrives in mm from OCC. Never apply a second scale."""
    if unit not in (*SOURCE_UNITS,'STEP'): raise ValueError('Unknown source unit')
    result=mesh.copy()
    factor=1. if unit=='STEP' else SOURCE_UNITS[unit]
    if factor!=1.: result.apply_scale(factor)
    if not len(result.vertices) or not np.isfinite(result.vertices).all():
        raise ValueError('Invalid normalized source geometry')
    return result
