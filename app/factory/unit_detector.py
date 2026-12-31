"""Conservative source unit evidence. Geometry alone never establishes a unit.

STEP source evidence is advisory; the existing OCC kernel is the conversion
 authority. Only explicitly assigned, supported length units are reported.
"""
import re
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .units import SOURCE_UNITS


@dataclass(frozen=True)
class UnitDetection:
    source_unit: str | None
    status: str
    evidence: str
    scale_to_mm: float | None
    already_normalized: bool = False


ALIASES={
    'um':'um','µm':'um','μm':'um','micron':'um','microns':'um','micrometre':'um','micrometres':'um','micrometer':'um','micrometers':'um',
    'mm':'mm','millimetre':'mm','millimetres':'mm','millimeter':'mm','millimeters':'mm',
    'cm':'cm','centimetre':'cm','centimetres':'cm','centimeter':'cm','centimeters':'cm',
    'm':'m','metre':'m','metres':'m','meter':'m','meters':'m',
    'in':'in','inch':'in','inches':'in','ft':'ft','foot':'ft','feet':'ft',
}
# Require an explicit metadata key; never interpret arbitrary filenames/comments.
_DECL=re.compile(r'(?<![\w])(?:source[ _-]+units?|length[ _-]+units?|scale[ _-]+units?|units?)\s*[:=]\s*([a-zµμ]+)(?![\w])',re.IGNORECASE)
_STEP_ENTITY=re.compile(rb'^\s*#(\d+)\s*=\s*(.*?)\s*$',re.DOTALL)
_STEP_TOKEN=re.compile(rb"'|/\*|\*/|;")
_SI=re.compile(rb'SI_UNIT\s*\(\s*(\$|\.[A-Z]+\.)\s*,\s*\.METRE\.\s*\)')
_CONVERSION=re.compile(rb"CONVERSION_BASED_UNIT\s*\(\s*'([^']+)'\s*,\s*#(\d+)\s*\)")
_MEASURE=re.compile(rb'(?:LENGTH_)?MEASURE_WITH_UNIT\s*\(\s*LENGTH_MEASURE\s*\(\s*([-+0-9.E]+)\s*\)\s*,\s*#(\d+)\s*\)')
_CONTEXT=re.compile(rb'GLOBAL_UNIT_ASSIGNED_CONTEXT\s*\(\s*\(([^()]*)\)\s*\)')
_SI_PREFIX={b'$':'m',b'.MILLI.':'mm',b'.CENTI.':'cm',b'.MICRO.':'um'}


def _result(unit,status,evidence,step=False):
    return UnitDetection(unit,status,evidence,SOURCE_UNITS.get(unit),step)


def _declared(texts, evidence):
    found=set();unsupported=False
    for text in texts:
        for raw in _DECL.findall(text):
            unit=ALIASES.get(raw.casefold())
            if unit is None: unsupported=True
            else: found.add(unit)
    if len(found)>1 or (found and unsupported): return _result(None,'AMBIGUOUS',evidence+': conflicting declarations')
    if unsupported: return _result(None,'UNKNOWN',evidence+': unsupported declaration')
    if found:return _result(next(iter(found)),'DETECTED',evidence+': explicit length-unit declaration')
    return _result(None,'UNKNOWN','No explicit length unit metadata found')


def _text_metadata(path,format,cancelled):
    # Streaming lines, with a strict per-line cap. Only comments / solid names
    # are inspected. Geometry is not parsed or loaded a second time.
    def texts():
        with open(path,'rb') as f:
            while True:
                if cancelled(): raise InterruptedError('Unit scan cancelled')
                line=f.readline(65536)
                if not line:break
                complete=line.endswith(b'\n') or len(line)<65536
                if complete:
                    stripped=line.lstrip(); low=stripped.lower()
                    if stripped.startswith(b'#') or (format=='stl' and low.startswith(b'solid ')):
                        yield stripped.decode('utf-8',errors='replace')
                else:
                    # Ignore long records rather than treating a fragment as a declaration.
                    while line and not line.endswith(b'\n'):
                        if cancelled():raise InterruptedError('Unit scan cancelled')
                        line=f.readline(65536)
    return _declared(texts(),format.upper()+' metadata')


def _step_statements(path,cancelled):
    """Stream STEP statements, respecting strings/comments; cap statement memory."""
    quoted=False; comment=False; pieces=[]; size=0; skipped=False; carry=b''
    with open(path,'rb') as f:
        while True:
            if cancelled():raise InterruptedError('Unit scan cancelled')
            raw=f.read(1024*1024)
            data=carry+raw
            if not data:break
            # Keep a trailing slash/asterisk so comment delimiters can span chunks.
            carry=data[-1:] if raw and data[-1:] in (b'/',b'*') else b''
            if carry:data=data[:-1]
            start=0
            for token in _STEP_TOKEN.finditer(data):
                value=token.group()
                if comment:
                    if value==b'*/':comment=False
                    continue
                if value==b"'":quoted=not quoted;continue
                if quoted:continue
                if value==b'/*':comment=True;continue
                if value!=b';':continue
                part=data[start:token.start()];start=token.end()
                if not skipped and size+len(part)<=262144:
                    yield b''.join(pieces+[part])
                elif skipped or size+len(part)>262144:
                    # A skipped entity could contain context evidence.
                    yield None
                pieces=[];size=0;skipped=False
            tail=data[start:]
            if not skipped:
                size+=len(tail)
                if size>262144:pieces=[];skipped=True
                else:pieces.append(tail)
            if not raw:break


def _step_metadata(path,cancelled):
    units={};measures={};contexts=[];other=set();overflow=False;incomplete=False
    for statement in _step_statements(path,cancelled):
        if statement is None:incomplete=True;continue
        # Comments are legal between tokens; remove them only after splitting.
        statement=re.sub(rb'/\*.*?\*/',b' ',statement,flags=re.DOTALL)
        match=_STEP_ENTITY.fullmatch(statement)
        if match is None:continue
        key=int(match[1]);entity=match[2].upper()
        # Mask string literals before classifying entity types. Quoted product
        # names may contain arbitrary strings that look like STEP keywords.
        code=re.sub(rb"'(?:[^']|'')*'",lambda m:b' '*len(m[0]),entity)
        if b'GLOBAL_UNIT_ASSIGNED_CONTEXT' in code:
            refs=_CONTEXT.search(code)
            if refs is None:contexts.append(())
            else:contexts.append(tuple(map(int,re.findall(rb'#(\d+)',refs[1]))))
        if re.search(rb'(?<![A-Z_])LENGTH_UNIT\s*\(',code):
            si=_SI.search(code);prefix=re.search(rb'CONVERSION_BASED_UNIT\s*\(',code);conv=_CONVERSION.match(entity,prefix.start()) if prefix else None
            if si:units[key]=('si',_SI_PREFIX.get(si[1]))
            elif conv:units[key]=('conversion',ALIASES.get(conv[1].decode('ascii',errors='replace').casefold()),int(conv[2]))
            else:units[key]=('unknown',)
        elif re.search(rb'(?<![A-Z_])(?:PLANE_ANGLE_UNIT|SOLID_ANGLE_UNIT)\s*\(',code):other.add(key)
        measure=_MEASURE.search(code)
        if measure:
            try:measures[key]=(float(measure[1]),int(measure[2]))
            except ValueError:pass
        if len(units)+len(measures)+len(contexts)+len(other)>50000:
            overflow=True;break
    if overflow or not contexts:return _result(None,'UNKNOWN','CAD kernel outputs mm; source representation units not resolved',True)
    def resolve(key,seen=frozenset()):
        if key in seen:return None
        item=units.get(key)
        if not item:return None
        if item[0]=='si':return item[1]
        if item[0]=='conversion' and item[1] in SOURCE_UNITS and item[2] in measures:
            factor,base=measures[item[2]];unit=resolve(base,seen|{key})
            if unit and np.isfinite(factor) and factor>0 and np.isclose(factor*SOURCE_UNITS[unit],SOURCE_UNITS[item[1]],rtol=1e-9,atol=0.):return item[1]
        return None
    found=set();unresolved=False
    for refs in contexts:
        length=[r for r in refs if r in units]
        if len(length)!=1 or any(r not in units and r not in other for r in refs):unresolved=True
        for key in length:
            unit=resolve(key)
            if unit is None:unresolved=True
            else:found.add(unit)
    if len(found)>1:return _result(None,'AMBIGUOUS','Multiple STEP representation length units; kernel conversion retained',True)
    if len(found)==1 and not unresolved and not incomplete:
        return _result(next(iter(found)),'DETECTED','Consistent assigned STEP length-unit contexts; CAD kernel converts to mm',True)
    return _result(None,'UNKNOWN','CAD kernel outputs mm; exact source unit unverified',True)


def detect_unit(path,cancelled=lambda:False):
    path=Path(path);suffix=path.suffix.lower()
    if suffix in ('.step','.stp'):return _step_metadata(path,cancelled)
    if suffix=='.obj':return _text_metadata(path,'obj',cancelled)
    if suffix=='.stl':
        with path.open('rb') as f:header=f.read(84)
        if len(header)==84:
            n=struct.unpack('<I',header[80:84])[0]
            if path.stat().st_size==84+50*n or (n>0 and 84+50*n<path.stat().st_size and b"\0" in header):
                return _declared((header[:80].decode('utf-8',errors='replace'),),'Binary STL header')
        # Nonstandard binary trailers: never interpret triangle bytes as text.
        if not header.lstrip().lower().startswith(b'solid') or b'\0' in header:
            return _declared((header[:80].decode('utf-8',errors='replace'),),'STL header')
        return _text_metadata(path,'stl',cancelled)
    raise ValueError('Unsupported geometry format')


def physical_dimensions_mm(vertices,unit):
    a=np.asarray(vertices)
    if a.ndim!=2 or a.shape[1]!=3 or not len(a) or not np.isfinite(a).all():raise ValueError('Invalid vertex coordinates')
    factor=1. if unit=='STEP' else SOURCE_UNITS[unit]
    dims=np.ptp(a,axis=0)*factor
    if not np.isfinite(dims).all():raise ValueError('Dimensions exceed numeric range')
    return dims


def suggested_unit(dimensions):
    """Legacy size heuristic, exposed as a suggestion only, not evidence."""
    extent=float(np.max(dimensions))
    if not np.isfinite(extent) or extent<=0:return None
    return 'mm' if extent>100 else 'cm' if extent>1 else 'm'


def import_evidence(detection,dimensions):
    if detection.status=='UNKNOWN' and not detection.already_normalized:
        unit=suggested_unit(dimensions)
        if unit:return _result(unit,'ESTIMATED','Size-only estimate; source metadata is unavailable')
    return detection


@dataclass(frozen=True)
class UnitResolution:
    detection: UnitDetection
    requested: str
    unit: str
    verified: bool

    @property
    def status(self):
        if self.unit == 'STEP': return 'CAD units → mm'
        if self.requested != 'AUTO': return 'Manual'
        if self.verified: return 'Detected'
        return 'Estimated'


def resolve_import_unit(detection, requested='AUTO'):
    """Resolve the source scale without waiting for a dialog or claiming a guess is proof."""
    if detection.already_normalized:
        if requested not in ('AUTO','STEP'): raise ValueError('STEP uses embedded CAD units')
        return UnitResolution(detection,'AUTO','STEP',True)
    if requested in SOURCE_UNITS:
        return UnitResolution(detection,requested,requested,True)
    if requested != 'AUTO': raise ValueError('Unknown source unit selection')
    unit=detection.source_unit if detection.source_unit in SOURCE_UNITS else 'mm'
    return UnitResolution(detection,'AUTO',unit,detection.status=='DETECTED')


def existing_unit_evidence(resolution, source_unit, vertices):
    """Return evidence for the *original* coordinate scale, not the normalized one."""
    if resolution is not None: return resolution.detection
    if source_unit=='STEP': return _result(None,'UNKNOWN','CAD kernel outputs mm',True)
    dims=physical_dimensions_mm(vertices,'mm')/SOURCE_UNITS[source_unit]
    return import_evidence(_result(None,'UNKNOWN','No stored source unit evidence'),dims)
