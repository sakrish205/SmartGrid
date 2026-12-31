"""Structured Factory topology results; original paint/contact triangles stay intact."""
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True, eq=False)
class ComponentTopology:
    number: int
    vertices: np.ndarray = field(repr=False)
    faces: np.ndarray = field(repr=False)
    source_faces: int
    boundary_edges: int
    nonmanifold_edges: int
    nonmanifold_vertices: int
    winding_consistent: bool
    signed_volume_mm3: float | None
    caps: int = 0
    capped_loops: int = 0
    boundary_diameter_mm: float = 0.
    surface_area_mm2: float = 0.
    isolated_fragment: bool = False
    notes: tuple[str, ...] = ()
    source_face_ids: np.ndarray | None = field(default=None,repr=False)

    @property
    def closed(self):
        return (self.boundary_edges == 0 and self.nonmanifold_edges == 0
                and self.nonmanifold_vertices == 0 and self.winding_consistent
                and self.signed_volume_mm3 is not None and self.signed_volume_mm3 > 0.)

    @property
    def verified_solid(self):
        # An inferred cap is not proof of the original source solid.
        return self.closed and not self.caps

    def summary(self):
        state = ('closed candidate with inferred caps' if self.closed and self.caps
                 else 'closed, oriented component' if self.verified_solid else 'open/ambiguous component')
        volume = ('not established' if self.signed_volume_mm3 is None
                  else f'{self.signed_volume_mm3:.6g} mm³')
        detail = (f'Component {self.number}: {state}; {self.source_faces:,} source faces; '
                  f'{self.boundary_edges:,} remaining boundary edges; {self.nonmanifold_edges:,} non-manifold edges; '
                  f'{self.nonmanifold_vertices:,} non-manifold/shared vertices; '
                  f'winding {"consistent" if self.winding_consistent else "inconsistent"}; '
                  f'signed volume {volume}; {self.capped_loops} inferred loop cap(s)')
        if self.boundary_edges:
            detail += f'; largest boundary cluster diameter {self.boundary_diameter_mm:.4g} mm'
        if self.isolated_fragment: detail += '; small detached surface fragment (retained in surface checks)'
        if self.notes: detail += '. ' + '; '.join(self.notes)
        return detail


@dataclass(frozen=True, eq=False)
class TopologyReport:
    repair_enabled: bool
    source_faces: int
    source_vertices: int
    merged_vertices: int
    duplicate_faces: int
    degenerate_faces: int
    winding_repairs: int
    components: tuple[ComponentTopology, ...]
    source_watertight: bool
    source_winding_consistent: bool
    notes: tuple[str, ...] = ()
    seam_splits: int = 0
    sheet_edges_separated: int = 0
    vertex_fans_split: int = 0
    near_seam_pairs: int = 0
    near_seam_max_gap_mm: float = 0.

    @property
    def solid_components(self):
        return tuple(c for c in self.components if c.verified_solid)

    @property
    def unresolved_components(self):
        return tuple(c for c in self.components if not c.verified_solid)

    @property
    def status(self):
        if not self.components: return 'NO_SOLID'
        if self.unresolved_components:
            return 'PARTIAL' if self.solid_components else 'OPEN/AMBIGUOUS'
        return 'REPAIRED' if (self.merged_vertices or self.duplicate_faces or self.degenerate_faces or self.winding_repairs or self.seam_splits or self.sheet_edges_separated or self.vertex_fans_split) else 'CLOSED'

    @property
    def representation(self):
        # Geometry alone cannot establish a designer's intended solid/shell.
        if not self.components: return 'EMPTY'
        if not self.unresolved_components: return 'CLOSED_SOLID_CANDIDATE'
        if self.solid_components: return 'MIXED_OR_PARTIAL'
        if all(c.nonmanifold_edges==0 and c.nonmanifold_vertices==0 and c.winding_consistent
               and (c.boundary_edges>0 or c.caps>0) for c in self.components):
            return 'OPEN_SURFACE_CANDIDATE'
        return 'AMBIGUOUS'

    def working_mesh(self, include_inferred=True):
        """Return reconstructed display mesh and source triangle provenance.

        A negative source ID denotes inferred display-only closure geometry.
        No change is made to the source mesh used for contact/painting.
        """
        import trimesh
        vertices=[]; faces=[]; provenance=[]; offset=0
        for c in self.components:
            ids=c.source_face_ids
            if ids is None: raise ValueError('Missing working-mesh provenance')
            keep=np.ones(len(c.faces),dtype=bool) if include_inferred else ids>=0
            vertices.append(c.vertices); faces.append(c.faces[keep]+offset); provenance.append(ids[keep])
            offset+=len(c.vertices)
        if not faces: raise ValueError('No working surface available')
        mesh=trimesh.Trimesh(vertices=np.vstack(vertices),faces=np.vstack(faces),process=False)
        return mesh,np.concatenate(provenance)

    def summary(self):
        return (f'Topology: {self.status} · {len(self.solid_components)}/{len(self.components)} '
                f'closed oriented components · {sum(c.boundary_edges for c in self.components):,} remaining boundary edges')

    def details(self):
        return '\n'.join([
            self.summary(),
            f'Source: {self.source_faces:,} triangles, {self.source_vertices:,} vertices; '
            f'watertight={self.source_watertight}, consistent winding={self.source_winding_consistent}.',
            f'Containment copy: automatic repair {"on" if self.repair_enabled else "off"}; '
            f'{self.merged_vertices:,} exact coincident vertices merged, {self.duplicate_faces:,} duplicate faces removed, '
            f'{self.degenerate_faces:,} exact zero-area faces removed, {self.winding_repairs:,} component winding repairs.',
            f'Representation: {self.representation}; {self.seam_splits} exact seam triangle split(s); '
            f'{self.sheet_edges_separated} overloaded edge(s) separated; {self.vertex_fans_split} vertex fan index split(s).',
            f'Near-seam candidates: {self.near_seam_pairs}; maximum candidate gap {self.near_seam_max_gap_mm:.6g} mm. Near seams are diagnostic only, never automatically welded.',
            *[c.summary() for c in self.components], *self.notes,
            'Original source triangles remain active for mounting, painting and surface-interference checks. '
            'Only exact-coordinate repairs enter definitive component containment tests. '
            'Inferred caps are diagnostic only. No global self-intersection or mechanical certification is implied.'
        ])



FINDING_ACTIONS = {
    'TOP-001': 'Inspect the component boundaries or import a verified closed model if solid containment is required.',
    'MNT-001': 'Unlock; choose a different contact region, angle, height or pad dimensions, then validate again.',
    'MNT-002': 'Unlock; change the support location, stand type or orientation to remove interference.',
    'MNT-003': 'Unlock; correct the support assembly or choose a different side, angle, height or stand.',
    'CLR-001': 'Unlock and increase mounting height or adjust orientation to clear the floor.',
    'CLR-002': 'Unlock and increase workpiece spacing or adjust fixture geometry.',
    'GEO-001': 'Correct the reported geometry or configuration and run validation again.',
    'GEO-002': 'Review the underlying geometry/query failure; revalidate after correcting the cause.',
}


def finding_code(finding):
    """Display code for legacy findings; eligibility never uses this fallback."""
    if getattr(finding,'code',None) in FINDING_ACTIONS: return finding.code
    text=finding.message.lower()
    if 'containment cannot be certified' in text or 'topology' in text: return 'TOP-001'
    if 'containment query' in text or 'query failed' in text or 'query unavailable' in text: return 'GEO-002'
    if 'footprint' in text or 'adaptive pad' in text or 'designated contact' in text: return 'MNT-001'
    if 'floor' in text: return 'CLR-001'
    if 'clearance' in text or 'envelope' in text: return 'CLR-002'
    if 'solid' in text or 'interference' in text or 'unintended' in text or 'inside workpiece' in text: return 'MNT-002'
    return 'GEO-001'


def finding_details(finding):
    code=finding_code(finding); action=FINDING_ACTIONS[code]
    impact=('Detected violation: this configuration cannot be accepted.' if finding.status.value=='INVALID'
            else 'Incomplete geometric proof: this finding must not be interpreted as a pass.')
    return f'{finding.status.value} [{code}] {finding.message}\n  Impact: {impact}\n  Action: {action}'


@dataclass(frozen=True)
class ReviewGroup:
    name: str
    model_id: str
    result: str
    findings: tuple
    topology: TopologyReport | None = field(default=None,repr=False)
    intent: str = 'AUTO'


def review_groups(models,report):
    """Stable per-workpiece groups, including hidden/removed-model findings."""
    models=tuple(models); by_model={m.model_id:m for m in models}; groups=[]
    unassigned=tuple(f for f in report.findings if f.model_id not in by_model)
    def status(findings):
        if any(f.status.value=='INVALID' for f in findings): return 'INVALID'
        if any(f.status.value=='UNCERTAIN' for f in findings): return 'UNCERTAIN'
        return 'Not checked' if report.status.value=='NOT_CHECKED' else 'No local findings'
    if unassigned: groups.append(ReviewGroup('Layout / general','',status(unassigned),unassigned))
    for m in models:
        fs=tuple(f for f in report.findings if f.model_id==m.model_id)
        groups.append(ReviewGroup(m.name,m.model_id,status(fs),fs,getattr(m.geometry,'topology_report',None),getattr(m,'surface_intent','AUTO')))
    return tuple(groups)
