"""Geometric review, not structural, robot or physical safety certification."""
from dataclasses import dataclass
from enum import Enum

import numpy as np

from .layout import clearance_violations, group_bounds


class Status(str, Enum):
    VALID='VALID'
    INVALID='INVALID'
    UNCERTAIN='UNCERTAIN'
    NOT_CHECKED='NOT_CHECKED'


@dataclass(frozen=True)
class Finding:
    status: Status
    model_id: str
    message: str
    code: str | None = None


@dataclass(frozen=True)
class Report:
    status: Status
    findings: tuple = ()
    revision: int = -1
    reviewed_model_ids: tuple[str, ...] = ()
    input_fingerprint: str | None = None


def _polydata(vertices,faces):
    from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
    pts=vtkPoints(); pts.SetData(numpy_to_vtk(np.ascontiguousarray(vertices,dtype=float),deep=True))
    cells=vtkCellArray(); faces=np.asarray(faces,dtype=np.int64)
    cells.SetData(numpy_to_vtkIdTypeArray(np.arange(0,3*(len(faces)+1),3,dtype=np.int64),deep=True),
                  numpy_to_vtkIdTypeArray(np.ascontiguousarray(faces.ravel()),deep=True))
    poly=vtkPolyData(); poly.SetPoints(pts); poly.SetPolys(cells)
    return poly


def contacts(poly,vertices,faces):
    from vtkmodules.util.numpy_support import vtk_to_numpy
    from vtkmodules.vtkCommonMath import vtkMatrix4x4
    from vtkmodules.vtkFiltersModeling import vtkCollisionDetectionFilter
    c=vtkCollisionDetectionFilter()
    c.SetInputData(0,poly); c.SetInputData(1,_polydata(vertices,faces))
    a=vtkMatrix4x4(); b=vtkMatrix4x4(); a.Identity(); b.Identity()
    c.SetMatrix(0,a); c.SetMatrix(1,b)
    c.SetBoxTolerance(0.); c.SetCellTolerance(0.)
    c.SetCollisionModeToAllContacts(); c.Update()
    if c.GetNumberOfContacts()==0:
        return np.empty(0,dtype=int),np.empty((0,3))
    ids=vtk_to_numpy(c.GetContactCells(0)).copy()
    points=c.GetContactsOutput().GetPoints()
    return ids, vtk_to_numpy(points.GetData()).copy() if points else np.empty((0,3))


def enclosed_points(poly, points):
    from vtkmodules.util.numpy_support import vtk_to_numpy
    from vtkmodules.vtkFiltersModeling import vtkSelectEnclosedPoints
    if not vtkSelectEnclosedPoints.IsSurfaceClosed(poly):
        raise ValueError('Surface is not closed and manifold')
    query=vtkSelectEnclosedPoints()
    query.SetInputData(_polydata(points,np.empty((0,3),dtype=int)))
    query.SetSurfaceData(poly); query.SetCheckSurface(True); query.SetTolerance(1e-9); query.Update()
    mask=query.GetOutput().GetPointData().GetArray('SelectedPoints')
    if mask is None or mask.GetNumberOfTuples()!=len(points):
        raise ValueError('Containment query did not return all samples')
    return vtk_to_numpy(mask).astype(bool)


def _pad_covered(mesh, allowed, R, local_contact, part, relative_origin, tolerance):
    """Conservative coplanar footprint proof, independent of XY placement.

    Require a connected oriented planar triangle patch covering the pad's
    centre and corners, with no exposed patch edge inside the open footprint.
    A gap or hole introduces such an edge. Nonplanar/ambiguous input is not
    considered proof of contact. Intersection/containment checks remain active.
    """
    ids=np.asarray(allowed,dtype=int)
    if not len(ids): return False
    if np.any(ids<0) or np.any(ids>=len(mesh.faces)): return False
    triangles=(np.asarray(mesh.triangles)[ids]-local_contact)@R.T
    local=(triangles-(part.centre+relative_origin))@part.rotation
    # Contact is on the negative local Z face of the outward-oriented pad.
    tol=max(tolerance,1e-5)
    planar=np.max(np.abs(local[:,:,2]+part.half[2]),axis=1)<=tol
    if not np.any(planar): return False
    xy=local[planar,:,:2]; faces=np.asarray(mesh.faces)[ids[planar]]
    # Coplanar triangles must share consistent orientation and be nondegenerate.
    a,b,c=xy[:,0],xy[:,1],xy[:,2]
    def cross2(u,v): return u[...,0]*v[...,1]-u[...,1]*v[...,0]
    det=cross2(b-a,c-a)
    if np.any(det<=0): return False
    hx,hy=part.half[:2]
    for q in np.array([[0.,0.],[-hx,-hy],[-hx,hy],[hx,-hy],[hx,hy]]):
        u=cross2(q-a,c-a)/det; v=cross2(b-a,q-a)/det
        eps=tol/np.maximum(np.max(np.linalg.norm(xy-np.roll(xy,1,axis=1),axis=2),axis=1),tol)
        if not np.any((u>=-eps)&(v>=-eps)&(u+v<=1+eps)): return False
    edges={}
    for face,tri in zip(faces,xy):
        for j in range(3):
            k=(j+1)%3; key=tuple(sorted((int(face[j]),int(face[k]))))
            edges.setdefault(key,[]).append((tri[j],tri[k]))
    if any(len(e)>2 for e in edges.values()): return False
    # Clip exposed edges to the open rectangle (inset by numerical tolerance).
    h=np.array([hx,hy])-tol
    if np.any(h<=0): return False
    for entries in edges.values():
        if len(entries)!=1: continue
        a,b=entries[0]; d=b-a; lo,hi=0.,1.
        for j in range(2):
            if abs(d[j])<=1e-15:
                if abs(a[j])>h[j]: lo,hi=1.,0.; break
            else:
                x,y=sorted(((-h[j]-a[j])/d[j],(h[j]-a[j])/d[j]))
                lo=max(lo,x); hi=min(hi,y)
        if lo<=hi: return False
    return True


def topology_fixture_scope(model, topology):
    """Determine unresolved components relevant to this local fixture review.

    Tiny isolated open fragments may be scoped out of *volume* checks only
    when a closed component exists and every physical fixture AABB is disjoint
    from the transformed fragment AABB. All source triangles still participate
    in exact surface/contact tests. This is not a global watertightness claim.
    """
    unresolved=[]; scoped=[]
    fixture=model.fixture
    R=model.transform[:3,:3]
    for component in topology.unresolved_components:
        if (fixture is not None and topology.repair_enabled and topology.solid_components
                and component.isolated_fragment and not component.caps):
            vertices=(component.vertices-fixture.contact)@R.T+[0.,0.,fixture.spec.height]
            lo,hi=vertices.min(axis=0),vertices.max(axis=0)
            if all(np.any(hi<p.vertices.min(axis=0)-1e-4) or np.any(lo>p.vertices.max(axis=0)+1e-4) for p in fixture.parts):
                scoped.append(component); continue
        unresolved.append(component)
    return tuple(unresolved),tuple(scoped)


def _component_volumes(model, topology, world, body, cancelled):
    # Preserve the prior exact full-shell parity query for a clean closed source,
    # including nested shells. Mixed or repaired sources are checked per component.
    if (topology.source_watertight and topology.source_winding_consistent and
            not topology.unresolved_components and not (topology.merged_vertices or topology.duplicate_faces or topology.degenerate_faces or topology.winding_repairs or topology.seam_splits or topology.sheet_edges_separated or topology.vertex_fans_split)):
        return [(0,world.min(axis=0),world.max(axis=0),body)]
    R=model.transform[:3,:3]; contact=model.fixture.contact
    output=[]
    for c in topology.solid_components:
        if cancelled(): raise InterruptedError('Layout validation cancelled')
        vertices=(c.vertices-contact)@R.T
        output.append((c.number,vertices.min(axis=0),vertices.max(axis=0),_polydata(vertices,c.faces)))
    return output


def _contained_components(volumes,samples,tolerance):
    """Return positive component queries; avoid expensive tests outside bounds."""
    hits=[]
    for number,lo,hi,poly in volumes:
        mask=np.all((samples>=lo-tolerance)&(samples<=hi+tolerance),axis=1)
        if np.any(mask) and np.any(enclosed_points(poly,samples[mask])): hits.append(number)
    return hits


def validate_model(model, cancelled=lambda:False):
    fixture=model.fixture
    if fixture is not None and getattr(fixture,'yaw_steps',0):
        from dataclasses import replace

        from .c1_state import fingerprint
        from .manual_layout import rotated_parts, rotation_z
        def equivalent(actual,expected):
            if len(actual)!=len(expected):return False
            for a,b in zip(actual,expected):
                if a.name!=b.name or not np.array_equal(a.faces,b.faces) or fingerprint(a.contact_footprint)!=fingerprint(b.contact_footprint):return False
                for key in ('vertices','centre','rotation','half'):
                    av,bv=np.asarray(getattr(a,key)),np.asarray(getattr(b,key))
                    if av.shape!=bv.shape or not np.isfinite(av).all() or not np.allclose(av,bv,rtol=0.,atol=1e-8):return False
            return True
        if (fixture.canonical_parts is None or fixture.canonical_rotation is None or
                not 1<=fixture.yaw_steps<=7 or
                not equivalent(fixture.parts,rotated_parts(fixture.canonical_parts,fixture.yaw_steps)) or
                not np.allclose(model.transform[:3,:3],rotation_z(fixture.yaw_steps)@fixture.canonical_rotation,rtol=0.,atol=1e-8)):
            return [Finding(Status.INVALID,model.model_id,f'{model.name}: rotated fixture evidence mismatch','MNT-003')]
        T=model.transform.copy(); anchor=T[:3,:3]@fixture.contact+T[:3,3]
        T[:3,:3]=fixture.canonical_rotation; T[:3,3]=anchor-T[:3,:3]@fixture.contact
        canonical=replace(fixture,parts=fixture.canonical_parts,yaw_steps=0,canonical_parts=None,canonical_rotation=None)
        return validate_model(replace(model,transform=T,fixture=canonical),cancelled)
    findings=[]; mid=model.model_id; name=model.name
    def finding(status,message,code="GEO-001"): findings.append(Finding(status,mid,f'{name}: {message}',code))
    mesh=getattr(model.geometry,'trimesh_mesh',None)
    if mesh is None:
        finding(Status.UNCERTAIN,'No source triangles available','GEO-002'); return findings
    T=model.transform; R=T[:3,:3]; t=T[:3,3]
    world=np.asarray(mesh.vertices)@R.T+t
    if not np.isfinite(world).all() or not len(world):
        finding(Status.INVALID,'Invalid world vertices','GEO-001'); return findings
    tolerance=max(1e-6,min(1e-4,float(np.max(np.ptp(np.asarray(mesh.vertices),axis=0)))*1e-9))
    if world[:,2].min() < -tolerance: finding(Status.INVALID,'Workpiece penetrates floor','CLR-001')
    fixture=model.fixture
    if fixture is None:
        finding(Status.UNCERTAIN,'No mounting fixture assigned','MNT-003'); return findings
    contact=R@fixture.contact+t; normal=R@fixture.normal
    if abs(contact[2]-fixture.spec.height)>tolerance:
        finding(Status.INVALID,'Mounting contact height changed','MNT-001')
    from .topology import analyze_mesh
    topology=getattr(model.geometry,'topology_report',None)
    if topology is None: topology=analyze_mesh(mesh,repair=False,cancelled=cancelled)
    unresolved,scoped=topology_fixture_scope(model,topology)
    if unresolved or not topology.solid_components:
        descriptions='; '.join(f'component {c.number}: {c.boundary_edges} boundary edges, {c.nonmanifold_edges} non-manifold edges, {c.nonmanifold_vertices} non-manifold/shared vertices, {c.capped_loops} inferred caps' for c in unresolved)
        finding(Status.UNCERTAIN,'Open or inconsistently oriented mesh: containment cannot be certified for all source components. '+
                f'{len(topology.solid_components)}/{len(topology.components)} closed oriented components; '+
                (descriptions or 'no positive closed volume established')+'. Original surface checks remain active.', 'TOP-001')
    # Evaluate contacts in a contact-centred frame to eliminate large
    # world-coordinate translation and coplanar float32 cancellation.
    world=(np.asarray(mesh.vertices)-fixture.contact)@R.T
    origin=np.array([0.,0.,-contact[2]])
    contact=np.zeros(3)
    body=_polydata(world,mesh.faces)
    allowed=np.array(fixture.face_ids,dtype=int)
    pad_contacts=[]
    body_lo,body_hi=world.min(axis=0),world.max(axis=0)
    volumes=_component_volumes(model,topology,world,body,cancelled)
    from .contact_geometry import adaptive_assembly_issues
    for problem in adaptive_assembly_issues(fixture,tolerance):
        finding(Status.INVALID,problem,'MNT-003')
    analysis=None
    for part in fixture.parts:
        if cancelled(): raise InterruptedError('Layout validation cancelled')
        v=part.vertices+origin
        if part.vertices[:,2].min() < -tolerance: finding(Status.INVALID,f'{part.name} penetrates floor','CLR-001')
        lo,hi=v.min(axis=0),v.max(axis=0)
        if np.any(hi < body_lo-tolerance) or np.any(lo > body_hi+tolerance):
            if part.name=='pad': pad_contacts.append(False)
            continue
        if part.contact_footprint is not None:
            # A conformal pad is not convex. Reconstruct the exact screened
            # height field from source triangles, not from a convex hull.
            cap=part.contact_footprint
            try:
                if part.name!='pad': raise ValueError('Contact proof is only applicable to a pad')
                from .contact_geometry import ContactAnalysis
                if analysis is None: analysis=ContactAnalysis(mesh,R,fixture.contact,fixture.spec.height)
                expected_v,expected_f,proof=analysis.cap(cap.xy,cap.width,cancelled=cancelled)
                if (proof!=cap or not set(cap.face_ids).issubset(fixture.face_ids)
                        or expected_v.shape!=part.vertices.shape
                        or not np.allclose(expected_v,part.vertices,rtol=0.,atol=1e-8)
                        or not np.array_equal(expected_f,part.faces)):
                    raise ValueError('Contact geometry differs from independently reconstructed source footprint')
                hits=_contained_components(volumes,np.array([[*cap.xy,cap.bottom+origin[2]+.01]]),tolerance)
                if hits: raise ValueError('Conforming pad lies inside workpiece volume (closed component '+', '.join(map(str,hits))+')')
                pad_contacts.append(True)
            except InterruptedError: raise
            except ValueError as exc:
                pad_contacts.append(False); finding(Status.INVALID,f'Adaptive pad proof failed: {exc}','MNT-001')
            except Exception as exc:
                pad_contacts.append(False); finding(Status.UNCERTAIN,f'Adaptive pad query failed: {exc}','GEO-002')
            continue
        # Surface intersection alone misses complete containment. First check
        # workpiece vertices strictly inside the convex fixture solid.
        mask=np.all((world>=lo-tolerance)&(world<=hi+tolerance),axis=1)
        from scipy.spatial import ConvexHull
        hull=ConvexHull(v)
        inside=np.all(world[mask]@hull.equations[:,:3].T+hull.equations[:,3]<-tolerance,axis=1)
        if np.any(inside):
            finding(Status.INVALID,f'Workpiece enters solid {part.name}','MNT-002')
        # Distributed pads can be hundreds of millimetres away from the
        # anchor. VTK contact segments may be float32: translate each pad's
        # contact centre to zero before the query, without changing tolerance.
        shift=np.zeros(3)
        try:
            if part.name=='pad':
                shift=part.centre+origin-part.rotation[:,2]*part.half[2]
                pad_body=_polydata(world-shift,mesh.faces) if np.linalg.norm(shift)>1e-8 else body
                ids,points=contacts(pad_body,v-shift,part.faces)
            else:
                ids,points=contacts(body,v,part.faces)
        except Exception as exc:
            if part.name=='pad': pad_contacts.append(False)
            finding(Status.UNCERTAIN,f'{part.name} contact query failed: {exc}','GEO-002'); continue
        if len(ids):
            if part.name!='pad':
                finding(Status.INVALID,f'Unintended workpiece contact with {part.name}','MNT-002')
            elif not np.isin(ids,allowed).all() or not len(points) or np.any(np.abs((points-contact)@normal+shift@normal)>max(tolerance,1e-5)):
                finding(Status.INVALID,'Pad contacts geometry outside the designated contact plane/patch','MNT-001')
        if part.name=='pad':
            pad_contacts.append(np.dot(part.rotation[:,2],normal)>=1.-1e-8 and
                         abs(shift@normal)<=max(tolerance,1e-5) and
                         _pad_covered(mesh,allowed,R,fixture.contact,part,origin,tolerance))
        if volumes:
            # Samples strictly within fixture avoid numerical boundary ambiguity.
            interior=(v-(part.centre+origin))*.98+part.centre+origin
            samples=np.vstack((interior,part.centre+origin))
            try:
                hits=_contained_components(volumes,samples,tolerance)
                if hits:
                    suffix='' if hits==[0] else ' (closed component(s) '+', '.join(map(str,hits))+')'
                    finding(Status.INVALID,f'{part.name} lies inside workpiece volume'+suffix,'MNT-002')
            except Exception as exc:
                finding(Status.UNCERTAIN,f'{part.name} containment query unavailable: {exc}','GEO-002')
    if not pad_contacts or not all(pad_contacts):
        # Exact coplanar contact may not produce a VTK contact segment.
        finding(Status.UNCERTAIN,'Pad contact footprint not resolved on the designated plane/patch','MNT-001')
    return findings


def _validate_layout_c1_original(models, config, locked, revision=-1, cancelled=lambda:False, progress=lambda message:None):
    models=tuple(models); findings=[]
    if not models: return Report(Status.NOT_CHECKED,(),revision)
    if not config.confirmed_mm: findings.append(Finding(Status.UNCERTAIN,'','Source coordinates not confirmed as millimetres','GEO-001'))
    if not locked: findings.append(Finding(Status.UNCERTAIN,'','Preview arrangement is not locked; hidden objects may move','GEO-001'))
    included=models if locked or config.floor_x is not None else tuple(m for m in models if m.visible)
    if not included: return Report(Status.NOT_CHECKED,tuple(findings),revision)
    try:
        from .layout import validate_floor
        validate_floor(config)
        bounds=[(m.model_id,*group_bounds(m)) for m in included]
        span=max(max(float((hi-lo)[:2].max()),1e-6) for _,lo,hi in bounds)
        gaps=(span*.15 if config.gap_x is None or not config.confirmed_mm else config.gap_x, span*.15 if config.gap_y is None or not config.confirmed_mm else config.gap_y)
        if locked and min(gaps)<=0:
            findings.append(Finding(Status.UNCERTAIN,'','Zero requested clearance: touching/access is not resolved','CLR-002'))
        names={m.model_id:m.name for m in included}
        if config.floor_x is not None:
            limit=np.array([config.floor_x,config.floor_y])/2-config.edge
            for mid,lo,hi in bounds:
                if np.any(lo[:2]<-limit-1e-7) or np.any(hi[:2]>limit+1e-7):
                    findings.append(Finding(Status.INVALID,mid,f"{names[mid]}: fixed floor boundary violation","CLR-002"))
        for a,b in clearance_violations(bounds,gaps):
            findings.append(Finding(Status.INVALID,a,f'{names[a]} / {names[b]}: group envelope clearance violation','CLR-002'))
    except Exception as exc:
        return Report(Status.INVALID,(Finding(Status.INVALID,'',f'Invalid group bounds: {exc}','GEO-001'),),revision)
    # Review all group positions above, independently of the following reuse.
    # Own-fixture collision/footprint and floor checks are XY-translation
    # invariant. Reuse only the same source and immutable fixture identity,
    # exact rotation and exact vertical translation, within this one review.
    # Never share a result across a different pose, fixture, or review run.
    cache={}
    for i,m in enumerate(included):
        if cancelled(): raise InterruptedError('Layout validation cancelled')
        progress(f'Checking {i+1}/{len(included)}: {m.name}')
        try:
            T=np.asarray(m.transform)
            key=None
            if (m.fixture is not None and T.shape==(4,4) and np.isfinite(T).all()
                    and np.max(np.abs(T[:2,3]))<1e8):
                key=(id(m.geometry),id(m.fixture),T[:3,:3].tobytes(),float(T[2,3]))
            if key is not None and key in cache:
                findings.extend(Finding(status,m.model_id,f'{m.name}: {message}',code)
                                for status,message,code in cache[key])
            else:
                own=validate_model(m,cancelled)
                findings.extend(own)
                prefix=f'{m.name}: '
                # Do not cache unexpected query failures or unexpected message formats.
                if key is not None and all(f.model_id==m.model_id and f.message.startswith(prefix)
                        and 'query failed' not in f.message and 'query unavailable' not in f.message for f in own):
                    cache[key]=tuple((f.status,f.message[len(prefix):],f.code) for f in own)
        except InterruptedError: raise
        except Exception as exc: findings.append(Finding(Status.UNCERTAIN,m.model_id,f'{m.name}: geometry query failed: {exc}','GEO-002'))
    if cancelled(): raise InterruptedError('Layout validation cancelled')
    status=Status.INVALID if any(f.status==Status.INVALID for f in findings) else Status.UNCERTAIN if findings else Status.VALID
    return Report(status,tuple(findings),revision,tuple(m.model_id for m in included))


def preview_eligibility(report, locked, revision, expected_models=None):
    """Phase C contract only: never authorizes executable export."""
    if not locked or report.revision != revision:
        return False, 'Layout must be locked and the review current.'
    if not report.reviewed_model_ids or (expected_models is not None and set(report.reviewed_model_ids)!=set(expected_models)):
        return False, 'The review must include every workpiece.'
    if report.status == Status.VALID and not report.findings:
        return True, 'Geometric preview allowed; executable export not authorized.'
    if (report.status == Status.UNCERTAIN and report.findings
            and all(f.status == Status.UNCERTAIN and f.code == 'TOP-001' for f in report.findings)):
        return True, 'Restricted geometric preview: solid containment unresolved; executable export blocked.'
    return False, 'Unresolved contact, clearance or geometry review; preview blocked.'


def validate_layout(models, config, locked, revision=-1, cancelled=lambda:False, progress=lambda message:None):
    from dataclasses import replace

    from .c1_state import review_key
    models=tuple(models)
    try: before=review_key(models,config,locked)
    except (TypeError,ValueError,OverflowError): before=None
    report=_validate_layout_c1_original(models,config,locked,revision,cancelled,progress)
    try: after=review_key(models,config,locked)
    except (TypeError,ValueError,OverflowError): after=None
    return replace(report,input_fingerprint=before if before is not None and before==after else None)
