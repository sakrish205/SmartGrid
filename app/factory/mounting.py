"""Geometric mounting proposals and independent parametric fixture meshes.

These are virtual fixtures, never certified structural supports. Face IDs
refer to the immutable preprocessed source mesh. Units must be confirmed mm.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class MountSpec:
    side: str = 'Automatic'
    height: float = 800.
    angles: tuple = (0.,0.,0.)
    stand: str = 'Pedestal'
    base_width: float = 0.  # 0 = automatic dimensions
    base_depth: float = 0.
    post_width: float = 0.
    pad_width: float = 0.
    include_face: bool = False
    seed: int | None = None


@dataclass(frozen=True)
class Part:
    name: str
    vertices: np.ndarray
    faces: np.ndarray
    centre: np.ndarray
    half: np.ndarray
    rotation: np.ndarray
    contact_footprint: object | None = None


@dataclass(frozen=True)
class Fixture:
    spec: MountSpec
    contact: np.ndarray
    face_ids: tuple
    parts: tuple
    normal: np.ndarray
    yaw_steps: int = 0
    canonical_parts: tuple | None = None
    canonical_rotation: np.ndarray | None = None

    def translation(self, transform):
        p = transform[:3,:3] @ self.contact + transform[:3,3]
        return np.array([p[0],p[1],0.])


def side_vector(side, up_axis):
    up = int(up_axis); front=(up+1)%3; right=(up+2)%3
    mapping={'TOP':(up,1),'BOTTOM':(up,-1),'FRONT':(front,1),'REAR':(front,-1),'RIGHT':(right,1),'LEFT':(right,-1)}
    axis,sign=mapping[side.upper()]
    return np.eye(3)[axis]*sign


def _unit(v):
    v=np.asarray(v,float); n=np.linalg.norm(v)
    if not np.isfinite(n) or n < 1e-12: raise ValueError('Degenerate direction')
    return v/n


def _central_region(mesh, direction, points, fraction=.30):
    """Keep large side-plane dimensions within the middle 60 percent.

    A named end face is still an end face: its normal-axis dimension is
    intentionally excluded from the centre rule. This is a geometric
    preference, not an estimate of mass, load or fixture strength.
    """
    vertices=np.asarray(mesh.vertices,float)
    mid=(vertices.min(axis=0)+vertices.max(axis=0))/2
    spans=np.ptp(vertices,axis=0)
    rel=np.asarray(points)-mid
    tangent_axes=(np.abs(direction)<1e-8)&(spans>=1000.)
    return np.all(np.abs(rel[...,tangent_axes])<=fraction*spans[tangent_axes]+1e-6,axis=-1)


class _MountSearchGeometry:
    """One-operation immutable source arrays for mounting candidate evaluation.

    Never shared across modified geometries or workspaces. The caller owns this
    object; no global cache or change to geometric acceptance criteria.
    """
    def __init__(self, mesh):
        self.mesh = mesh
        self.vertices = np.asarray(mesh.vertices, float)
        self.centres = np.asarray(mesh.triangles_center, float)
        self.normals = np.asarray(mesh.face_normals, float)
        self.areas = np.asarray(mesh.area_faces, float)
        self.spans = np.ptp(self.vertices, axis=0)
        self.mid = (self.vertices.min(axis=0) + self.vertices.max(axis=0))/2
        self.axes = np.maximum(self.spans, 1e-6)
        self.valid = ((self.areas > 1e-12) & np.isfinite(self.normals).all(axis=1)
                      & (np.linalg.norm(self.normals, axis=1) > .99))
        # Obtain these expensive mesh properties only when patch growth needs them.
        self._triangles = None
        self._adjacency = None

    @property
    def triangles(self):
        if self._triangles is None:
            self._triangles = np.asarray(self.mesh.triangles)
        return self._triangles

    @property
    def adjacency(self):
        if self._adjacency is None:
            self._adjacency = np.asarray(self.mesh.face_adjacency, int)
        return self._adjacency


def _search_geometry(mesh, data):
    if data is None:
        return _MountSearchGeometry(mesh)
    if data.mesh is not mesh:
        raise ValueError('Mount search data belongs to another source mesh')
    return data

def _candidate_seeds(mesh, direction, central_only=True, _data=None):
    """Rank central direction-facing candidates, including recessed surfaces.

    The second pass admits more oblique normals. propose_mount additionally
    checks directional visibility. Plane-growth and contact tolerances are
    unchanged; opposite-facing candidates are never admitted.
    """
    direction=_unit(direction)
    data=_search_geometry(mesh,_data)
    vertices=data.vertices; centres=data.centres; normals=data.normals; areas=data.areas
    if not len(areas) or not np.isfinite(vertices).all(): raise ValueError('No usable triangles')
    mid=data.mid
    rel=centres-mid; depth=rel@direction; projection=(vertices-mid)@direction
    span=max(float(np.ptp(projection)),1e-6); extreme=float(projection.max())
    facing=normals@direction
    lateral=rel-depth[:,None]*direction
    axes=data.axes
    central=np.linalg.norm(lateral/axes,axis=1)
    valid=data.valid.copy()
    # Algebraically identical to _central_region with the same mesh bounds.
    tangent_axes=(np.abs(direction)<1e-8)&(data.spans>=1000.)
    valid &= np.all(np.abs(rel[:,tangent_axes])<=
                    (.30 if central_only else .45)*data.spans[tangent_axes]+1e-6,axis=-1)
    yielded=np.zeros(len(areas),dtype=bool)
    for angle in (35,55):
        ids=np.flatnonzero(valid & ~yielded & (facing>=np.cos(np.deg2rad(angle))))
        if not len(ids): continue
        # The fallback favours direction-aligned exterior patches rather than
        # repeating the same centre-dominant ranking. A strongly oblique
        # patch on a long mesh can tilt the body through the floor.
        if central_only:
            score=central[ids]+.12*(1-facing[ids])+.06*(extreme-depth[ids])/span
        else:
            score=.35*central[ids]+.85*(1-facing[ids])+.65*(extreme-depth[ids])/span
        order=ids[np.lexsort((ids,-areas[ids],score))]
        separation=max(1.,float(axes.max())*.02)
        # Vectorized spatial pruning prevents dense triangulation from
        # turning this bounded candidate search into a Python face loop.
        for _ in range(12):
            if not len(order): break
            i=int(order[0]); yielded[i]=True; yield i
            delta=centres[order]-centres[i]
            order=order[np.einsum('ij,ij->i',delta,delta)>=separation**2]


def _direction_accessible(locator, mesh, contact, direction):
    """Point visibility from the requested side, not a tool/fixture sweep."""
    from vtkmodules.vtkCommonCore import reference
    direction=_unit(direction)
    span=max(float(np.linalg.norm(np.ptp(np.asarray(mesh.vertices),axis=0))),1.)
    epsilon=max(1e-6,span*1e-9)
    start=np.asarray(contact)+direction*epsilon
    end=start+direction*(2.*span+1.)
    hit=locator.IntersectWithLine(tuple(start),tuple(end),0.,reference(0.),[0.]*3,[0.]*3,reference(-1),reference(-1))
    return not bool(hit)


def select_patch(mesh, direction, seed=None, _data=None):
    """Grow a real connected patch with unchanged plane/normal tolerances."""
    data=_search_geometry(mesh,_data)
    normals=data.normals; centres=data.centres
    areas=data.areas; vertices=data.vertices
    if not len(areas) or not np.isfinite(vertices).all(): raise ValueError('No usable triangles')
    valid=data.valid
    if seed is None:
        seed=next(_candidate_seeds(mesh,direction,_data=data),None)
        if seed is None: raise ValueError('No suitable exterior support patch near selected side; pick a triangle manually')
    if not isinstance(seed,(int,np.integer)) or not 0<=seed<len(areas) or not valid[seed]:
        raise ValueError('Invalid mounting triangle')
    normal=_unit(normals[seed]); contact=centres[seed].copy()
    tolerance=max(1e-6,min(0.5,float(np.max(np.ptp(vertices,axis=0)))*.002))
    eligible=valid & (normals@normal>=np.cos(np.deg2rad(8)))
    eligible &= np.max(np.abs((data.triangles-contact)@normal),axis=1)<=tolerance
    neighbours={}
    adjacency=data.adjacency
    for a,b in adjacency[eligible[adjacency].all(axis=1)]:
        neighbours.setdefault(int(a),[]).append(int(b)); neighbours.setdefault(int(b),[]).append(int(a))
    visited={int(seed)}; queue=[int(seed)]
    while queue:
        for j in neighbours.get(queue.pop(),()):
            if j not in visited: visited.add(j); queue.append(j)
    ids=np.array(sorted(visited),int)
    import trimesh
    target=np.average(centres[ids],axis=0,weights=areas[ids])
    pts=trimesh.triangles.closest_point(data.triangles[ids],np.broadcast_to(target,(len(ids),3)).copy())
    chosen=int(np.argmin(np.linalg.norm(pts-target,axis=1)))
    return pts[chosen].copy(),_unit(normals[ids[chosen]]),tuple(int(i) for i in ids)


def alignment(normal, tangent_hint):
    n=_unit(normal); t=np.asarray(tangent_hint,float); t=t-n*np.dot(t,n)
    if np.linalg.norm(t)<1e-8:
        axis=np.eye(3)[np.argmin(np.abs(n))]; t=axis-n*np.dot(axis,n)
    t=_unit(t); b=np.cross(n,t)
    # map local outward normal to -Z, tangent to +X, binormal to -Y
    return np.diag([1.,-1.,-1.]) @ np.column_stack((t,b,n)).T


def box_part(name, centre, extents, rotation=None):
    import trimesh
    extents=np.asarray(extents,float)
    if not np.isfinite(extents).all() or np.any(extents<=0): raise ValueError('Invalid stand dimensions')
    mesh=trimesh.creation.box(extents=extents)
    vertices=np.asarray(mesh.vertices).copy()
    if rotation is not None: vertices=vertices@rotation.T
    vertices+=np.asarray(centre,float)
    faces=np.asarray(mesh.faces,dtype=np.int64).copy()
    vertices.setflags(write=False); faces.setflags(write=False)
    c=np.array(centre,float); h=extents/2; r=np.eye(3) if rotation is None else np.array(rotation,float)
    for a in (c,h,r): a.setflags(write=False)
    return Part(name,vertices,faces,c,h,r)


def tapered_adapter(xy, lower_z, upper_z, lower_width, upper_width):
    """Closed convex square transition between independently sized support/pad.

    This is a geometric solid, not a mechanically rated fixture component.
    """
    from scipy.spatial import ConvexHull
    values=np.asarray([*xy,lower_z,upper_z,lower_width,upper_width],float)
    if not np.isfinite(values).all() or lower_z>=upper_z or min(lower_width,upper_width)<=0.:
        raise ValueError('Invalid adapter dimensions')
    x,y=map(float,xy)
    v=np.array([(x+a*w/2,y+b*w/2,z) for z,w in ((lower_z,lower_width),(upper_z,upper_width))
                for a in (-1.,1.) for b in (-1.,1.)],dtype=float)
    hull=ConvexHull(v); f=hull.simplices.copy()
    cross=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])
    flip=np.einsum('ij,ij->i',cross,hull.equations[:,:3])<0
    f[flip]=f[flip][:,[0,2,1]]
    centre=v.mean(axis=0); half=np.ptp(v,axis=0)/2; rotation=np.eye(3)
    for a in (v,f,centre,half,rotation): a.setflags(write=False)
    return Part('adapter',v,f,centre,half,rotation)


def propose_mount(model,spec,cancelled=lambda:False,allow_adaptive_preview=False,central_only=True):
    """Return a candidate rigid transform and fixture without mutating model."""
    if cancelled(): raise InterruptedError('Mounting cancelled')
    values=[spec.height,*spec.angles,spec.base_width,spec.base_depth,spec.post_width,spec.pad_width]
    if not np.isfinite(values).all() or spec.height<=0 or min(values[4:])<0 or len(spec.angles)!=3:
        raise ValueError('Invalid mounting dimensions or angles')
    if spec.stand not in ('Pedestal','Dual post','Frame'):
        raise ValueError('Unknown stand type')
    mesh=model.geometry.trimesh_mesh
    data=_MountSearchGeometry(mesh)
    if spec.seed is not None:
        return _build_mount(model,spec,*select_patch(mesh,[0,0,-1.],spec.seed,_data=data))
    sides=('BOTTOM','FRONT','REAR','LEFT','RIGHT','TOP') if spec.side=='Automatic' else (spec.side,)
    if spec.side=='Automatic':
        spans=np.ptp(np.asarray(mesh.vertices),axis=0)
        longest=int(np.argmax(spans))
        # Automatic placement must not choose an end of a large elongated body.
        # An explicitly requested named end or manual pick remains possible.
        if spans[longest]>=1000. and spans[longest]>=2.*max(np.delete(spans,longest).max(),1e-6):
            sides=tuple(side for side in sides if abs(side_vector(side,model.geometry.up_axis)[longest])<.5)
    from .validation import _pad_covered
    last=None; provisional=None; explicit=None; locator=None
    for side in sides:
        if cancelled(): raise InterruptedError('Mounting cancelled')
        direction=side_vector(side,model.geometry.up_axis)
        visited=set()
        for seed in _candidate_seeds(mesh,direction,central_only,_data=data):
            if cancelled(): raise InterruptedError('Mounting cancelled')
            if seed in visited: continue
            contact,normal,ids=select_patch(mesh,direction,seed,_data=data)
            if cancelled(): raise InterruptedError('Mounting cancelled')
            # Only suppress truly coplanar duplicate candidates; curved
            # neighbourhoods can contain different viable local planes.
            triangles=data.triangles[list(ids)]
            exact=np.max(np.abs((triangles-contact)@normal),axis=1)<=1e-5
            visited.update(i for i,ok in zip(ids,exact) if ok)
            visited.add(seed)
            if not _central_region(mesh,direction,contact,.30 if central_only else .45): continue
            if normal@direction<np.cos(np.deg2rad(55)): continue
            if locator is None: locator=source_locator(mesh)
            if not _direction_accessible(locator,mesh,contact,direction): continue
            try:
                T,fixture=_build_mount(model,spec,contact,normal,ids,direction if central_only else None)
            except ValueError as exc:
                last=exc; continue
            if cancelled(): raise InterruptedError('Mounting cancelled')
            pads=[p for p in fixture.parts if p.name=='pad']
            covered=all(_pad_covered(mesh,fixture.face_ids,T[:3,:3],contact,pad,np.array([0.,0.,-spec.height]),1e-6) for pad in pads)
            if covered:
                return T,fixture
            if spec.pad_width and explicit is None:
                explicit=(T,fixture)  # preserve explicit-size preview and Review rejection
            # A genuinely curved patch may not admit an exact square pad.
            # Keep the most central unproved proposal for open-shell preview
            # or the opt-in adaptive fitter. Closed automatic previews must
            # prove a footprint before the worker commits them.
            if not spec.pad_width and (not mesh.is_watertight or allow_adaptive_preview) and provisional is None:
                provisional=(T,fixture)
    # Prefer an exact-footprint candidate from any permitted automatic side
    # over a provisional one; named selections never fall back to another side.
    if explicit is not None: return explicit
    if provisional is not None: return provisional
    if central_only and spec.side!='Automatic' and allow_adaptive_preview:
        return propose_mount(model,spec,cancelled,allow_adaptive_preview,central_only=False)
    raise ValueError(f'No suitable central support pad / accessible contact for {spec.side}; stand {spec.stand}, angles {spec.angles}, height {spec.height:g} mm. Previous mounting retained. Try another side, angle, height or manual contact. {last or ""}'.strip())


def alternative_mounts(model,spec,original,cancelled=lambda:False,diverse=False):
    """Bounded alternate source anchors; preserve requested Euler rotations.

    Automatic may try other named sides. Explicit faces never change side.
    No whole-layout validation or recursive search here.
    """
    mesh=model.geometry.trimesh_mesh
    data=_MountSearchGeometry(mesh)
    sides=('BOTTOM','LEFT','RIGHT','TOP','FRONT','REAR') if spec.side=='Automatic' else (spec.side,)
    spans=np.ptp(np.asarray(mesh.vertices),axis=0); longest=int(np.argmax(spans))
    if spec.side=='Automatic' and spans[longest]>=2.*max(np.delete(spans,longest).max(),1e-6):
        sides=tuple(s for s in sides if abs(side_vector(s,model.geometry.up_axis)[longest])<.5)
    locator=source_locator(mesh); tried=set()
    for central_only in ((True,False) if spec.side!='Automatic' else (True,)):
        budget=6 if central_only else 4; phase=0
        for side in sides:
            direction=side_vector(side,model.geometry.up_axis); examined=0
            for seed in _candidate_seeds(mesh,direction,central_only,_data=data):
                if cancelled(): raise InterruptedError('Mounting cancelled')
                key=(side,int(seed))
                if key in tried: continue
                tried.add(key)
                contact,normal,ids=select_patch(mesh,direction,seed,_data=data)
                if np.linalg.norm(contact-original.contact)<1.e-5 and np.dot(normal,original.normal)>1.-1.e-8: continue
                if normal@direction<np.cos(np.deg2rad(55)) or not _direction_accessible(locator,mesh,contact,direction): continue
                examined+=1
                try: T,fixture=_build_mount(model,spec,contact,normal,ids,direction if central_only else None)
                except ValueError:
                    if examined>=(2 if central_only else 4): break
                    continue
                yield T,fixture
                phase+=1
                if phase>=budget or examined>=(1 if diverse and spec.side=='Automatic' else 2 if central_only else 4): break
            if phase>=budget: break


def _coplanar_pad_candidates(mesh, R, contact, normal, part, height):
    """Only source triangles on this exact pad plane overlapping its footprint.

    The footprint proof is still authoritative. This admits separate planar
    ribs/panels without treating gaps between pads as supported material.
    """
    tol=1e-5  # same lower bound as the existing footprint proof
    normals=np.asarray(mesh.face_normals)
    facing=normals@normal>=1.-1e-8
    ids=np.flatnonzero(facing)
    triangles=np.asarray(mesh.triangles)[ids]
    offset=part.centre-np.array([0.,0.,height])
    local=((triangles-contact)@R.T-offset)@part.rotation
    keep=(np.max(np.abs(local[:,:,2]+part.half[2]),axis=1)<=tol)
    keep &= np.all(local[:,:,:2].max(axis=1)>=-part.half[:2]-tol,axis=1)
    keep &= np.all(local[:,:,:2].min(axis=1)<=part.half[:2]+tol,axis=1)
    return tuple(int(i) for i in ids[keep])


def _build_mount(model,spec,contact,normal,ids,direction=None):
    mesh=model.geometry.trimesh_mesh
    tangent=np.eye(3)[(int(model.geometry.up_axis)+1)%3]
    align=alignment(normal,tangent)
    R=Rotation.from_euler('xyz',spec.angles,degrees=True).as_matrix()@align
    outward=R@normal
    if outward[2]>-np.cos(np.deg2rad(75)):
        raise ValueError('Contact normal must face downward (pedestal tilt below 75 degrees); use a different mounting side')
    anchor=model.transform[:3,:3]@contact+model.transform[:3,3]
    anchor[2]=spec.height
    T=np.eye(4); T[:3,:3]=R; T[:3,3]=anchor-R@contact
    local_vertices=np.asarray(mesh.vertices)@R.T-(R@contact)+[0,0,spec.height]
    if local_vertices[:,2].min() < -1e-7:
        raise ValueError(f'Workpiece penetrates factory floor; this candidate requires contact height at least {spec.height-float(local_vertices[:,2].min()):.2f} mm (requested {spec.height:g} mm)')
    extent=np.ptp(local_vertices,axis=0); scale=max(float(extent.max()),1.)
    bw=spec.base_width or max(100.,float(extent[0])*.45)
    bd=spec.base_depth or max(100.,float(extent[1])*.45)
    post=spec.post_width or max(15.,min(bw,bd)*.12)
    pad=spec.pad_width or max(8.,min(post*1.3,scale*.08))
    if not spec.pad_width:
        from .validation import _pad_covered
        rotation=Rotation.align_vectors([outward],[[0.,0.,1.]])[0].as_matrix()
        # Test a bounded sequence of sizes without relaxing contact proof.
        for width in sorted({pad,max(8.,pad*.75),max(8.,pad*.5),max(8.,pad*.25),8.},reverse=True):
            thickness=max(3.,min(12.,width*.12))
            test=box_part('pad',np.array([0.,0.,spec.height])+outward*thickness/2,[width,width,thickness],rotation)
            if _pad_covered(mesh,ids,R,contact,test,np.array([0.,0.,-spec.height]),1e-6):
                pad=width; break
        else:
            pad=min(pad,8.)
    if post>min(bw,bd) or pad>min(bw,bd): raise ValueError('Support or pad wider than base')
    tb=max(5.,min(20.,spec.height*.025)); tp=max(3.,min(12.,pad*.12))
    # Pad is in the actual seed triangle plane and extends outward/downward.
    pad_rotation=Rotation.align_vectors([outward],[[0.,0.,1.]])[0].as_matrix()
    pad_c=np.array([0.,0.,spec.height])+outward*tp/2
    bottom=pad_c+outward*tp/2
    # The underside is a tilted plane, not a horizontal point. Place the
    # entire head base and the post tops on its outward side. The convex
    # transition joins the full underside of the pad to the support head.
    parts=[box_part('base',[0,0,tb/2],[bw,bd,tb])]
    pads=[box_part('pad',pad_c,[pad,pad,tp],pad_rotation)]
    if spec.stand=='Pedestal':
        offsets=[(float(bottom[0]),float(bottom[1]))]
    elif spec.stand=='Dual post':
        # Span the longer horizontal dimension without rotating the body.
        offsets=[(0.,-bd*.25),(0.,bd*.25)] if extent[1]>extent[0] else [(-bw*.25,0.),(bw*.25,0.)]
    else:
        offsets=[(x,y) for x in (-bw*.25,bw*.25) for y in (-bd*.25,bd*.25)]
    if len(offsets)>1 and spec.seed is None:
        from .validation import _pad_covered
        # Place distinct pads above support offsets on the SAME actual plane.
        # Test all pads, including corners and exposed-edge coverage. Try
        # successively smaller symmetric spreads, never partially fit a set.
        # If the surface is too narrow, retain a single central shared adapter.
        for spread in (1.,.75,.5):
            trial=[(x*spread,y*spread) for x,y in offsets]
            if min(np.linalg.norm(np.subtract(a,b)) for i,a in enumerate(trial) for b in trial[i+1:]) < max(post,pad*np.sqrt(2.))+1e-6:
                continue
            candidate=[]; extra=set()
            for x,y in trial:
                z=spec.height-(x*outward[0]+y*outward[1])/outward[2]
                pc=np.array([x,y,z])+outward*tp/2
                piece=box_part('pad',pc,[pad,pad,tp],pad_rotation)
                # Stay central even when a manually sized base is oversized.
                source_point=contact+R.T@(np.array([x,y,z])-np.array([0.,0.,spec.height]))
                if direction is not None and not _central_region(mesh,direction,source_point): break
                covered_ids=ids
                if not _pad_covered(mesh,covered_ids,R,contact,piece,np.array([0.,0.,-spec.height]),1e-6):
                    covered_ids=tuple(sorted(set(ids)|set(_coplanar_pad_candidates(mesh,R,contact,normal,piece,spec.height))))
                    if not _pad_covered(mesh,covered_ids,R,contact,piece,np.array([0.,0.,-spec.height]),1e-6): break
                extra.update(covered_ids); candidate.append(piece)
            if len(candidate)==len(trial):
                pads=candidate; offsets=trial; ids=tuple(sorted(set(ids)|extra)); break
    parts.extend(pads)
    bx=max(post,2*max(abs(x) for x,y in offsets)+post if len(offsets)>1 else post)
    by=max(post,2*max(abs(y) for x,y in offsets)+post if len(offsets)>1 else post)
    head_x,head_y=(float(bottom[0]),float(bottom[1])) if len(offsets)==1 else (0.,0.)
    lower_xy=np.array([[head_x+x,head_y+y] for x in (-bx/2,bx/2) for y in (-by/2,by/2)])
    corners=np.array([[x,y,0.] for x in (-pad/2,pad/2) for y in (-pad/2,pad/2)])@pad_rotation.T
    upper=np.vstack([corners+p.centre+outward*tp/2 for p in pads])
    plane_z=bottom[2]-((lower_xy-bottom[:2])@outward[:2])/outward[2]
    post_top=float(min(plane_z.min(),upper[:,2].min())-max(1.,post*.15))
    if post_top<=tb: raise ValueError('Mount height too low for inclined support; increase height or reduce stand width')
    for x,y in offsets:
        if abs(x)+post/2>bw/2 or abs(y)+post/2>bd/2: raise ValueError('Support lies outside base')
        parts.append(box_part('post',[x,y,(tb+post_top)/2],[post,post,post_top-tb]))
    # scipy is already a required dependency. Hull equations and outward
    # triangles make this a closed solid for rendering and validation.
    from scipy.spatial import ConvexHull
    v=np.vstack((np.column_stack((lower_xy,np.full(4,post_top))),upper))
    hull=ConvexHull(v); f=hull.simplices.copy()
    cross=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])
    flip=np.einsum('ij,ij->i',cross,hull.equations[:,:3])<0
    f[flip]=f[flip][:,[0,2,1]]
    c=v.mean(axis=0); h=np.ptp(v,axis=0)/2; r=np.eye(3)
    for a in (v,f,c,h,r): a.setflags(write=False)
    parts.append(Part('head',v,f,c,h,r))
    contact.setflags(write=False); normal.setflags(write=False)
    return T,Fixture(spec,contact,ids,tuple(parts),normal)


def source_locator(mesh):
    """Build once per immutable mesh, on original triangle IDs."""
    from vtkmodules.vtkCommonDataModel import vtkStaticCellLocator

    from .validation import _polydata
    locator=vtkStaticCellLocator()
    locator.SetDataSet(_polydata(mesh.vertices,mesh.faces))
    locator.BuildLocator()
    return locator


def nearest_source_triangle(locator,point):
    from vtkmodules.vtkCommonCore import reference
    closest=[0.,0.,0.]; cell=reference(-1); sub=reference(-1); d2=reference(0.)
    locator.FindClosestPoint(tuple(float(v) for v in point),closest,cell,sub,d2)
    if int(cell)<0: raise ValueError('No source triangle at selection')
    return int(cell)
