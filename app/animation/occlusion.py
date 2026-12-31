"""Finite first-hit queries against all original triangles, including excluded faces."""
import numpy as np


class SurfaceLocator:
    def __init__(self, mesh):
        from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
        from vtkmodules.vtkCommonCore import mutable, vtkPoints
        from vtkmodules.vtkCommonDataModel import (
            vtkCellArray,
            vtkGenericCell,
            vtkPolyData,
            vtkStaticCellLocator,
        )
        if hasattr(mesh, 'vertices') and hasattr(mesh, 'faces'):
            vertices=np.asarray(mesh.vertices,float); faces=np.asarray(mesh.faces,np.int64)
        else:
            vertices=np.asarray(mesh.triangles,float).reshape(-1,3); faces=np.arange(len(vertices),dtype=np.int64).reshape(-1,3)
        points=vtkPoints(); points.SetData(numpy_to_vtk(np.ascontiguousarray(vertices),deep=True))
        cells=vtkCellArray(); cells.SetData(numpy_to_vtkIdTypeArray(np.arange(0,3*len(faces)+1,3,dtype=np.int64),deep=True),numpy_to_vtkIdTypeArray(faces.ravel(),deep=True))
        self.poly=vtkPolyData(); self.poly.SetPoints(points); self.poly.SetPolys(cells)
        self.loc=vtkStaticCellLocator(); self.loc.SetDataSet(self.poly); self.loc.BuildLocator()
        self.cell=vtkGenericCell(); self.mutable=mutable
        self.tol=max(1e-7,min(1e-4,float(np.ptp(vertices,axis=0).max())*1e-8))

    def reuse_outputs(self):
        self.outputs=(self.mutable(0.),self.mutable(0),self.mutable(-1),[0.,0.,0.],[0.,0.,0.])

    def visible(self, tcp, sample, face):
        delta=sample-tcp; distance=np.linalg.norm(delta)
        if distance<=self.tol: return False
        end=sample+delta/distance*self.tol*2
        if hasattr(self,'outputs'):
            t,sub,cid,x,pc=self.outputs
            t.set(0.); sub.set(0); cid.set(-1)
        else:
            t=self.mutable(0.); sub=self.mutable(0); cid=self.mutable(-1); x=[0.,0.,0.]; pc=[0.,0.,0.]
        ok=self.loc.IntersectWithLine(tcp,end,self.tol,t,x,pc,sub,cid,self.cell)
        return bool(ok and int(cid)==int(face) and np.linalg.norm(np.asarray(x)-sample)<=self.tol*4)

    def first_hit(self, tcp, sample):
        """Return the first source point and face on a finite nozzle ray."""
        delta = sample-tcp
        distance = np.linalg.norm(delta)
        if distance <= self.tol:
            return None
        end = sample + delta/distance*self.tol*2
        if not hasattr(self, 'outputs'):
            self.reuse_outputs()
        t,sub,cid,x,pc = self.outputs
        t.set(0.); sub.set(0); cid.set(-1)
        ok = self.loc.IntersectWithLine(tcp,end,self.tol,t,x,pc,sub,cid,self.cell)
        if not ok or int(cid)<0:
            return None
        return np.asarray(x,dtype=float).copy(),int(cid)
