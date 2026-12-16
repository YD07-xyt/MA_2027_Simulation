"""Resolve STEP assembly locations with OpenCASCADE, keeping CAD face boundaries."""

import numpy as np


def tessellate(path):
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise ValueError(f'Cannot read {path}')
    if reader.TransferRoots() != reader.NbRootsForTransfer():
        raise ValueError('Incomplete STEP transfer')
    shape = reader.OneShape()
    del reader
    if not BRepMesh_IncrementalMesh(shape, 1.0, False, 0.35, True).IsDone():
        raise ValueError('STEP triangulation failed')
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    vertices, triangles, starts = [], [], []
    nv = nf = missing = 0
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None or not mesh.NbTriangles():
            missing += 1
            continue
        transform = location.Transformation()
        nodes = [mesh.Node(i).Transformed(transform).Coord() for i in range(1, mesh.NbNodes()+1)]
        indices = np.array([mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles()+1)], dtype=np.int32)
        if face.Orientation() == TopAbs_REVERSED:
            indices = indices[:, ::-1]
        vertices.extend(nodes)
        triangles.append(indices + (nv - 1))
        starts.append(nf)
        nv += len(nodes)
        nf += len(indices)
    return dict(vertices=np.array(vertices) / 1000, triangles=np.concatenate(triangles),
                starts=np.array(starts), missing=missing)
