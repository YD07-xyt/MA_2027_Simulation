"""Resolve STEP assembly locations with OpenCASCADE, keeping CAD face boundaries."""

import numpy as np


def tessellate(path):
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_TOC_sRGB
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.XCAFPrs import XCAFPrs, XCAFPrs_IndexedDataMapOfShapeStyle

    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(False)
    reader.SetLayerMode(False)
    reader.SetPropsMode(False)
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise ValueError(f'Cannot read {path}')
    doc = TDocStd_Document(TCollection_ExtendedString('BinXCAF'))
    if not reader.Transfer(doc):
        raise ValueError('Incomplete STEP transfer')
    labels = TDF_LabelSequence()
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    tool.GetFreeShapes(labels)
    if labels.Length() != 1:
        raise ValueError('Expected one RMUC assembly')
    shape = tool.GetShape_s(labels.Value(1))
    styles = XCAFPrs_IndexedDataMapOfShapeStyle()
    XCAFPrs.CollectStyleSettings_s(labels.Value(1), TopLoc_Location(), styles)
    del reader
    if not BRepMesh_IncrementalMesh(shape, 1.0, False, 0.35, True).IsDone():
        raise ValueError('STEP triangulation failed')
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    vertices, triangles, starts, colors = [], [], [], []
    nv = nf = missing = 0
    while faces.More():
        face = TopoDS.Face_s(faces.Current())
        faces.Next()
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None or not mesh.NbTriangles():
            missing += 1
            continue
        index = styles.FindIndex(face)
        style = styles.FindFromIndex(index) if index else None
        colors.append(style.GetColorSurf().Values(Quantity_TOC_sRGB)
                      if style and style.IsSetColorSurf() else (-1, -1, -1))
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
                starts=np.array(starts), missing=missing, colors=np.array(colors))
