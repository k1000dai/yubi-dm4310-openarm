"""Small OCP helper layer: Y-axis prisms/cylinders, booleans, STEP I/O with names, meshing."""
import math
import numpy as np
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Vec, gp_Trsf, gp_Ax1, gp_Pln, gp_Ax3
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeBox
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform,
                                BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_Copy)
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut, BRepAlgoAPI_Common
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID, TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GC import GC_MakeArcOfCircle
from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs, STEPControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorGen
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.Interface import Interface_Static

YDIR = gp_Dir(0, 1, 0)


def cyl(x, z, r, y0, y1):
    """Cylinder with axis parallel to Y through (x, z), from y0 to y1."""
    ax = gp_Ax2(gp_Pnt(x, y0, z), YDIR)
    return BRepPrimAPI_MakeCylinder(ax, r, y1 - y0).Shape()


def cyl_axis(p, d, r, h):
    """Cylinder from point p along direction d (any) with radius r, height h."""
    ax = gp_Ax2(gp_Pnt(*p), gp_Dir(*d))
    return BRepPrimAPI_MakeCylinder(ax, r, h).Shape()


def prism(pts_xz, y0, y1):
    """Extrude polygon given as [(x, z), ...] from y0 to y1 along +Y."""
    mp = BRepBuilderAPI_MakePolygon()
    for (x, z) in pts_xz:
        mp.Add(gp_Pnt(x, y0, z))
    mp.Close()
    face = BRepBuilderAPI_MakeFace(mp.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0, y1 - y0, 0)).Shape()


def prism_dir(pts3, vec):
    """Extrude a planar polygon of 3D points along vec."""
    mp = BRepBuilderAPI_MakePolygon()
    for p in pts3:
        mp.Add(gp_Pnt(*p))
    mp.Close()
    face = BRepBuilderAPI_MakeFace(mp.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(*vec)).Shape()


def box(x0, y0, z0, x1, y1, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def circle_pts(x, z, r, n=96, a0=0.0, a1=360.0):
    out = []
    for i in range(n + (0 if a1 - a0 >= 360 else 1)):
        a = math.radians(a0 + (a1 - a0) * i / n)
        out.append((x + r * math.cos(a), z + r * math.sin(a)))
    return out


def fuse(a, *others):
    for b in others:
        op = BRepAlgoAPI_Fuse(a, b)
        op.Build()
        a = op.Shape()
    return a


def cut(a, *others):
    for b in others:
        op = BRepAlgoAPI_Cut(a, b)
        op.Build()
        a = op.Shape()
    return a


def common(a, b):
    op = BRepAlgoAPI_Common(a, b)
    op.Build()
    return op.Shape()


def clean(s):
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True)
    u.Build()
    return u.Shape()


def volume(s):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(s, g)
    return g.Mass()


def com(s):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(s, g)
    c = g.CentreOfMass()
    return np.array([c.X(), c.Y(), c.Z()])


def bbox(s):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(s, b, False, False)
    a = b.CornerMin()
    c = b.CornerMax()
    return np.array([a.X(), a.Y(), a.Z(), c.X(), c.Y(), c.Z()])


def nsolids(s):
    n = 0
    e = TopExp_Explorer(s, TopAbs_SOLID)
    while e.More():
        n += 1
        e.Next()
    return n


def copy(s):
    return BRepBuilderAPI_Copy(s).Shape()


def transformed(s, trsf):
    return BRepBuilderAPI_Transform(s, trsf, True).Shape()


def translate(s, dx, dy, dz):
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(dx, dy, dz))
    return transformed(s, t)


def rotate_y(s, x, z, deg):
    t = gp_Trsf()
    t.SetRotation(gp_Ax1(gp_Pnt(x, 0, z), YDIR), math.radians(deg))
    return transformed(s, t)


def trsf_from_matrix(Rm, tvec):
    t = gp_Trsf()
    t.SetValues(Rm[0][0], Rm[0][1], Rm[0][2], tvec[0],
                Rm[1][0], Rm[1][1], Rm[1][2], tvec[1],
                Rm[2][0], Rm[2][1], Rm[2][2], tvec[2])
    return t


def mirror_x(s, x0):
    t = gp_Trsf()
    t.SetMirror(gp_Ax2(gp_Pnt(x0, 0, 0), gp_Dir(1, 0, 0)))
    return transformed(s, t)


def compound(shapes):
    c = TopoDS_Compound()
    b = BRep_Builder()
    b.MakeCompound(c)
    for s in shapes:
        b.Add(c, s)
    return c


def mesh(shape, defl=0.08, ang=0.3):
    BRepMesh_IncrementalMesh(shape, defl, False, ang, True)
    V = []
    F = []
    off = 0
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            tr = loc.Transformation()
            n = tri.NbNodes()
            for i in range(1, n + 1):
                p = tri.Node(i).Transformed(tr)
                V.append((p.X(), p.Y(), p.Z()))
            rev = f.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                if rev:
                    a, b = b, a
                F.append((off + a - 1, off + b - 1, off + c - 1))
            off += n
        e.Next()
    return np.array(V, dtype=np.float64).reshape(-1, 3), np.array(F, dtype=np.int64).reshape(-1, 3)


def load_named(path):
    """Return list of (name, instance_name, path, shape_with_location)."""
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    assert r.ReadFile(path) == IFSelect_RetDone
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(l):
        n = TDataStd_Name()
        if l.FindAttribute(TDataStd_Name.GetID_s(), n):
            return n.Get().ToExtString()
        return "?"

    out = []

    def walk(label, loc, path_):
        ref = TDF_Label()
        inst = name(label)
        l = label
        if st.IsReference_s(label):
            st.GetReferredShape_s(label, ref)
            loc = loc.Multiplied(st.GetLocation_s(label))
            l = ref
        nm = name(l)
        if st.IsAssembly_s(l):
            seq = Sequence_TDF_Label()
            st.GetComponents_s(l, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc, path_ + [nm])
        else:
            out.append((nm, inst, "/".join(path_), st.GetShape_s(l).Moved(loc)))

    seq = Sequence_TDF_Label()
    st.GetFreeShapes(seq)
    for i in range(1, seq.Length() + 1):
        walk(seq.Value(i), TopLoc_Location(), [])
    return out


def write_step(shape, path):
    w = STEPControl_Writer()
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    w.Transfer(shape, STEPControl_AsIs)
    assert w.Write(path) == IFSelect_RetDone


def write_step_assembly(parts, path, asm_name="ASSY"):
    """parts: list of (name, shape, (r,g,b) or None). Writes one STEP with named, colored top-level parts."""
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    root = st.NewShape()
    TDataStd_Name.Set_s(root, TCollection_ExtendedString(asm_name))
    for (nm, sh, col) in parts:
        lab = st.AddShape(sh, False)
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(nm))
        if col is not None:
            ct.SetColor(lab, Quantity_Color(col[0], col[1], col[2], Quantity_TOC_RGB), XCAFDoc_ColorGen)
        comp = st.AddComponent(root, lab, TopLoc_Location())
        TDataStd_Name.Set_s(comp, TCollection_ExtendedString(nm))
    st.UpdateAssemblies()
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.SetColorMode(True)
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    w.Transfer(doc, STEPControl_AsIs)
    assert w.Write(path) == IFSelect_RetDone
