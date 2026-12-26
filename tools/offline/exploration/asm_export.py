"""Load a STEP assembly with names; export per-instance meshes (npz) and print cylinder axes for chosen components."""
import sys, math, json
import numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder


def load(path):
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
            for i in range(1, seq.Length()+1):
                walk(seq.Value(i), loc, path_ + [nm])
        else:
            out.append((nm, inst, "/".join(path_), st.GetShape_s(l).Moved(loc)))

    seq = Sequence_TDF_Label()
    st.GetFreeShapes(seq)
    for i in range(1, seq.Length()+1):
        walk(seq.Value(i), TopLoc_Location(), [])
    return out


def mesh(shape, defl=0.1, ang=0.3):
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
            for i in range(1, n+1):
                p = tri.Node(i).Transformed(tr)
                V.append((p.X(), p.Y(), p.Z()))
            rev = f.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles()+1):
                a, b, c = tri.Triangle(i).Get()
                if rev:
                    a, b = b, a
                F.append((off+a-1, off+b-1, off+c-1))
            off += n
        e.Next()
    return np.array(V, dtype=np.float64).reshape(-1, 3), np.array(F, dtype=np.int64).reshape(-1, 3)


def cylinders(shape):
    res = {}
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current())
        s = BRepAdaptor_Surface(f)
        if s.GetType() == GeomAbs_Cylinder:
            cy = s.Cylinder()
            ax = cy.Axis()
            d = ax.Direction()
            p = ax.Location()
            dx, dy, dz = d.X(), d.Y(), d.Z()
            m = max((abs(dx), 0), (abs(dy), 1), (abs(dz), 2))
            sg = 1
            if (dx, dy, dz)[m[1]] < 0:
                dx, dy, dz = -dx, -dy, -dz
                sg = -1
            t = p.X()*dx + p.Y()*dy + p.Z()*dz
            q = (p.X()-t*dx, p.Y()-t*dy, p.Z()-t*dz)
            v0, v1 = s.FirstVParameter(), s.LastVParameter()
            lo = t + min(sg*v0, sg*v1)
            hi = t + max(sg*v0, sg*v1)
            ang = abs(s.LastUParameter()-s.FirstUParameter())
            key = (round(dx, 3), round(dy, 3), round(dz, 3), round(q[0], 2), round(q[1], 2), round(q[2], 2), round(cy.Radius(), 3))
            if key in res:
                o = res[key]
                res[key] = (min(o[0], lo), max(o[1], hi), o[2]+ang)
            else:
                res[key] = (lo, hi, ang)
        e.Next()
    return res


if __name__ == "__main__":
    path = sys.argv[1]
    outnpz = sys.argv[2]
    pats = sys.argv[3:]
    comps = load(path)
    data = {}
    names = []
    for i, (nm, inst, pth, sh) in enumerate(comps):
        V, F = mesh(sh)
        data[f"v{i}"] = V
        data[f"f{i}"] = F
        names.append([nm, inst, pth])
        if any(p.lower() in nm.lower() for p in pats):
            print("==", nm, inst)
            for k, v in sorted(cylinders(sh).items(), key=lambda kv: (kv[0][:3], kv[0][6])):
                if math.degrees(v[2]) < 100:
                    continue
                print(f"  dir({k[0]:+.3f},{k[1]:+.3f},{k[2]:+.3f}) pt({k[3]:8.2f},{k[4]:8.2f},{k[5]:8.2f}) D={2*k[6]:7.3f} span[{v[0]:.2f},{v[1]:.2f}] arc={math.degrees(v[2]):.0f}")
    data["names"] = np.array(json.dumps(names))
    np.savez_compressed(outnpz, **data)
    print("saved", outnpz, len(names))
