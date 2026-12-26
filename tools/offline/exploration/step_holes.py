import sys, math
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

path = sys.argv[1]
r = STEPControl_Reader()
r.ReadFile(path)
r.TransferRoots()
sh = r.OneShape()
b = Bnd_Box()
BRepBndLib.AddOptimal_s(sh, b, False, False)
a = b.CornerMin()
c = b.CornerMax()
print(f"bbox x[{a.X():.2f},{c.X():.2f}] y[{a.Y():.2f},{c.Y():.2f}] z[{a.Z():.2f},{c.Z():.2f}] size({c.X()-a.X():.2f},{c.Y()-a.Y():.2f},{c.Z()-a.Z():.2f})")
g = GProp_GProps()
BRepGProp.VolumeProperties_s(sh, g)
print("volume mm3", round(g.Mass(), 1), "com", [round(v, 2) for v in (g.CentreOfMass().X(), g.CentreOfMass().Y(), g.CentreOfMass().Z())])
n = 0
e = TopExp_Explorer(sh, TopAbs_SOLID)
while e.More():
    n += 1
    e.Next()
print("solids", n)
cyl = {}
e = TopExp_Explorer(sh, TopAbs_FACE)
while e.More():
    f = TopoDS.Face_s(e.Current())
    s = BRepAdaptor_Surface(f)
    if s.GetType() == GeomAbs_Cylinder:
        cy = s.Cylinder()
        ax = cy.Axis()
        d = ax.Direction()
        p = ax.Location()
        dx, dy, dz = d.X(), d.Y(), d.Z()
        m = max((abs(dx), 0), (abs(dy), 1), (abs(dz), 2))
        if (dx, dy, dz)[m[1]] < 0:
            dx, dy, dz = -dx, -dy, -dz
        t = p.X()*dx + p.Y()*dy + p.Z()*dz
        q = (p.X()-t*dx, p.Y()-t*dy, p.Z()-t*dz)
        u0, u1, v0, v1 = s.FirstUParameter(), s.LastUParameter(), s.FirstVParameter(), s.LastVParameter()
        key = (round(dx, 3), round(dy, 3), round(dz, 3), round(q[0], 2), round(q[1], 2), round(q[2], 2), round(cy.Radius(), 3))
        sgn = 1 if (d.X()*dx + d.Y()*dy + d.Z()*dz) > 0 else -1
        lo = t + min(sgn*v0, sgn*v1)
        hi = t + max(sgn*v0, sgn*v1)
        ang = abs(u1-u0)
        if key in cyl:
            o = cyl[key]
            cyl[key] = (min(o[0], lo), max(o[1], hi), o[2]+ang)
        else:
            cyl[key] = (lo, hi, ang)
    e.Next()
minarc = float(sys.argv[2]) if len(sys.argv) > 2 else 0
for k, v in sorted(cyl.items(), key=lambda kv: (kv[0][:3], kv[0][6], kv[0][3:6])):
    if math.degrees(v[2]) < minarc:
        continue
    print(f"dir({k[0]:+.2f},{k[1]:+.2f},{k[2]:+.2f}) axis_pt({k[3]:8.2f},{k[4]:8.2f},{k[5]:8.2f}) D={2*k[6]:7.3f} span[{v[0]:.2f},{v[1]:.2f}] arc={math.degrees(v[2]):.0f}")
