# -*- coding: utf-8 -*-
"""yubi_dm_build  --  YUBI gripper -> DM-J4310-2EC V1.1 drive, direct mount on OpenArm 2.0.

Run from Fusion: UTILITIES > ADD-INS > Scripts and Add-Ins > yubi_dm_build > Run.
Every run creates ONE NEW unsaved design document (nothing existing is modified; save it with File > Save):
  * imports the unchanged YUBI parts, the added standard parts, the motor and the OpenArm wrist (reference only)
  * models the three new parts as named timeline features from  ../../src/recipe.json :
        CASE_DM4310 (the original CASE + features), MOTOR HUB_DM4310, LINK_J7
  * makes mirrored left-arm versions of CASE and LINK, runs an interference analysis,
    exports STEP / STL / F3D and a few viewport images into  ../../out/  and writes  out/fusion_log.txt

Design frame (mm): origin = OpenArm wrist centre (J6 axis x J7 axis); +Y = J7 output / YUBI camera side;
+Z = towards the finger tips; +X = YUBI left-finger side.
"""
import adsk.core, adsk.fusion
import traceback, json, os, math, time

WORK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) if '__file__' in globals() else os.getcwd()
SRC = os.path.join(WORK, 'src')
OUT = os.path.join(WORK, 'out')
LOG = os.path.join(OUT, 'fusion_log.txt')
MM = 0.1   # Fusion API length unit is cm

_app = adsk.core.Application.get()
VI = adsk.core.ValueInput
FO = adsk.fusion.FeatureOperations


def log(*a):
    s = ' '.join(str(x) for x in a)
    with open(LOG, 'a') as f:
        f.write(s + '\n')


def P3(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


class Builder:
    """Executes recipe operations as Fusion features inside one component."""

    def __init__(self, comp, body=None):
        self.comp = comp
        self.body = body
        self.fail = 0
        self.maxdev = 0.0

    # ---- planes -----------------------------------------------------------
    def _offset_plane(self, base, coord_mm):
        n = base.geometry.normal
        sign = 1.0 if (n.x + n.y + n.z) > 0 else -1.0     # base planes: exactly one component is +-1
        planes = self.comp.constructionPlanes
        inp = planes.createInput()
        inp.setByOffset(base, VI.createByReal(coord_mm * MM * sign))
        pl = planes.add(inp)
        pl.isLightBulbOn = False
        return pl

    def plane_y(self, y):
        return self._offset_plane(self.comp.xZConstructionPlane, y)

    def plane_z(self, z):
        return self._offset_plane(self.comp.xYConstructionPlane, z)

    def plane_x(self, x):
        return self._offset_plane(self.comp.yZConstructionPlane, x)

    def _sketch(self, plane, name):
        sk = self.comp.sketches.add(plane)
        if name:
            sk.name = name[:60]
        return sk

    # ---- feature primitives ----------------------------------------------
    def _extrude(self, sk, dist_mm, op, axis, name):
        if sk.profiles.count != 1:
            log('      note: sketch has %d profiles (expected 1)' % sk.profiles.count)
        prof = sk.profiles.item(0)
        exts = self.comp.features.extrudeFeatures
        inp = exts.createInput(prof, {'new': FO.NewBodyFeatureOperation, 'join': FO.JoinFeatureOperation, 'cut': FO.CutFeatureOperation}[op])
        nrm = sk.xDirection.crossProduct(sk.yDirection)
        d = {'x': nrm.x, 'y': nrm.y, 'z': nrm.z}[axis]
        direction = adsk.fusion.ExtentDirections.PositiveExtentDirection if d > 0 else adsk.fusion.ExtentDirections.NegativeExtentDirection
        inp.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(VI.createByReal(abs(dist_mm) * MM)), direction)
        if op != 'new' and self.body is not None:
            inp.participantBodies = [self.body]
        f = exts.add(inp)
        if name:
            f.name = name[:60]
        if op == 'new':
            self.body = f.bodies.item(0)
        sk.isLightBulbOn = False
        return f

    def do(self, o):
        k, op, note = o['kind'], o['op'], o.get('note', '')
        if k == 'cyl_y':
            sk = self._sketch(self.plane_y(o['y0']), note)
            sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(P3(o['x'], o['y0'], o['z'])), o['r'] * MM)
            return self._extrude(sk, o['y1'] - o['y0'], op, 'y', note)
        if k == 'rect_y':
            sk = self._sketch(self.plane_y(o['y0']), note)
            sk.sketchCurves.sketchLines.addTwoPointRectangle(sk.modelToSketchSpace(P3(o['x0'], o['y0'], o['z0'])), sk.modelToSketchSpace(P3(o['x1'], o['y0'], o['z1'])))
            return self._extrude(sk, o['y1'] - o['y0'], op, 'y', note)
        if k == 'poly_y':
            sk = self._sketch(self.plane_y(o['y0']), note)
            pts = [sk.modelToSketchSpace(P3(x, o['y0'], z)) for (x, z) in o['pts']]
            lines = sk.sketchCurves.sketchLines
            first = lines.addByTwoPoints(pts[0], pts[1])
            prev = first
            for p in pts[2:]:
                prev = lines.addByTwoPoints(prev.endSketchPoint, p)
            lines.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
            return self._extrude(sk, o['y1'] - o['y0'], op, 'y', note)
        if k == 'circle_clip_y':        # disc (x,z,r) limited to z <= zmax : arc + chord
            sk = self._sketch(self.plane_y(o['y0']), note)
            dz = o['zmax'] - o['z']
            hx = math.sqrt(o['r'] ** 2 - dz ** 2)
            a = sk.modelToSketchSpace(P3(o['x'] - hx, o['y0'], o['zmax']))
            b = sk.modelToSketchSpace(P3(o['x'] + hx, o['y0'], o['zmax']))
            m = sk.modelToSketchSpace(P3(o['x'], o['y0'], o['z'] - o['r']))
            arc = sk.sketchCurves.sketchArcs.addByThreePoints(a, m, b)
            sk.sketchCurves.sketchLines.addByTwoPoints(arc.startSketchPoint, arc.endSketchPoint)
            return self._extrude(sk, o['y1'] - o['y0'], op, 'y', note)
        if k == 'circle_strip_y':       # disc (x,z,r) limited to x0 <= x <= x1 : two arcs + two lines
            sk = self._sketch(self.plane_y(o['y0']), note)
            cx, cz, r = o['x'], o['z'], o['r']
            x0, x1 = o['x0'], o['x1']
            z0a = math.sqrt(r * r - (x0 - cx) ** 2)
            z1a = math.sqrt(r * r - (x1 - cx) ** 2)
            xm = 0.5 * (x0 + x1)
            zm = math.sqrt(r * r - (xm - cx) ** 2)
            S = lambda x, z: sk.modelToSketchSpace(P3(x, o['y0'], z))
            arcs = sk.sketchCurves.sketchArcs
            lines = sk.sketchCurves.sketchLines
            a1 = arcs.addByThreePoints(S(x0, cz - z0a), S(xm, cz - zm), S(x1, cz - z1a))
            a2 = arcs.addByThreePoints(S(x0, cz + z0a), S(xm, cz + zm), S(x1, cz + z1a))

            def near(arc, pt):
                return arc.startSketchPoint if arc.startSketchPoint.geometry.distanceTo(pt) < arc.endSketchPoint.geometry.distanceTo(pt) else arc.endSketchPoint
            lines.addByTwoPoints(near(a1, S(x0, cz - z0a)), near(a2, S(x0, cz + z0a)))
            lines.addByTwoPoints(near(a1, S(x1, cz - z1a)), near(a2, S(x1, cz + z1a)))
            return self._extrude(sk, o['y1'] - o['y0'], op, 'y', note)
        if k == 'cyl_z':
            sk = self._sketch(self.plane_z(o['z0']), note)
            sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(P3(o['x'], o['y'], o['z0'])), o['r'] * MM)
            return self._extrude(sk, o['z1'] - o['z0'], op, 'z', note)
        if k == 'cyl_x':
            sk = self._sketch(self.plane_x(o['x0']), note)
            sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(P3(o['x0'], o['y'], o['z'])), o['r'] * MM)
            return self._extrude(sk, o['x1'] - o['x0'], op, 'x', note)
        if k == 'cone_y':               # frustum about the Y-parallel axis through (x, z): revolve
            sk = self._sketch(self.plane_z(o['z']), note)
            S = lambda x, y: sk.modelToSketchSpace(P3(x, y, o['z']))
            lines = sk.sketchCurves.sketchLines
            p = [S(o['x'], o['y0']), S(o['x'] + o['r0'], o['y0']), S(o['x'] + o['r1'], o['y1']), S(o['x'], o['y1'])]
            l1 = lines.addByTwoPoints(p[0], p[1])
            l2 = lines.addByTwoPoints(l1.endSketchPoint, p[2])
            l3 = lines.addByTwoPoints(l2.endSketchPoint, p[3])
            l4 = lines.addByTwoPoints(l3.endSketchPoint, l1.startSketchPoint)
            revs = self.comp.features.revolveFeatures
            inp = revs.createInput(sk.profiles.item(0), l4, {'join': FO.JoinFeatureOperation, 'cut': FO.CutFeatureOperation}[op])
            inp.setAngleExtent(False, VI.createByString('360 deg'))
            if self.body is not None:
                inp.participantBodies = [self.body]
            f = revs.add(inp)
            f.name = note[:60]
            sk.isLightBulbOn = False
            return f
        raise ValueError('unknown op kind ' + k)

    def run(self, ops, label):
        for i, o in enumerate(ops):
            try:
                self.do(o)
                v = self.body.volume * 1000.0
                dev = v - o.get('v', v)
                self.maxdev = max(self.maxdev, abs(dev))
                if abs(dev) > 0.5:
                    log('      op %2d %-4s %-14s volume %.2f  (offline %.2f, dev %+.2f)  <-- CHECK  %s' % (i, o['op'], o['kind'], v, o.get('v', -1), dev, o.get('note', '')))
            except Exception:
                self.fail += 1
                log('      op %2d FAILED: %s' % (i, json.dumps(o)))
                log('         ' + traceback.format_exc().strip().splitlines()[-1])
        v = self.body.volume * 1000.0 if self.body else 0.0
        log('   %s: %d ops, %d failed, max volume deviation vs offline model %.3f mm3, final volume %.2f mm3' % (label, len(ops), self.fail, self.maxdev, v))


def import_step(path, target):
    im = _app.importManager
    occs = target.occurrences
    before = set(o.entityToken for o in occs)
    opts = im.createSTEPImportOptions(path)
    opts.isViewFit = False
    im.importToTarget(opts, target)
    new = [o for o in occs if o.entityToken not in before]
    log('   imported %s -> %s' % (os.path.basename(path), [o.name for o in new]))
    return new


def first_body_component(occ):
    if occ.component.bRepBodies.count > 0:
        return occ, occ.component
    for c in occ.childOccurrences:
        r = first_body_component(c)
        if r:
            return r
    return None


def new_component(root, name):
    try:
        occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        occ.component.name = name
        return occ, occ.component
    except Exception:
        log('   (could not create component %s -> building in the root component: %s)' % (name, traceback.format_exc().strip().splitlines()[-1]))
        return None, root


def snapshots(design, vp, tag):
    """Save a few viewport images (camera only; nothing in the model changes)."""
    views = {'iso': ((-260, 230, 330), (0, 1, 0)), 'side': ((-500, 15, 60), (0, 1, 0)), 'top': ((0, 520, 60), (-1, 0, 0)),
             'bottom': ((0, -480, 60), (1, 0, 0)), 'front': ((0, 60, 560), (0, 1, 0)), 'rear_iso': ((240, 200, -260), (0, 1, 0))}
    for nm, (eye, up) in views.items():
        try:
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.target = P3(0, 15, 60)
            cam.eye = P3(*eye)
            cam.upVector = adsk.core.Vector3D.create(*up)
            cam.isFitView = True
            vp.camera = cam
            try:
                vp.fit()
            except Exception:
                pass
            adsk.doEvents()
            vp.refresh()
            vp.saveAsImageFile(os.path.join(OUT, 'view_%s_%s.png' % (tag, nm)), 1500, 1000)
        except Exception:
            log('   (image %s failed: %s)' % (nm, traceback.format_exc().strip().splitlines()[-1]))


def main():
    os.makedirs(OUT, exist_ok=True)
    open(LOG, 'w').write('yubi_dm_build started %s\n' % time.strftime('%Y-%m-%d %H:%M:%S'))
    rec = json.load(open(os.path.join(SRC, 'recipe.json')))
    Pm = rec['params']
    doc = _app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(_app.activeProduct)
    log('Fusion %s ; new document created' % _app.version)
    try:
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
    except Exception:
        log('   (designType: %s)' % traceback.format_exc().strip().splitlines()[-1])
    # this is an assembly with internal components -> needs the "Hybrid" design intent (not "Part")
    try:
        log('   design intent before: %s' % design.designIntent)
        design.designIntent = adsk.fusion.DesignIntentTypes.HybridDesignIntentType
        log('   design intent after : %s' % design.designIntent)
    except Exception:
        log('   (designIntent not set: %s)' % traceback.format_exc().strip().splitlines()[-1])
    root = design.rootComponent

    try:
        up = design.userParameters
        for nm, val, cm in (('d_J7_to_finger_shafts', 98.5, 'J7 axis -> finger shaft axes'), ('motor_gear_offset', 29.986, '3rd gear / motor axis behind the right finger shaft'),
                            ('motor_lateral_offset', 15.9, 'motor axis from the gripper centre plane'), ('link_thickness', Pm['t_link'], 'LINK_J7 plate'),
                            ('gear_drop', Pm['gear_drop'], '3rd gear sits lower than the finger gears (passes under the UPPER PLATE skirt)')):
            up.add(nm, VI.createByReal(val * MM), 'mm', cm)
    except Exception:
        log('   (user parameters skipped: %s)' % traceback.format_exc().strip().splitlines()[-1])

    case_comp = hub_comp = link_comp = None
    hub_occ = link_occ = None
    cb = hb = lb = None

    # ---------------- 1. CASE_DM4310 : original CASE + timeline features ----------------
    log('[1] CASE_DM4310')
    try:
        occs = import_step(os.path.join(SRC, 'CASE_original_placed.step'), root)
        if occs:
            case_occ, case_comp = first_body_component(occs[0])
            try:
                occs[0].component.name = 'CASE_DM4310'
                case_comp.name = 'CASE_DM4310'
            except Exception:
                pass
        else:   # the importer put the body straight into the root component
            case_comp = root
        case_body = case_comp.bRepBodies.item(0)
        case_body.name = 'CASE_DM4310'
        log('   original CASE volume %.2f mm3' % (case_body.volume * 1000.0))
        cb = Builder(case_comp, case_body)
        cb.run(rec['parts']['CASE_DM4310'], 'CASE_DM4310')
    except Exception:
        log(traceback.format_exc())

    # ---------------- 2. MOTOR HUB ----------------
    log('[2] MOTOR HUB_DM4310')
    try:
        hub_occ, hub_comp = new_component(root, 'MOTOR HUB_DM4310')
        hb = Builder(hub_comp)
        hb.run(rec['parts']['MOTOR HUB_DM4310'], 'MOTOR HUB_DM4310')
        hb.body.name = 'MOTOR HUB_DM4310'
    except Exception:
        log(traceback.format_exc())

    # ---------------- 3. LINK_J7 ----------------
    log('[3] LINK_J7')
    try:
        link_occ, link_comp = new_component(root, 'LINK_J7')
        lb = Builder(link_comp)
        lb.run(rec['parts']['LINK_J7'], 'LINK_J7')
        lb.body.name = 'LINK_J7'
    except Exception:
        log(traceback.format_exc())

    # ---------------- 4. imports ----------------
    log('[4] imports')
    groups = {}
    for key, fn, nm in (('yubi', 'YUBI_kept_parts.step', 'YUBI_kept_parts (unchanged)'), ('std', 'added_standard_parts.step', 'added_standard_parts'),
                        ('motor', 'DM-J4310-2EC_placed.step', 'DM-J4310-2EC V1.1'), ('ctx', 'OpenArm2_wrist_context.step', 'OpenArm2.0 wrist (reference)')):
        try:
            oc = import_step(os.path.join(SRC, fn), root)
            groups[key] = oc
            if len(oc) == 1:
                oc[0].component.name = nm
        except Exception:
            log('   import failed: ' + fn)
            log(traceback.format_exc())

    # ---------------- 5. pose the hub (gear meshing phase) ----------------
    log('[5] hub pose')
    try:
        if hub_occ is not None:
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(Pm['gear_phase']), adsk.core.Vector3D.create(0, 1, 0), P3(Pm['Mx'], 0, Pm['Mz']))
            try:
                hub_occ.transform2 = m
            except Exception:
                hub_occ.transform = m
            if design.snapshots.hasPendingSnapshot:
                design.snapshots.add()
            log('   hub rotated %.1f deg about its axis (key lines up with the 3rd gear)' % Pm['gear_phase'])
    except Exception:
        log(traceback.format_exc())

    vp = _app.activeViewport
    snapshots(design, vp, 'assy')

    # ---------------- 6. interference ----------------
    log('[6] interference analysis (right-arm assembly incl. OpenArm wrist)')
    try:
        col = adsk.core.ObjectCollection.create()
        nb = 0
        for body in root.bRepBodies:
            if body.isSolid:
                col.add(body)
                nb += 1
        for occ in root.allOccurrences:
            for body in occ.bRepBodies:
                if body.isSolid:
                    col.add(body)
                    nb += 1
        inp = design.createInterferenceInput(col)
        inp.areCoincidentFacesIncluded = False
        res = design.analyzeInterference(inp)

        def nm(e):
            try:
                return (e.assemblyContext.component.name if e.assemblyContext else e.parentComponent.name) + '/' + e.name
            except Exception:
                return '?'
        rows = []
        for r in res:
            try:
                vol = r.interferenceBody.volume * 1000.0
            except Exception:
                vol = -1.0
            rows.append((vol, nm(r.entityOne), nm(r.entityTwo)))
        rows.sort(reverse=True)
        log('   bodies checked: %d ; interfering pairs: %d' % (nb, len(rows)))
        for vol, a, c in rows:
            log('     %9.3f mm3   %s   x   %s' % (vol, a, c))
    except Exception:
        log(traceback.format_exc())

    # ---------------- 7. left-arm mirrored parts ----------------
    log('[7] mirrored (left arm) parts')
    mirrored = []
    try:
        for comp, bld, nm in ((case_comp, cb, 'CASE_DM4310_L'), (link_comp, lb, 'LINK_J7_L')):
            if comp is None or bld is None or bld.body is None:
                continue
            ents = adsk.core.ObjectCollection.create()
            ents.add(bld.body)
            mi = comp.features.mirrorFeatures.createInput(ents, comp.yZConstructionPlane)
            mf = comp.features.mirrorFeatures.add(mi)
            mf.name = 'mirror for the left arm'
            mb = mf.bodies.item(0)
            mb.name = nm
            tocc, tcomp = new_component(root, nm + ' (mirror, left arm)')
            if tocc is not None:
                mb = mb.moveToComponent(tocc)
            mirrored.append((nm, mb, tocc))
            log('   %s : volume %.2f mm3 (mirror of the right-arm part about the centre plane X=0; hidden after export)' % (nm, mb.volume * 1000.0))
    except Exception:
        log(traceback.format_exc())

    # ---------------- 8. exports ----------------
    log('[8] exports')
    try:
        em = design.exportManager
        for bld, fn in ((cb, 'CASE_DM4310'), (hb, 'MOTOR_HUB_DM4310'), (lb, 'LINK_J7')):
            if bld is None or bld.body is None:
                continue
            try:
                so = em.createSTLExportOptions(bld.body, os.path.join(OUT, fn + '.stl'))
                so.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                em.execute(so)
                if bld.comp is not root:
                    em.execute(em.createSTEPExportOptions(os.path.join(OUT, fn + '.step'), bld.comp))
            except Exception:
                log('   export %s failed: %s' % (fn, traceback.format_exc().strip().splitlines()[-1]))
        for nm, mb, tocc in mirrored:      # exported while still visible (hidden bodies are left out of a STEP export)
            try:
                so = em.createSTLExportOptions(mb, os.path.join(OUT, nm + '.stl'))
                so.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                em.execute(so)
                if tocc is not None:
                    em.execute(em.createSTEPExportOptions(os.path.join(OUT, nm + '.step'), tocc.component))
            except Exception:
                log('   export %s failed: %s' % (nm, traceback.format_exc().strip().splitlines()[-1]))
            try:                           # the left-arm variants overlap the right-arm parts -> hide them in the assembly
                if tocc is not None:
                    tocc.isLightBulbOn = False
                else:
                    mb.isLightBulbOn = False
            except Exception:
                pass
        try:
            em.execute(em.createSTEPExportOptions(os.path.join(OUT, 'YUBI_Gripper_DM-J4310_OpenArm2_assembly.step'), root))
        except Exception:
            log('   assembly STEP failed: %s' % traceback.format_exc().strip().splitlines()[-1])
        try:
            em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT, 'YUBI_Gripper_DM-J4310_OpenArm2.f3d'), root))
        except Exception:
            log('   F3D failed: %s' % traceback.format_exc().strip().splitlines()[-1])
        log('   out/: ' + ', '.join(sorted(os.listdir(OUT))))
    except Exception:
        log(traceback.format_exc())

    # ---------------- 9. gear-train image (camera side hidden temporarily) ----------------
    try:
        hidden = []
        for occ in root.allOccurrences:
            n = occ.component.name
            if n.startswith('UPPER PLATE') or n.startswith('LINK_J7') or n.startswith('USB CAMERA') or n.startswith('FINGER ATTACHMENT') or n.startswith('FLAP') or n.startswith('OpenArm2.0'):
                if occ.isLightBulbOn:
                    occ.isLightBulbOn = False
                    hidden.append(occ)
        snapshots(design, vp, 'geartrain')
        for occ in hidden:
            occ.isLightBulbOn = True
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.target = P3(0, 15, 60)
        cam.eye = P3(-260, 230, 330)
        cam.upVector = adsk.core.Vector3D.create(0, 1, 0)
        cam.isFitView = True
        vp.camera = cam
    except Exception:
        log('   (gear-train image: %s)' % traceback.format_exc().strip().splitlines()[-1])

    try:
        root.name = 'YUBI_Gripper_DM-J4310_OpenArm2'
    except Exception:
        pass
    # The document is left unsaved: doc.saveAs() fails here (InternalValidationError), so save with File > Save.
    log('DONE %s' % time.strftime('%H:%M:%S'))


def run(context):
    try:
        main()
    except Exception:
        try:
            log('FATAL\n' + traceback.format_exc())
        except Exception:
            pass
