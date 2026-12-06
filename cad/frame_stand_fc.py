# Picture-frame backing with its easel stand, one printed piece. It replaces the original pressed-board backing and
# hinged stand of a cast picture frame (owner, 2026-12-05): the frame's turn buttons ("holders") pivot away to free the
# backing; the new backing drops into the same rebate and the stand is fixed in its swung-out position (no hinge).
#
# Owner's numbers (2026-12-05): frame 170 wide x 185 tall; backing 90 wide x 127 tall x 2.5 thick, centred in the frame;
# the stand's foot stops 90 mm from the bottom of the frame. The backing
# fills the 2.5 rebate, so its back face is flush with the frame's rear rim (BACK_RECESS 0). Agreed defaults (owner, same
# day, all on the sheet): the stand joins the backing 140 up from the frame's bottom edge, the frame leans back 15 deg.
# Revised (owner, 2026-12-05, r4): the foot is a cylinder lying across the table instead of a flat block on rubber pads
# (a round foot sits on the table whatever the lean, so the stand suits almost any frame; the pads are dropped), and
# the stand is cut down to save material: a strip along one side of the backing, half its width at the joint, tapering
# to a quarter at the foot, the foot a quarter long.
#
# Run (FreeCAD 1.x; APP = the FreeCAD AppImage):
#   ~/.claude/scripts/heavy-run.sh $APP freecadcmd $PWD/cad/frame_stand_fc.py
# Writes frame-stand.stl (as printed), frame-stand.step / -inplace.step, frame-stand.FCStd (the editable history: the
# Params sheet, sketches, pads and pockets, plus the baked print-ready solids), frame-stand-assembly.FCStd (in place
# with a stand-in frame and the table) and frame-stand-report.txt in ~/Documents/picture-frame-stand (FRAME_OUT); exits
# non-zero if a check fails. Needs the vt350 helpers (VT350_REPO, default ~/Code/vt350, at or after 3bb060f).
# Edit frame-stand.FCStd by hand (a cell, a sketch), then
#   FRAME_STAND_FROM=~/Documents/picture-frame-stand/frame-stand.FCStd <the run line above>
# checks, bakes and slices the edited body; the script's numbers follow the file's sheet.
#
# Model frame (the history's): X horizontal, away from the viewer (back); Y up, the table at Y = 0; Z across the frame,
# Z = 0 its centre. Origin: the frame's rear bottom edge, where it stands on the table. The backing's back face runs up
# from there at TILT from vertical. The backing is a profile in XY padded BACK_W along Z; the stand and its foot run
# along the backing's +Z side, flush with it.
# Print: on edge, the +Z side on the bed (the side the stand and foot are flush with), the backing's width up: no
# supports; the stand's tapered edge faces up and the foot stands as an upright cylinder. The print frame is the model
# frame turned half a turn about X (z -> -z, y -> -y) and moved +BACK_W/2 in Z.
# In place (the -inplace STEP, the assembly): X across, Y back, Z up, table at Z = 0.
import math
import os
import sys
import traceback

import FreeCAD as App
import Part
import Mesh

HERE = os.path.dirname(os.path.abspath(__file__))
VT350 = os.environ.get("VT350_REPO", os.path.expanduser("~/Code/vt350"))
sys.path.insert(0, os.path.join(VT350, "platform/freecad"))   # paramdoc, printchamfer, teardrop, floating, meshcheck

V = App.Vector
UP = V(0, 0, 1)            # print up, in the model frame too (the print frame is the model frame moved in Z)
OUT = os.environ.get("FRAME_OUT", os.path.expanduser("~/Documents/picture-frame-stand"))
os.makedirs(OUT, exist_ok=True)

# ---- parameters (mm, deg): the sheet's rows ------------------------------------------------
PARAMS = {
    "FRAME_W": (170.0, "frame outside width (owner; the stand-in only)"),
    "FRAME_H": (185.0, "frame outside height (owner)"),
    "BACK_W": (90.0, "backing width (owner)"),
    "BACK_H": (127.0, "backing height (owner), centred in the frame"),
    "BACK_T": (2.5, "backing thickness (owner)"),
    "BACK_RECESS": (0.0, "backing's back face in front of the frame's rear rim (owner: the backing fills the rebate)"),
    "TILT": (15.0, "frame's lean back from vertical, deg (agreed default)"),
    "HINGE_S": (140.0, "stand joins the backing this far up the back from the frame's bottom edge (agreed default)"),
    "FOOT_X": (90.0, "the foot touches the table this far behind the frame's bottom edge (owner)"),
    "STAND_T": (3.5, "stand plate thickness"),
    "STAND_START": (3.0, "stand plate runs on into the backing past the joint (kept under BACK_T / sin(angle))"),
    "FOOT_DIA": (10.0, "foot: a cylinder lying across, on the table (owner: a round foot, no pads)"),
}
FRAME_D = 17.0             # frame depth, rear rim to front (owner 2026-12-05); the stand-in frame only
FRAME_LIP = 8.0            # the frame's front lip over the picture: NOT measured, the stand-in only
PHOTO_T, ART_T = 0.4, 0.2  # the stand-in photo: its paper, and the shapes printed on it (proud, so they get a colour)
R_ROOT_IN, R_ROOT_OUT, R_FOOT_OUT, R_FOOT_IN = 6.0, 3.0, 2.0, 2.0    # baked blends at the joints

# Derived cells: sheet formulas, so a hand edit of any row above moves everything. FreeCAD's trig is in degrees.
DERIVED = {
    "BOT_S": "(FRAME_H - BACK_H) / 2",
    "TOP_S": "(FRAME_H + BACK_H) / 2",
    "BACK_ANG": "90 - TILT",
    "BACK_X0": "-BACK_RECESS * cos(TILT)",
    "BACK_Y0": "BACK_RECESS * sin(TILT)",
    "HINGE_X": "-BACK_RECESS * cos(TILT) + HINGE_S * sin(TILT)",
    "HINGE_Y": "BACK_RECESS * sin(TILT) + HINGE_S * cos(TILT)",
    "FOOT_R": "FOOT_DIA / 2",
    "STAND_ANG": "atan2(HINGE_Y - FOOT_DIA / 2; HINGE_X - FOOT_X)",
    "STAND_LEN": "sqrt((HINGE_X - FOOT_X) ^ 2 + (HINGE_Y - FOOT_DIA / 2) ^ 2)",
    # The stand is cut down to a tapered strip along one side of the backing (owner, 2026-12-05): half the backing's
    # width where it joins it, a quarter (the foot's length) at the foot. One side runs straight, flush with the
    # backing's side; the other tapers, so it faces up in print and never overhangs. The taper reaches FOOT_W one foot
    # diameter from the foot's axis, so inside the foot the strip is a little narrower than the foot and stays in it.
    "STAND_TOP_W": "BACK_W / 2",
    "FOOT_W": "BACK_W / 4",
    "STAND_TAPER": "(STAND_TOP_W - FOOT_W) / (STAND_LEN - FOOT_DIA)",
    "STAND_W0": "FOOT_W - STAND_TAPER * FOOT_DIA",
    "STAND_W1": "STAND_TOP_W + STAND_TAPER * STAND_START",
    "SIDE_Z": "BACK_W / 2",
}

# The model and this script: CC BY-NC 4.0 (owner 2026-12-05, the Printables licence; see cad/LICENSE). FreeCAD's own
# document fields say so in every FCStd written here (its default is "All rights reserved").
LICENSE = "CC-BY-NC-4.0"
LICENSE_URL = "https://creativecommons.org/licenses/by-nc/4.0/"
AUTHOR = "dvystrcil"

failures = []
REPORT = os.path.join(OUT, "frame-stand-report.txt")
open(REPORT, "w").close()


def say(msg):
    print(msg, flush=True)
    with open(REPORT, "a") as f:
        f.write(msg + "\n")


def check(ok, msg):
    say(("ok    " if ok else "FAIL  ") + msg)
    if not ok:
        failures.append(msg)


class G:
    """Every number, plain, read back from the sheet (so an edited file's numbers are the ones checked)."""


def read_sheet(sheet):
    for k in list(PARAMS) + list(DERIVED):
        setattr(G, k, float(sheet.get(k)))
    t = math.radians(G.TILT)
    G.d = V(math.sin(t), math.cos(t), 0)            # up the backing
    G.nb = V(math.cos(t), -math.sin(t), 0)          # out of its back face
    G.o = V(G.BACK_X0, G.BACK_Y0, 0)                # the back face's line passes here (s = 0: the frame's bottom)
    G.H = V(G.HINGE_X, G.HINGE_Y, 0)
    G.B = V(G.FOOT_X, G.FOOT_R, 0)                  # the foot's axis; the stand's outer face runs through it
    a = math.radians(G.STAND_ANG)
    G.e = V(math.cos(a), math.sin(a), 0)            # foot -> hinge, along the stand's outer face
    G.p = V(-math.sin(a), math.cos(a), 0)           # into the stand from its outer face (toward the frame)
    G.alpha = math.degrees(math.acos(max(-1, min(1, (-G.e).dot(-G.d)))))   # between backing (down) and stand (out)


def add_derived(sheet, start):
    for i, (k, f) in enumerate(DERIVED.items(), start=start):
        sheet.set(f"A{i}", k)
        sheet.set(f"B{i}", "=" + f)
        sheet.setAlias(f"B{i}", k)
        sheet.set(f"C{i}", "derived")


def bind_placement(sk, x, y, ang=None):
    sk.setExpression(".Placement.Base.x", f"Params.{x}")
    sk.setExpression(".Placement.Base.y", f"Params.{y}")
    if ang:
        sk.setExpression(".Placement.Rotation.Angle", f"Params.{ang}")


def polygon(body, name, support, pts):
    """A closed polygon (corners [(x, y)], numbers or Refs, counter-clockwise) in a sketch attached to `support`'s XZ
    plane (sketch x = its X, y = its Z): fully constrained, every corner placed by its distances from the origin.
    For an outline with a slanted edge, which pd.outline (orthogonal only) refuses."""
    import paramdoc as pd
    import Sketcher
    sk = body.newObject("Sketcher::SketchObject", name)
    sk.AttachmentSupport = [(support, "")]
    sk.MapMode = "ObjectXZ"
    q = [V(pd._v(x), pd._v(y), 0) for x, y in pts]
    n = len(q)
    lines = [sk.addGeometry(Part.LineSegment(q[i], q[(i + 1) % n]), False) for i in range(n)]
    for i in range(n):
        sk.addConstraint(Sketcher.Constraint("Coincident", lines[i], 2, lines[(i + 1) % n], 1))
    for i, (x, y) in enumerate(pts):
        pd._distance(sk, "DistanceX", lines[i], 1, x, f"{name}_p{i}_x")
        pd._distance(sk, "DistanceY", lines[i], 1, y, f"{name}_p{i}_y")
    return sk


def build(doc):
    """The sheet, sketches and features; -> the Body."""
    import paramdoc as pd
    P = pd.params(doc, PARAMS)
    sheet = P.sheet
    add_derived(sheet, len(PARAMS) + 1)
    doc.recompute()
    read_sheet(sheet)
    R = lambda k: pd.Ref(getattr(G, k), f"Params.{k}")
    body = doc.addObject("PartDesign::Body", "FrameStand")
    back_frame = pd.frame(G.o, G.d, V(-G.nb.x, -G.nb.y, 0))      # sketch x up the backing, y toward the front
    # the backing: its back face on the sketch's x axis, BACK_T toward the front
    bk = pd.outline(body, "Backing", back_frame, [
        ((R("BOT_S"), 0.0), None), ((R("TOP_S"), 0.0), None), ((R("TOP_S"), P.BACK_T), None), ((R("BOT_S"), P.BACK_T), None)])
    bind_placement(bk, "BACK_X0", "BACK_Y0", "BACK_ANG")
    pd.pad(body, bk, P.BACK_W, symmetric=True, name="Backing_pad")
    # the stand's axes: origin on the foot's axis, X along the stand's outer face toward the joint, Z across
    ax = body.newObject("PartDesign::CoordinateSystem", "Stand_axes")
    ax.MapMode = "Deactivated"
    ax.Placement = App.Placement(G.B, App.Rotation(UP, G.STAND_ANG))
    bind_placement(ax, "FOOT_X", "FOOT_R", "STAND_ANG")
    ax.Visibility = False
    # the stand: a tapered strip in its outer face's plane (sketch x along the stand, y across = model Z), from the
    # foot's axis up to the backing and STAND_START on into it; padded STAND_T inward
    zs = R("SIDE_Z")
    end = R("STAND_LEN") + P.STAND_START
    st = polygon(body, "Stand", ax, [(0.0, zs), (0.0, zs - R("STAND_W0")), (end, zs - R("STAND_W1")), (end, zs)])
    pd.pad(body, st, P.STAND_T, reversed=True, name="Stand_pad")
    # the foot: a cylinder across, on the table, FOOT_W long from the backing's side face
    xy = pd.frame(V(0, 0, G.SIDE_Z - G.FOOT_W), V(1, 0, 0), V(0, 1, 0))
    ft = pd.circles(body, "Foot", xy, [(P.FOOT_X, R("FOOT_R"))], R("FOOT_R"))
    ft.setExpression(".Placement.Base.z", "Params.SIDE_Z - Params.FOOT_W")
    pd.pad(body, ft, R("FOOT_W"), name="Foot_pad")
    # whatever of the stand pokes through the backing's front face goes: the front stays one flat face
    tr = pd.outline(body, "Front_trim", back_frame, [
        ((-20.0, P.BACK_T), None), ((P.FRAME_H + 20.0, P.BACK_T), None),
        ((P.FRAME_H + 20.0, P.BACK_T + 60.0), None), ((-20.0, P.BACK_T + 60.0), None)])
    bind_placement(tr, "BACK_X0", "BACK_Y0", "BACK_ANG")
    pd.pocket(body, tr, name="Front_trim")
    doc.recompute()
    return body


def licence(doc):
    """Our licence on a document, before it is saved."""
    doc.License = LICENSE
    doc.LicenseURL = LICENSE_URL
    doc.CreatedBy = AUTHOR


def check_saved_licence(path):
    """The licence as the saved file states it (Document.xml), not as the document in memory holds it."""
    import re
    import zipfile
    xml = zipfile.ZipFile(path).read("Document.xml").decode()
    got = {k: (re.search(rf'<Property name="{k}" type="App::PropertyString"[^>]*>\s*<String value="([^"]*)"', xml) or [None, None])[1]
           for k in ("License", "LicenseURL", "CreatedBy")}
    check(got == {"License": LICENSE, "LicenseURL": LICENSE_URL, "CreatedBy": AUTHOR},
          f"{os.path.basename(path)}: Document.xml states {got}")


def check_history(body, sheet):
    sk = [o for o in body.Group if o.isDerivedFrom("Sketcher::SketchObject")]
    bad = [o.Label for o in sk if not o.FullyConstrained or list(o.ConflictingConstraints) or list(o.RedundantConstraints)]
    check(not bad, f"history: every sketch fully constrained, no conflicts ({bad or len(sk)})")
    broken = [o.Label for o in body.Group if "Invalid" in o.State or "Error" in o.State]
    check(not broken, f"history: every feature recomputes ({broken or len(body.Group)} objects)")
    doc = body.Document
    angs = {o.Label: round(o.Placement.Rotation.Angle * (1 if o.Placement.Rotation.Axis.z > 0 else -1) * 180 / math.pi, 4)
            for o in sk + [doc.getObject("Stand_axes")]}
    stand_x = doc.getObject("Stand").Placement.Rotation.multVec(V(1, 0, 0))
    check((stand_x - G.e).Length < 1e-6, f"history: the stand's sketch runs along the stand ({stand_x})")
    check(abs(angs["Backing"] - G.BACK_ANG) < 1e-3 and abs(angs["Stand_axes"] - G.STAND_ANG) < 1e-3,
          f"history: sketch angles follow the sheet (backing {angs['Backing']} = {G.BACK_ANG:.4f}, stand {angs['Stand_axes']} = {G.STAND_ANG:.4f})")


def hinge_edit_test(doc, body, sheet):
    """What a hand edit does: change the lean and the joint height, recompute, check the body still is one valid solid
    whose stand lands on the foot; then put the numbers back."""
    old = {k: float(sheet.get(k)) for k in ("TILT", "HINGE_S")}
    sheet.set(sheet.getCellFromAlias("TILT"), "20")
    sheet.set(sheet.getCellFromAlias("HINGE_S"), "125")
    doc.recompute()
    sh = body.Shape
    st = doc.getObject("Stand_axes")
    ok = sh.isValid() and len(sh.Solids) == 1 and abs(st.Placement.Rotation.Angle * 180 / math.pi - float(sheet.get("STAND_ANG"))) < 1e-3
    hx = float(sheet.get("HINGE_X")); hy = float(sheet.get("HINGE_Y"))
    hit = sh.distToShape(Part.Vertex(V(hx, hy, 0)))[0] < 1e-3
    check(ok and hit, f"history edit: TILT 20, HINGE_S 125 rebuilds one valid solid, the stand on the new joint ({sh.Volume:.0f} mm3)")
    for k, v in old.items():
        sheet.set(sheet.getCellFromAlias(k), repr(v))
    doc.recompute()


def line_x(p0, d0, p1, d1):
    """intersection of two lines in XY (point, direction)"""
    den = d0.x * d1.y - d0.y * d1.x
    t = ((p1.x - p0.x) * d1.y - (p1.y - p0.y) * d1.x) / den
    return p0 + d0 * t


def z_edge_at(sh, pt, tol=0.05):
    """the edges along Z (full width) whose XY sits at pt"""
    out = []
    for e in sh.Edges:
        if not isinstance(e.Curve, Part.Line):
            continue
        a, b = e.Vertexes[0].Point, e.Vertexes[-1].Point
        if abs(a.x - b.x) < 1e-6 and abs(a.y - b.y) < 1e-6 and abs(a.x - pt.x) < tol and abs(a.y - pt.y) < tol:
            out.append(e)
    return out


def bake(shape):
    """Blends at the joints (model frame)."""
    root_in = line_x(G.o, G.d, G.B + G.p * G.STAND_T, G.e)           # stand's inner face on the backing's back face
    foot_out = G.B + G.e * G.FOOT_R                                   # stand's outer face (through the axis) on the foot
    foot_in = G.B + G.p * G.STAND_T + G.e * math.sqrt(G.FOOT_R ** 2 - G.STAND_T ** 2)   # its inner face on the foot
    sh = shape
    for name, pt, r in (("root inside", root_in, R_ROOT_IN), ("root outside", G.H, R_ROOT_OUT),
                        ("foot outside", foot_out, R_FOOT_OUT), ("foot inside", foot_in, R_FOOT_IN)):
        es = z_edge_at(sh, pt)
        if len(es) != 1:
            check(False, f"blend {name}: {len(es)} edges at ({pt.x:.2f}, {pt.y:.2f}), wanted 1")
            continue
        try:
            f = sh.makeFillet(r, es)
            ok = f.isValid() and len(f.Solids) == 1
        except Exception as ex:
            ok, f = False, None
            say(f"  {name}: {ex}")
        check(ok, f"blend {name}: R{r:g} at ({pt.x:.2f}, {pt.y:.2f})")
        if ok:
            sh = f
    return sh.removeSplitter()


TO_PRINT = lambda: App.Placement(V(0, 0, G.BACK_W / 2), App.Rotation(V(1, 0, 0), 180))
# model -> in place: X across = model Z, Y back = model X, Z up = model Y
TO_WORLD = App.Placement(App.Matrix(0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1))


def moved(sh, pl):
    s = sh.copy()
    s.transformShape(pl.toMatrix())
    return s


def photo():
    """The stand-in photo (model frame): a dark blue print the size of the backing, in front of it, with coloured
    shapes on its face inside the frame's window. -> [(label, shape, rgb)]"""
    rot = App.Placement(G.o, App.Rotation(UP, G.BACK_ANG))       # x up the backing, y toward the front, z across
    y0 = G.BACK_T                                                # the photo's back, on the backing's front
    y1 = y0 + PHOTO_T
    out = [("Photo (stand-in)", Part.makeBox(G.BACK_H, PHOTO_T, G.BACK_W, V(G.BOT_S, y0, -G.BACK_W / 2)),
            (0.04, 0.07, 0.30))]
    mid = (G.BOT_S + G.TOP_S) / 2
    def disc(s, z, r):
        return Part.makeCylinder(r, ART_T, V(s, y1, z), V(0, 1, 0))
    def poly(pts):
        w = Part.makePolygon([V(s, y1, z) for s, z in pts + pts[:1]])
        return Part.Face(w).extrude(V(0, ART_T, 0))
    shapes = [
        ("Sun (orange disc)", disc(mid + 30, 16, 13), (0.96, 0.50, 0.10)),
        ("Triangle (yellow)", poly([(mid - 40, -30), (mid - 40, 4), (mid - 8, -13)]), (0.98, 0.85, 0.15)),
        ("Square (red)", poly([(mid - 16, 6), (mid - 16, 30), (mid + 8, 30), (mid + 8, 6)]), (0.85, 0.12, 0.15)),
        ("Dot (teal)", disc(mid - 30, 22, 7), (0.10, 0.75, 0.70)),
        ("Diamond (magenta)", poly([(mid + 4, -22), (mid + 16, -10), (mid + 28, -22), (mid + 16, -34)]), (0.85, 0.20, 0.65)),
        ("Dot (white)", disc(mid + 44, -26, 4), (0.95, 0.95, 0.92)),
    ]
    return [(l, moved(sh, rot), c) for l, sh, c in out + shapes]


def stand_in_frame():
    """The frame (model frame), a plain stand-in: outside FRAME_W x FRAME_H, its rear rim on the backing's back plane,
    FRAME_D deep (owner), a rebate for the backing and the photo, the front lip FRAME_LIP (a guess) round the window."""
    rot = App.Placement(G.o, App.Rotation(UP, G.BACK_ANG))       # x up the backing, y toward the front
    outer = Part.makeBox(G.FRAME_H, FRAME_D, G.FRAME_W, V(0, 0, -G.FRAME_W / 2))
    win = Part.makeBox(G.BACK_H, G.BACK_T + PHOTO_T + ART_T + 0.01, G.BACK_W, V(G.BOT_S, -0.01, -G.BACK_W / 2))
    open_ = Part.makeBox(G.BACK_H - 2 * FRAME_LIP, FRAME_D + 1, G.BACK_W - 2 * FRAME_LIP,
                         V(G.BOT_S + FRAME_LIP, 0, -G.BACK_W / 2 + FRAME_LIP))
    return moved(outer.cut(win).cut(open_), rot)


try:
    import paramdoc  # noqa: F401
    import printchamfer as pc
    import teardrop as td
    import floating
    import meshcheck

    prof = td.profile(os.path.join(VT350, "cad/data/print-profile.json"))
    chp = pc.profile(os.path.join(VT350, "cad/data/print-profile.json"))

    FROM = os.environ.get("FRAME_STAND_FROM")
    if FROM:
        doc = App.openDocument(FROM)
        doc.recompute()
        body, sheet = doc.getObject("FrameStand"), doc.getObject("Params")
        read_sheet(sheet)
        say(f"history: {FROM} (edited by hand), recomputed; " +
            ", ".join(f"{k} {getattr(G, k):g}" for k in PARAMS if abs(getattr(G, k) - PARAMS[k][0]) > 1e-9) or "no sheet changes")
    else:
        doc = App.newDocument("frame_stand")
        body = build(doc)
        sheet = doc.getObject("Params")
        hinge_edit_test(doc, body, sheet)
        read_sheet(sheet)
    check_history(body, sheet)
    say(f"geometry: backing {G.BACK_W:g} x {G.BACK_H:g} x {G.BACK_T:g}, {G.BOT_S:g}..{G.TOP_S:g} up the frame's back; "
        f"stand joins at {G.HINGE_S:g}, {G.STAND_LEN:.1f} long to the foot's axis, {G.alpha:.1f} deg off the backing, "
        f"{G.STAND_ANG - 180 + 180:.1f} deg from the table's +X; frame lean {G.TILT:g}")
    check(G.STAND_T < G.FOOT_R, f"the stand's end lies inside the foot (STAND_T {G.STAND_T} < foot radius {G.FOOT_R})")
    check(G.STAND_START * math.sin(math.radians(G.alpha)) < G.BACK_T,
          f"stand's buried end stays inside the backing ({G.STAND_START * math.sin(math.radians(G.alpha)):.2f} < {G.BACK_T})")

    raw = body.Shape.copy()
    m = bake(raw)
    check(m.isValid() and len(m.Solids) == 1, f"one valid solid ({m.Volume / 1000:.1f} cm3)")

    # --- what it has to be, measured on the solid (model frame) ---
    # the backing's front face: one flat face, the whole backing, BACK_T in front of the back face
    nf = V(-G.nb.x, -G.nb.y, 0)
    fronts = [f for f in m.Faces if isinstance(f.Surface, Part.Plane) and f.normalAt(0, 0).dot(nf) > 0.9999
              and abs((f.CenterOfMass - G.o).dot(nf) - G.BACK_T) < 0.01]
    area = sum(f.Area for f in fronts)
    check(len(fronts) == 1 and abs(area - G.BACK_W * G.BACK_H) < 0.01 * G.BACK_W * G.BACK_H,
          f"backing front: one flat face {area:.0f} mm2 (of {G.BACK_W * G.BACK_H:.0f}), {G.BACK_T} in front of the back")
    # nothing in front of the back plane but the backing: the frame owns that space
    big = 400
    front_half = moved(Part.makeBox(big, big, big, V(-big / 2, 0, -big / 2)),
                       App.Placement(G.o, App.Rotation(UP, G.BACK_ANG)))      # y >= 0: in front of the back face
    ahead = m.common(front_half)
    bb = ahead.BoundBox
    slab = Part.makeBox(G.BACK_H, G.BACK_T, G.BACK_W, V(G.BOT_S, 0, -G.BACK_W / 2))
    slab = moved(slab, App.Placement(G.o, App.Rotation(UP, G.BACK_ANG)))
    extra = ahead.cut(slab).Volume
    check(extra < 0.5, f"nothing but the backing in front of its back face (extra {extra:.3f} mm3)")
    check(abs(ahead.Volume - G.BACK_W * G.BACK_H * G.BACK_T) < 0.02 * G.BACK_W * G.BACK_H * G.BACK_T,
          f"backing slab volume {ahead.Volume:.0f} (~{G.BACK_W * G.BACK_H * G.BACK_T:.0f} less its chamfers)")
    # the foot: a cylinder across, touching the table along X = FOOT_X, FOOT_W long from the backing's +Z side
    lo = m.optimalBoundingBox()
    check(abs(lo.YMin) < 1e-3 and abs(lo.ZMax - G.SIDE_Z) < 1e-3,
          f"lowest point {lo.YMin:.3f}: the foot on the table; the +Z side (flush) at {lo.ZMax:.3f}")
    low = m.section(Part.makeLine(V(G.FOOT_X, 0.5, -G.BACK_W), V(G.FOOT_X, 0.5, G.BACK_W)))
    zs = sorted(v.Point.z for v in low.Vertexes)
    check(len(zs) == 2 and abs(zs[1] - G.SIDE_Z) < 1e-3 and abs(zs[1] - zs[0] - G.FOOT_W) < 1e-3,
          f"foot on the table at X {G.FOOT_X:g}: {zs[1] - zs[0] if len(zs) == 2 else zs} long (BACK_W / 4 = {G.FOOT_W:g})")
    feet = [f for f in m.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - G.FOOT_R) < 1e-6
            and abs(f.Surface.Axis.z) > 0.9999]
    check(feet and all(V(f.Surface.Center.x - G.FOOT_X, f.Surface.Center.y - G.FOOT_R, 0).Length < 1e-6 for f in feet),
          f"foot: dia {G.FOOT_DIA:g} cylinder, axis at ({G.FOOT_X:g}, {G.FOOT_R:g}) across ({len(feet)} faces)")
    # the stand's width: half the backing's at the joint, tapering to the foot's; flush with the +Z side all the way
    for d, want in ((G.STAND_LEN - 15, G.FOOT_W + G.STAND_TAPER * (G.STAND_LEN - 15 - G.FOOT_DIA)),
                    (G.STAND_LEN / 2, G.FOOT_W + G.STAND_TAPER * (G.STAND_LEN / 2 - G.FOOT_DIA))):
        c = G.B + G.e * d + G.p * (G.STAND_T / 2)
        sec = m.section(Part.makeLine(V(c.x, c.y, -G.BACK_W), V(c.x, c.y, G.BACK_W)))
        zs = sorted(v.Point.z for v in sec.Vertexes)
        check(len(zs) == 2 and abs(zs[1] - G.SIDE_Z) < 1e-3 and abs(zs[1] - zs[0] - want) < 1e-3,
              f"stand {d:.0f} up from the foot's axis: {zs[1] - zs[0] if len(zs) == 2 else zs} wide (want {want:.2f}), "
              f"flush with the side")
    say(f"stand: {G.STAND_TOP_W:g} wide at the joint (BACK_W / 2), {G.FOOT_W:g} at the foot (BACK_W / 4)")
    # the frame stands on its rear bottom edge (origin) and the foot: centre of support check for the stand-in frame
    check(m.BoundBox.XMax < 200 and m.BoundBox.YMax < G.FRAME_H, f"part inside the frame's outline seen from the side "
          f"(X {m.BoundBox.XMin:.1f}..{m.BoundBox.XMax:.1f}, Y {m.BoundBox.YMin:.1f}..{m.BoundBox.YMax:.1f})")

    # --- print preparation (print frame) ---
    p = moved(m, TO_PRINT())
    bbp = p.optimalBoundingBox()
    check(abs(bbp.ZMin) < 1e-3 and abs(bbp.ZMax - G.BACK_W) < 1e-3, f"print frame: on edge, z {bbp.ZMin:.3f}..{bbp.ZMax:.3f}")
    p, rep = td.teardrop(p, UP, **prof)
    say("teardrops: " + (", ".join(f"{b['kind']}/{b['action']} r{b['r']:.2f}" for b in rep) or "none"))
    p, info = pc.chamfer(p, UP, chp["bottom"], chp["top"], chp["step"])
    check(p.isValid() and len(p.Solids) == 1 and p.BoundBox.ZMin > -1e-6,
          f"print chamfers ({info['bottom']} bottom, {info['top']} top, failed {info.get('failed')}, skipped {info.get('skipped')})")
    left = td.missing(p, UP, **prof)
    check(not left, f"every bore that bridges has its point ({len(left)} without)")
    bbp = p.BoundBox
    check(bbp.XLength < 215 and bbp.YLength < 215, f"fits the bed: {bbp.XLength:.1f} x {bbp.YLength:.1f} x {bbp.ZLength:.1f}")
    printed = p
    m_final = moved(p, TO_PRINT().inverse())
    inplace = moved(m_final, TO_WORLD)

    # --- files ---
    stl = os.path.join(OUT, "frame-stand.stl")
    mm, setting, r, tried = meshcheck.clean_mesh(printed, stl)
    check(r["ok"], f"STL closed, manifold, not self-intersecting at {setting} ({meshcheck.report_text(r)})")
    if not r["ok"]:
        for f in meshcheck.folded_faces(printed):
            say(f"  folded face: {f}")
    fl = floating.floating_starts(*floating.stl_triangles(stl), tol=0.01)
    check(not fl, f"no region starts in mid-air ({fl})")
    hang = floating.hanging_edges(printed, printed.BoundBox.ZMin)
    check(not hang, f"no edge hung between two supports ({hang})")
    for name, solid, label in (("frame-stand.step", printed, "as printed: on edge, profile on the bed"),
                               ("frame-stand-inplace.step", inplace, "in place: X across, Y back, Z up, table at 0")):
        o = doc.getObject("Baked_" + name.split(".")[0].replace("-", "_")) or doc.addObject(
            "Part::Feature", "Baked_" + name.split(".")[0].replace("-", "_"))
        o.Shape = solid
        o.Label = f"Frame stand, print-ready ({label}; baked by frame_stand_fc.py)"
        o.Visibility = False
        Part.export([o], os.path.join(OUT, name))
        back = Part.read(os.path.join(OUT, name))
        check(back.isValid() and abs(back.Volume - solid.Volume) < 0.01 * solid.Volume,
              f"{name} reads back valid, volume {back.Volume:.0f} ({solid.Volume:.0f})")
    doc.recompute()
    if FROM:
        say(f"{FROM} left as it is (its baked solids not refreshed)")
    else:
        licence(doc)
        doc.saveAs(os.path.join(OUT, "frame-stand.FCStd"))
        check_saved_licence(os.path.join(OUT, "frame-stand.FCStd"))
        say("frame-stand.FCStd: the history (Params sheet, sketches, pads, pockets) + the baked solids")

    # --- the assembly, in place ---
    frame = moved(stand_in_frame(), TO_WORLD)
    clash = frame.common(inplace).Volume
    check(clash < 0.5, f"part clear of the stand-in frame ({clash:.3f} mm3; frame {FRAME_D} deep, owner)")
    table = Part.makeBox(300, 300, 3, V(-150, -100, -3))
    on_table = inplace.distToShape(table)[0]
    check(on_table < 1e-3 and inplace.common(table).Volume < 0.01, f"the foot rests on the table ({on_table:.4f} gap)")
    # one-sided stand: it stands on the frame's rear bottom edge and the foot; the frame's centre of mass (it outweighs
    # the print) must lie inside that outline seen from above, with room to spare sideways
    cm = frame.Solids[0].CenterOfMass if len(frame.Solids) == 1 else None
    check(cm is not None, f"stand-in frame is one solid ({len(frame.Solids)})")
    poly = [(-G.FRAME_W / 2, 0.0), (G.FRAME_W / 2, 0.0), (G.SIDE_Z, G.FOOT_X), (G.SIDE_Z - G.FOOT_W, G.FOOT_X)]
    margin = min(((bx - ax_) * (cm.y - ay) - (by - ay) * (cm.x - ax_)) / math.hypot(bx - ax_, by - ay)
                 for (ax_, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]))
    check(margin > 10, f"stable: the frame's centre of mass ({cm.x:.1f}, {cm.y:.1f}) is {margin:.1f} inside the outline "
          f"of the frame's bottom edge and the foot")
    art = [(l, moved(sh, TO_WORLD), c) for l, sh, c in photo()]
    pic_clash = sum(frame.common(sh).Volume + inplace.common(sh).Volume for _, sh, _ in art)
    check(pic_clash < 0.01, f"photo in front of the backing, inside the frame's rebate ({pic_clash:.3f} mm3 overlap)")
    seen = [l for l, sh, _ in art[1:] if sh.common(moved(Part.makeBox(G.BACK_H - 2 * FRAME_LIP, 40, G.BACK_W - 2 * FRAME_LIP,
            V(G.BOT_S + FRAME_LIP, 0, -G.BACK_W / 2 + FRAME_LIP)), TO_WORLD.multiply(App.Placement(G.o, App.Rotation(UP, G.BACK_ANG))))).Volume
            < sh.Volume - 1e-6]
    check(not seen, f"every shape on the photo inside the frame's window ({seen or 'all'})")
    # The assembly is the build guide fc-viewer shows (owner's convention, as kbmount_fc.py): one group per step in the
    # order it goes together, the stand-ins in their own group, a BOM line on everything to print or buy, and an
    # ExplodeDirection (document frame, mm at the full slider) where the radial explode would be wrong.
    adoc = App.newDocument("frame_stand_assembly")
    objs = {}

    def feature(label, sh, rgb, name):
        o = adoc.addObject("Part::Feature", name)
        o.Label = label
        o.Shape = sh
        o.addProperty("App::PropertyString", "WantColour", "Look", "r g b, 0..1")
        o.WantColour = " ".join(f"{v:g}" for v in rgb)
        objs[label] = o
        return o

    def group(label, members, name):
        g = adoc.addObject("App::DocumentObjectGroup", name)
        g.Label = label
        for m in members:
            g.addObject(m)
        return g

    def prop(o, name, kind, grp, doc_, value):
        if name not in o.PropertiesList:
            o.addProperty(kind, name, grp, doc_)
        setattr(o, name, value)

    def bom(o, text):
        prop(o, "BOM", "App::PropertyString", "Parts list", "the parts-list line this part counts under", text)

    def move(o, v):
        prop(o, "ExplodeDirection", "App::PropertyVector", "Explode",
             "fc-viewer: the exploded view moves this along the vector (mm at the full slider)", v)

    frame_o = feature("Frame (owner's: 170 x 185 outside, 17 deep; lip guessed)", frame, (0.62, 0.63, 0.64), "Frame")
    photo_os = [feature(l, sh, c, f"Photo{i:02d}") for i, (l, sh, c) in enumerate(art)]
    table_o = feature("Table", table, (0.45, 0.30, 0.18), "Table")
    part_o = feature("Backing + stand (printed)", inplace, (0.03, 0.03, 0.03), "BackingStand")
    photo_g = group("Photo (stand-in: shapes on dark blue)", photo_os, "PhotoGroup")
    stand_g = group("Stand-ins, not parts", [frame_o, photo_g, table_o], "StandIns")
    back_g = group("1. Backing + stand: into the rebate behind the photo, turn the holders back over it",
                   [part_o], "Step1")
    top = group("Picture frame on its printed stand", [stand_g, back_g], "Assembly")
    bom(part_o, "Backing + stand, printed: frame-stand.stl")
    zero = V(0, 0, 0)
    for o in adoc.Objects:
        move(o, zero)                                     # everything stays put unless told otherwise below
    out_back = TO_WORLD.Rotation.multVec(G.nb)            # out of the backing's back face, in the document frame
    lift = out_back * 70 + V(0, 0, 20)                    # the backing comes out of the rebate, lifted clear of the table
    move(back_g, lift)
    # at the full slider: the parts apart from each other and from the stand-ins
    off = {part_o: lift}
    moved_ = {o: o.Shape.translated(v) for o, v in off.items()}
    others = [frame_o, table_o] + photo_os
    ps = list(moved_)
    clash = [(a_.Label, b_.Label) for i, a_ in enumerate(ps) for b_ in ps[i + 1:] + others
             if moved_[a_].common(moved_.get(b_, b_.Shape)).Volume > 0.01]
    check(not clash, f"explode: at the full slider nothing overlaps ({clash or 'clear'})")
    plist = [f"{n} x {k}" for k, n in sorted(__import__("collections").Counter(
        o.BOM for o in adoc.Objects if getattr(o, "BOM", "")).items())]
    with open(os.path.join(OUT, "frame-stand-parts.txt"), "w") as f:
        f.write("\n".join(plist) + "\n")
    say("parts list: " + "; ".join(plist))
    adoc.recompute()
    if App.GuiUp:
        App.Gui.updateGui()
        for o in adoc.Objects:
            if not hasattr(o, "WantColour"):
                continue
            mat = App.Material()
            r, g, b = (float(v) for v in o.WantColour.split())
            mat.DiffuseColor = (r, g, b, 0.0)
            o.ViewObject.ShapeAppearance = [mat]
        say(f"assembly: {len(adoc.Objects)} objects coloured (GUI run)")
    else:
        say("assembly: headless run, no colours (run under xvfb-run for them)")
    licence(adoc)
    adoc.saveAs(os.path.join(OUT, "frame-stand-assembly.FCStd"))
    check_saved_licence(os.path.join(OUT, "frame-stand-assembly.FCStd"))
    Part.export([o for o in adoc.Objects if o.TypeId == "Part::Feature"], os.path.join(OUT, "frame-stand-assembly.step"))
    say(f"as printed {bbp.XLength:.1f} x {bbp.YLength:.1f} x {bbp.ZLength:.1f} mm, {printed.Volume / 1000:.1f} cm3")
except Exception:
    say("FAIL  exception:\n" + traceback.format_exc())
    failures.append("exception")

say("OK" if not failures else f"FAILED: {len(failures)} check(s)")
sys.stdout.flush()
os._exit(0 if not failures else 1)
