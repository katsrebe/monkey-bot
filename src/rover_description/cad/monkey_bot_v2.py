# Monkey Bot V2 - draft 2 (FreeCAD Python)
# Units: mm. Axes: +X forward, +Y left, +Z up, ground at Z = 0.
# Idea: an "ant" rover. Two horizontal mandible jaws at the front grip the banana
# from the left and right sides. A parallelogram neck (one motor) lifts the jaws
# while keeping them level, and the robot carries the banana in its jaws to the
# banana zone. No arm, nothing on its back.
# Every moving part is built in its own joint frame, so each one can become a URDF link.
import json, math, os
import FreeCAD as App
import Part
from FreeCAD import Vector as V, Placement, Rotation

OUT = os.environ.get("MB_OUT", os.path.dirname(os.path.abspath(__file__)))

P = dict(
    # big lug wheels (4-wheel skid steer)
    wheel_tip_r=130, wheel_core_r=106, lug_count=10, lug_r=22, wheel_wid=80,
    wheelbase=340, wheel_gap=12,
    # body: rounded tub between the wheels + long top plank that reaches the neck pivot
    body_len=460, body_wid=220, body_hgt=110, body_clear=90, body_round=30,
    plank_len=560, plank_wid=170, plank_thk=18, plank_front=300,
    # eye head (rear, on the plank)
    head_r=62, head_h=190, head_x=-150, eye_r=30,
    # lidar on a short mast on the plank: scan plane above the wheels (260) and below the
    # lowest obstacles in the banana field (rock 350), so it sees fence, rocks and crates
    lidar_x=100, lidar_scan_z=295, lidar_r=38,
    # parallelogram neck: lower side bars + upper centre bar, both pivot at the plank's nose
    neck_dx=90, bar_h=30, par_off=50, boss_r=26, jaw_z=22,  # jaw_z = jaw centre height when lowered
    lift_deg=35,                                             # how far the neck lifts to carry
    # mandible jaws: horizontal, pins left and right on the jaw base plate
    pin_dx=25, pin_y=55, jaw_len=170, tip_y=31, jaw_R=120, jaw_t=18, jaw_h=40, open_deg=30,
    # banana prop
    banana_R=160, banana_span=60, banana_r=17,
)
p = P
axle_z = p["wheel_tip_r"]
body_z0 = p["body_clear"]
body_z1 = body_z0 + p["body_hgt"]
plank_z1 = body_z1 + p["plank_thk"]
wheel_y = p["body_wid"] / 2 + p["wheel_gap"] + p["wheel_wid"] / 2
S = V(p["plank_front"], 0, body_z1 + p["plank_thk"] / 2)        # neck pivot (sketch's circle)
JAW_DZ = -(7 + 2 + p["jaw_h"] / 2)                               # jaw centre below the wrist pivot K
K_rel = V(p["neck_dx"], 0, p["jaw_z"] - JAW_DZ - S.z)           # wrist pivot K relative to S, lowered
S_up = S + V(0, 0, p["par_off"])                                 # upper bar pivot on the body
neck_len = K_rel.Length
NECK_ANG = math.degrees(math.atan2(-K_rel.z, K_rel.x))           # bars point this far below horizontal


def bake(shape):
    t = shape.copy()
    m = t.Placement.toMatrix()
    t.Placement = App.Placement()
    t.transformShape(m, True)
    return t


def fillet(shape, r, edges=None):
    try:
        return shape.makeFillet(r, edges if edges is not None else shape.Edges)
    except Exception:
        return shape


def y_axis(shape):
    s = shape.copy()
    s.rotate(V(0, 0, 0), V(1, 0, 0), 90)
    return bake(s)


# ---------------- parts, each in its own frame ----------------
def make_body():  # frame: base_link, centre of body at axle height
    tub = Part.makeBox(p["body_len"], p["body_wid"], p["body_hgt"],
                       V(-p["body_len"] / 2, -p["body_wid"] / 2, body_z0 - axle_z))
    tub = fillet(tub, p["body_round"])
    x0 = p["plank_front"] - p["plank_len"]
    plank = Part.makeBox(p["plank_len"] - p["boss_r"] + 4, p["plank_wid"], p["plank_thk"],
                         V(x0, -p["plank_wid"] / 2, body_z1 - axle_z))
    plank = fillet(plank, 7)
    # pivot nose (the circle in the sketch): boss for the lower bars + cheeks for the upper bar
    sx, sz = S.x, S.z - axle_z
    boss = y_axis(Part.makeCylinder(p["boss_r"], 40, V(sx, sz, -20)))
    boss = bake(boss)
    cheeks = []
    for s in (1, -1):
        c = Part.makeBox(46, 11, p["par_off"] + 14, V(sx - 30, 9 if s > 0 else -20, sz))
        cheeks.append(fillet(c, 4))
    up = [bake(y_axis(Part.makeCylinder(15, 11, V(sx, sz + p["par_off"], -20 if s > 0 else 9))))
          for s in (1, -1)]
    return bake(tub.fuse([plank, boss] + cheeks + up).removeSplitter())


def make_wheel():  # frame: wheel centre, axis Y, hub face toward -Y
    core = Part.makeCylinder(p["wheel_core_r"], p["wheel_wid"])
    rc = p["wheel_tip_r"] - p["lug_r"]
    lugs = [Part.makeCylinder(p["lug_r"], p["wheel_wid"],
                              V(rc * math.cos(a), rc * math.sin(a), 0))
            for a in (2 * math.pi * i / p["lug_count"] for i in range(p["lug_count"]))]
    w = core.fuse(lugs).removeSplitter()
    rec = Part.makeCylinder(p["wheel_core_r"] * 0.6, 10, V(0, 0, p["wheel_wid"] - 10))
    cap = Part.makeCylinder(p["wheel_core_r"] * 0.22, 14, V(0, 0, p["wheel_wid"] - 10))
    w = w.cut(rec).fuse(cap).removeSplitter()
    w.translate(V(0, 0, -p["wheel_wid"] / 2))
    return y_axis(bake(w))


def make_head():  # frame: centre of the head's base, on the plank
    r, h = p["head_r"], p["head_h"]
    can = Part.makeCylinder(r, h)
    can = fillet(can, 12, [e for e in can.Edges if abs(e.BoundBox.ZMin - h) < 1e-6])
    band = Part.makeCylinder(r + 2, 5, V(0, 0, h * 0.52))      # the line under the eye
    return bake(can.fuse(band).removeSplitter())


def make_eye():
    r, h, er = p["head_r"], p["head_h"], p["eye_r"]
    ez = h * 0.74
    white = Part.makeSphere(er, V(r - 18, 0, ez))
    white = white.common(Part.makeBox(40, 4 * er, er * 1.2, V(r - 20, -2 * er, ez - er * 0.6)))
    return bake(white)


def make_pupil():
    r, h, er = p["head_r"], p["head_h"], p["eye_r"]
    return Part.makeSphere(er * 0.42, V(r - 18 + er * 0.66, 0, h * 0.74))


def _bar(length, wid, hgt, y0):
    """A rounded bar from the origin along +X (then pitched down by NECK_ANG), with hubs."""
    bar = Part.makeBox(length, wid, hgt, V(0, y0, -hgt / 2))
    bar = fillet(bar, 5)
    hubs = [bake(y_axis(Part.makeCylinder(hgt / 2 + 2, wid, V(x, 0, -(y0 + wid)))))
            for x in (0, length)]
    s = bar.fuse(hubs).removeSplitter()
    s.rotate(V(0, 0, 0), V(0, 1, 0), NECK_ANG)
    return bake(s)


def make_lidar():  # frame: lidar_link = scan centre. Puck on a mast standing on the plank
    zs = p["lidar_scan_z"]
    mast = Part.makeCylinder(16, zs - 15 - plank_z1, V(0, 0, plank_z1 - zs))
    foot = fillet(Part.makeCylinder(28, 6, V(0, 0, plank_z1 - zs)), 2)
    puck = Part.makeCylinder(p["lidar_r"], 30, V(0, 0, -15))
    puck = fillet(puck, 5, [e for e in puck.Edges if e.BoundBox.ZMin > 14])
    return bake(mast.fuse([foot, puck]).removeSplitter())


def make_jaw_cam_body():  # frame: wrist K. Small camera on the jaw plate, looking at the banana
    x0 = p["pin_dx"] - 10
    box = fillet(Part.makeBox(26, 44, 24, V(x0, -22, 7)), 4)
    return bake(box)


def make_jaw_cam_lens():
    x0 = p["pin_dx"] + 16
    lens = Part.makeCylinder(8, 4, V(x0, 0, 19), V(1, 0, 0))
    return bake(lens)


def make_neck():  # frame: lower pivot S (lowered pose). Two side bars, outside the boss.
    return bake(_bar(neck_len, 12, p["bar_h"], 21).fuse(_bar(neck_len, 12, p["bar_h"], -33)))


def make_upper_bar():  # frame: upper pivot S_up. One centre bar between the cheeks.
    return _bar(neck_len, 16, 22, -8)


def make_jaw_base():  # frame: wrist pivot K, always level. Plate on top of the jaws + post + pins
    plate = fillet(Part.makeBox(16 + p["pin_dx"] + 30, 2 * (p["pin_y"] + 20), 14,
                                V(-16, -(p["pin_y"] + 20), -7)), 6)
    cheeks = [fillet(Part.makeBox(32, 11, p["par_off"] + 18, V(-16, 9 if s > 0 else -20, -7)), 4)
              for s in (1, -1)]
    pins = [Part.makeCylinder(9, p["jaw_h"] + 12, V(p["pin_dx"], s * p["pin_y"], JAW_DZ - p["jaw_h"] / 2))
            for s in (1, -1)]
    caps = [Part.makeCylinder(15, 5, V(p["pin_dx"], s * p["pin_y"], 7)) for s in (1, -1)]
    return bake(plate.fuse(cheeks + pins + caps).removeSplitter())


def jaw_arc_center():
    """Circle through the pin (0, pin_y) and the tip (jaw_len, tip_y), bowing outward."""
    x0, y0, x1, y1, R = 0.0, p["pin_y"], p["jaw_len"], p["tip_y"], p["jaw_R"]
    L = math.hypot(x1 - x0, y1 - y0)
    ux, uy = (x1 - x0) / L, (y1 - y0) / L
    nx, ny = uy, -ux                       # inward normal (toward the robot's centre line)
    d = math.sqrt(R * R - (L / 2) ** 2)
    cx, cy = (x0 + x1) / 2 + nx * d, (y0 + y1) / 2 + ny * d
    a0 = math.degrees(math.atan2(y1 - cy, x1 - cx))
    a1 = math.degrees(math.atan2(y0 - cy, x0 - cx))
    return cx, cy, a0, a1


def make_left_jaw():  # frame: the left pin (vertical axis), jaws closed
    cx, cy, a0, a1 = jaw_arc_center()
    R, t, h = p["jaw_R"], p["jaw_t"], p["jaw_h"]
    pin_local = V(0, p["pin_y"], 0)
    def sector(r):
        c = Part.makeCylinder(r, h, V(0, 0, -h / 2), V(0, 0, 1), a1 - a0)
        c.rotate(V(0, 0, 0), V(0, 0, 1), a0)
        c.translate(V(cx, cy, 0))
        return bake(c)
    arc = sector(R + t / 2).cut(sector(R - t / 2))
    tip = V(cx + R * math.cos(math.radians(a0)), cy + R * math.sin(math.radians(a0)), -h / 2)
    nub = Part.makeCylinder(t * 0.75, h, tip)                      # rounded tip, like an ant mandible
    root = Part.makeCylinder(t * 0.95, h, V(0, p["pin_y"], -h / 2))
    hole = Part.makeCylinder(9.5, h + 2, V(0, p["pin_y"], -h / 2 - 1))
    j = arc.fuse([nub, root]).removeSplitter().cut(hole)
    j.translate(V(0, 0, 0) - pin_local)                            # into the pin frame
    return bake(fillet(j, 3))


def mirror_y(shape):
    return bake(shape.mirror(V(0, 0, 0), V(0, 1, 0)))


def make_banana():  # frame: banana centre, lying flat; a gentle curve along X
    R, span, r = p["banana_R"], p["banana_span"], p["banana_r"]
    tor = Part.makeTorus(R, r, V(0, R, 0), V(0, 0, 1), -180, 180, span)
    tor.rotate(V(0, R, 0), V(0, 0, 1), -90 - span / 2)
    ends = [Part.makeSphere(r * 0.75, V(R * math.cos(math.radians(a)), R + R * math.sin(math.radians(a)), 0))
            for a in (-90 - span / 2, -90 + span / 2)]
    stem = Part.makeCylinder(5, 22, V(R * math.cos(math.radians(-90 + span / 2)),
                                      R + R * math.sin(math.radians(-90 + span / 2)), 0), V(1, 0.5, 0))
    return bake(tor.fuse(ends + [stem]).removeSplitter())


# ---------------- assembly ----------------
PAPER, PLANK, CORAL, RUBBER, INK, WHITE, YELLOW = (
    (0.97, 0.95, 0.90), (0.88, 0.84, 0.76), (0.91, 0.47, 0.36), (0.22, 0.21, 0.20),
    (0.08, 0.08, 0.08), (1.0, 1.0, 1.0), (1.0, 0.85, 0.22))

shapes = dict(body=make_body(), wheel=make_wheel(), head=make_head(), eye=make_eye(),
              pupil=make_pupil(), neck=make_neck(), upper_bar=make_upper_bar(), jaw_base=make_jaw_base(),
              left_jaw=make_left_jaw(), banana=make_banana(), lidar=make_lidar(),
              jaw_cam=make_jaw_cam_body(), jaw_cam_lens=make_jaw_cam_lens())
shapes["right_jaw"] = mirror_y(shapes["left_jaw"])
BANANA_IN_JAWS = V(P["pin_dx"] + P["jaw_len"], 0, P["banana_r"] - P["jaw_z"] + JAW_DZ)  # tips pinch its middle


def pose(lift_deg=0.0, open_deg=0.0, banana="ground"):
    """Placements for every part. lift_deg: neck lifted; open_deg: each jaw swung outward."""
    pl = {}
    pl["base_link"] = ("body", Placement(V(0, 0, axle_z), Rotation()), PAPER)
    for n, sx, sy in (("front_left_wheel", 1, 1), ("front_right_wheel", 1, -1),
                      ("rear_left_wheel", -1, 1), ("rear_right_wheel", -1, -1)):
        rot = Rotation(V(0, 0, 1), 180) if sy > 0 else Rotation()
        pl[n] = ("wheel", Placement(V(sx * p["wheelbase"] / 2, sy * wheel_y, axle_z), rot), RUBBER)
    hp = Placement(V(p["head_x"], 0, plank_z1), Rotation())
    pl["head_link"] = ("head", hp, PAPER)
    pl["eye"] = ("eye", hp, WHITE)
    pl["pupil"] = ("pupil", hp, INK)          # the eye is the head camera
    pl["lidar"] = ("lidar", Placement(V(p["lidar_x"], 0, p["lidar_scan_z"]), Rotation()), RUBBER)
    neck_pl = Placement(S, Rotation(V(0, 1, 0), -lift_deg))       # lifting = bars swing up
    pl["neck_link"] = ("neck", neck_pl, PAPER)
    pl["upper_bar"] = ("upper_bar", Placement(S_up, Rotation(V(0, 1, 0), -lift_deg)), PAPER)
    base_pl = neck_pl.multiply(Placement(K_rel, Rotation(V(0, 1, 0), lift_deg)))  # stays level
    pl["jaw_base"] = ("jaw_base", base_pl, PAPER)
    pl["jaw_cam"] = ("jaw_cam", base_pl, RUBBER)
    pl["jaw_cam_lens"] = ("jaw_cam_lens", base_pl, INK)
    for n, s in (("left_jaw", 1), ("right_jaw", -1)):
        pin = Placement(V(p["pin_dx"], s * p["pin_y"], JAW_DZ), Rotation(V(0, 0, 1), s * open_deg))
        pl[n] = (n, base_pl.multiply(pin), CORAL)
    b_local = Placement(BANANA_IN_JAWS, Rotation())
    if banana == "ground":
        b = Placement(S + K_rel, Rotation()).multiply(b_local)
    else:
        b = base_pl.multiply(b_local)
    pl["banana"] = ("banana", b, YELLOW)
    return pl


def build(pl, doc_path=None, mesh_dir=None, name="MonkeyBotV2"):
    doc = App.newDocument(name)
    objs = {}
    for n, (key, place, col) in pl.items():
        o = doc.addObject("Part::Feature", n)
        o.Shape = shapes[key]
        o.Placement = place
        if App.GuiUp and o.ViewObject:
            o.ViewObject.ShapeColor = col
            o.ViewObject.LineColor = (0.1, 0.1, 0.1)
            o.ViewObject.LineWidth = 2
            o.ViewObject.Deviation = 0.1
        objs[n] = o
    ss = doc.addObject("Spreadsheet::Sheet", "Params")
    for i, (k, v) in enumerate(P.items(), start=1):
        ss.set(f"A{i}", k)
        ss.set(f"B{i}", str(v))
    doc.recompute()
    if doc_path:
        doc.saveAs(doc_path)
    if mesh_dir:
        import MeshPart
        os.makedirs(mesh_dir, exist_ok=True)
        for key in ("body", "wheel", "head", "lidar", "jaw_cam", "neck", "upper_bar", "jaw_base", "left_jaw", "right_jaw", "banana"):
            m = MeshPart.meshFromShape(Shape=shapes[key], LinearDeflection=0.4, AngularDeflection=0.25)
            m.write(os.path.join(mesh_dir, key + ".stl"))
        info = dict(axle_z=axle_z, wheel_y=wheel_y, wheelbase=p["wheelbase"],
                    head=[p["head_x"], 0, plank_z1], neck_pivot=[S.x, S.y, S.z],
                    upper_pivot=[S_up.x, S_up.y, S_up.z], wrist_from_neck=[K_rel.x, K_rel.y, K_rel.z],
                    jaw_pins_from_wrist=[[p["pin_dx"], s * p["pin_y"], JAW_DZ] for s in (1, -1)],
                    head_camera_from_head=[p["head_r"] - 18 + p["eye_r"] * 0.66 + p["eye_r"] * 0.42, 0, p["head_h"] * 0.74],
                    lidar_from_base=[p["lidar_x"], 0, p["lidar_scan_z"] - axle_z],
                    jaw_camera_from_wrist=[p["pin_dx"] + 20, 0, 19],
                    banana_in_jaws=[BANANA_IN_JAWS.x, BANANA_IN_JAWS.y, BANANA_IN_JAWS.z],
                    lift_deg=p["lift_deg"], open_deg=p["open_deg"], params=P)
        with open(os.path.join(OUT, "frames.json"), "w") as f:
            json.dump(info, f, indent=1)
    return doc, objs


def check(pl):
    """Report any parts that touch when they shouldn't."""
    world = {n: bake(_placed(shapes[k], pl_)) for n, (k, pl_, c) in pl.items()}
    names = list(world)
    hits = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ok_pairs = {("head_link", "eye"), ("head_link", "pupil"), ("eye", "pupil"),
                        ("base_link", "head_link"), ("base_link", "neck_link"), ("base_link", "upper_bar"),
                        ("neck_link", "jaw_base"), ("upper_bar", "jaw_base"),
                        ("jaw_base", "left_jaw"), ("jaw_base", "right_jaw"),
                        ("base_link", "lidar"), ("jaw_base", "jaw_cam"), ("jaw_cam", "jaw_cam_lens"),
                        ("jaw_base", "jaw_cam_lens")}
            if (a, b) in ok_pairs or (b, a) in ok_pairs:
                continue
            if world[a].BoundBox.intersect(world[b].BoundBox):
                v = world[a].common(world[b]).Volume
                if v > 1.0:
                    hits.append((a, b, round(v)))
    return world, hits


def _placed(shape, place):
    s = shape.copy()
    s.Placement = place
    return s


if os.environ.get("MB_BUILD", "1") == "1":
    for label, kw in (("pick", dict(open_deg=p["open_deg"])),
                      ("grip", dict()),
                      ("carry", dict(lift_deg=p["lift_deg"], banana="held"))):
        world, hits = check(pose(**kw))
        zmin = min(s.BoundBox.ZMin for n, s in world.items() if n != "banana")
        print(f"{label:6s} overlaps={hits} lowest_robot_point_z={zmin:.1f}")
    pl = pose(open_deg=p["open_deg"])
    doc, objs = build(pl, os.path.join(OUT, "MonkeyBotV2.FCStd"), os.path.join(OUT, "meshes"))
    for n, o in objs.items():
        if hasattr(o, "Shape"):
            bb = o.Shape.BoundBox
            print(f"{n:18s} valid={o.Shape.isValid()} x[{bb.XMin:.0f},{bb.XMax:.0f}] "
                  f"y[{bb.YMin:.0f},{bb.YMax:.0f}] z[{bb.ZMin:.0f},{bb.ZMax:.0f}]")
