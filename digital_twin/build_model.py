"""
build_model.py - turns the Inventor STEP export of OctoBouncer into a MuJoCo model.

input : meshes_raw/*.stl (one per CAD part, world coords, mm) + holes.pkl (joint holes)
output: octobouncer.xml + meshes/*.stl

everything you may want to tweak is in CONFIG.
"""
import pickle, glob, os, re
import numpy as np
import trimesh

CONFIG = dict(
    # densities in g/cm3 - placeholders until real masses are known
    density_default=1.24,   # PLA printed parts
    density_links=1.24,     # brat_1..4 plates (set 2.7 if they are aluminium)
    density_plate=1.24,     # plate_v4
    ball_radius=0.020,      # m, ping-pong ball
    ball_mass=0.0027,       # kg
    motor_torque=0.45,      # N*m, NEMA17 40 mm holding torque
    motor_kp=40.0,          # stepper modelled as a stiff position servo
    motor_kv=0.4,
    decimate_static=0.15,   # keep 15% of faces on static decoration meshes
    simple=False,           # True: base/motors/mounts as plain boxes, electronics dropped
)
import sys
if "--simple" in sys.argv:
    CONFIG["simple"] = True

H = pickle.load(open("holes.pkl", "rb"))
RAW = {re.sub(r"\.stl$", "", os.path.basename(f)): f for f in glob.glob("meshes_raw/*.stl")}


def key2file(k):
    return re.sub(r"[^A-Za-z0-9_]+", "_", k)


def load(k):
    m = trimesh.load(RAW[key2file(k)], force="mesh")
    return m if len(m.faces) else None


def hole(key, r):
    for rr, p, d in H[key]:
        if abs(rr - r) < 0.06:
            return np.array(p), np.array(d)
    raise KeyError(key)


# ---------- world frame: CAD is y-up and the whole assembly is tilted ~7 deg ----------
base = load("placa_suport:2")
n = base.face_normals[np.argmax(base.area_faces)]
U = n if n[1] > 0 else -n                      # true "up"
X = np.array([1.0, 0, 0]); X -= X.dot(U) * U; X /= np.linalg.norm(X)
Y = np.cross(U, X)
R = np.vstack([X, Y, U])                       # CAD -> MuJoCo rotation
plate_holes = [p for r, p, d in H["plate_v4:4"] if abs(r - 2.1) < 0.05]
pc = np.mean(plate_holes, axis=0)
hmin = (base.vertices @ U).min()
O = pc - (pc.dot(U) - hmin) * U               # origin: base underside, below plate centre


def P(p):   # CAD point (mm) -> MuJoCo (m)
    return R @ (np.asarray(p) - O) / 1000.0


def D(d):   # CAD direction -> MuJoCo
    d = R @ np.asarray(d)
    return d / np.linalg.norm(d)


def to_world(m):
    m = m.copy()
    m.vertices = (m.vertices - O) @ R.T / 1000.0
    return m


# ---------- group CAD parts into rigid bodies ----------
groups = {"plate": ["plate_v4:4"]}
arm_ids = [3, 4, 5, 6]
for a in arm_ids:
    b = f"brat_plus:{a}/"
    groups[f"crank{a}"] = [b + s for s in ["brat_3_MIR3:1", "brat_3_MIR3:2", "brat_2_MIR3:1", "brat_2_MIR3:2"]]
    groups[f"coupler{a}"] = [k for k in H if k.startswith(b + "brat_1_asambalt")]
    groups[f"link{a}"] = [b + s for s in ["brat_4_MIR3:1", "brat_4_MIR3:2", "prindere_noua:1", "DISTANTIER:1"]]
    groups["plate"].append(b + "prindere_pat:1")
used = {k for v in groups.values() for k in v}
groups["static"] = [k for k in H if k not in used]

os.makedirs("meshes", exist_ok=True)
meshes, masses, mesh_names = {}, {}, []


def density(k):
    if "plate_v4" in k:
        return CONFIG["density_plate"]
    if re.search(r"brat_[1-4]", k):
        return CONFIG["density_links"]
    return CONFIG["density_default"]


for g, keys in groups.items():
    parts = []
    mass = 0.0
    for k in keys:
        m = load(k)
        if m is None:
            continue
        mass += abs(m.volume) / 1000.0 * density(k) / 1000.0  # kg
        m = to_world(m)
        if g == "static" and len(m.faces) > 3000:
            m = m.simplify_quadric_decimation(percent=1 - CONFIG["decimate_static"])
        parts.append(m)
    mm = trimesh.util.concatenate(parts)
    meshes[g] = mm
    masses[g] = mass

# ---------- joint geometry ----------
arms = {}
for a in arm_ids:
    b = f"brat_plus:{a}/"
    shaft, shaft_d = hole(b + "brat_3_MIR3:1", 2.65)
    cc, cc_d = hole(b + "brat_1_asambalt:1/brat_1:1", 5.6)          # first = crank side
    c1 = [p for r, p, d in H[b + "brat_1_asambalt:1/brat_1:1"] if abs(r - 5.6) < .05]
    # crank-side bearing = the brat_1 bore that is also a brat_2 hole
    b2 = [np.array(p) for r, p, d in H[b + "brat_2_MIR3:1"] if abs(r - 2.05) < .05]
    c1 = [np.array(p) for p in c1]
    dist = lambda p: min(np.linalg.norm(p - q) for q in b2)
    c1 = sorted(c1, key=dist)
    crank_coupler, coupler_link = c1[0], c1[1]
    pn, pn_d = hole(b + "prindere_noua:1", 2.1)
    arms[a] = dict(shaft=P(shaft), shaft_d=D(shaft_d),
                   cc=P(crank_coupler), cl=P(coupler_link), ax=D(cc_d),
                   pn=P(pn), pn_d=D(pn_d))

# plate frame: origin at plate top centre, z = plate normal
pm = meshes["plate"]
pl = to_world(load("plate_v4:4"))
pn_ = pl.face_normals[np.argmax(pl.area_faces)]
pn_ = pn_ if pn_[2] > 0 else -pn_
top = (pl.vertices @ pn_).max()
pctr = P(pc)
pctr = pctr + (top - pctr.dot(pn_)) * pn_
ext = pl.vertices - pctr
px = np.array([1.0, 0, 0]); px -= px.dot(pn_) * pn_; px /= np.linalg.norm(px)
py = np.cross(pn_, px)
half = [np.abs(ext @ px).max(), np.abs(ext @ py).max()]
Rp = np.vstack([px, py, pn_])   # world -> plate


def quat_from_R(Rm):   # rows = child axes in parent frame
    M = Rm.T
    w = np.sqrt(max(0, 1 + M[0, 0] + M[1, 1] + M[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0, 1 + M[0, 0] - M[1, 1] - M[2, 2])) / 2, M[2, 1] - M[1, 2])
    y = np.copysign(np.sqrt(max(0, 1 - M[0, 0] + M[1, 1] - M[2, 2])) / 2, M[0, 2] - M[2, 0])
    z = np.copysign(np.sqrt(max(0, 1 - M[0, 0] - M[1, 1] + M[2, 2])) / 2, M[1, 0] - M[0, 1])
    return np.array([w, x, y, z])


f = lambda v: " ".join(f"{x:.6g}" for x in v)


def save_mesh(name, m, origin, Rl=np.eye(3)):
    m = m.copy()
    m.vertices = (m.vertices - origin) @ Rl.T
    m.export(f"meshes/{name}.stl")
    mesh_names.append(name)
    return name


# ---------- write MJCF ----------
xml = []
w = xml.append
w('<mujoco model="octobouncer">')
w('  <compiler angle="radian" meshdir="meshes" autolimits="true"/>')
w('  <option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="5"/>')
w('  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="4096"/></visual>')
w('  <default>')
w('    <geom contype="0" conaffinity="0"/>')
w('    <joint damping="0.002" armature="0.0001"/>')
w('    <equality solref="0.002 1" solimp="0.99 0.999 0.0001"/>')
w('  </default>')
w('  <asset>')
w('    <texture name="grid" type="2d" builtin="checker" rgb1=".2 .3 .4" rgb2=".25 .35 .45" width="512" height="512"/>')
w('    <material name="grid" texture="grid" texrepeat="8 8"/>')
w('    <material name="static" rgba="0.35 0.37 0.4 1"/>')
w('    <material name="arm" rgba="0.85 0.45 0.15 1"/>')
w('    <material name="coupler" rgba="0.2 0.5 0.85 1"/>')
w('    <material name="plate" rgba="0.85 0.88 0.95 0.55"/>')
w('    <material name="ball" rgba="1 0.55 0.1 1"/>')
for g in (["plate", "frame"] if CONFIG["simple"] else ["static", "plate"]) + [f"{p}{a}" for a in arm_ids for p in ["crank", "coupler", "link"]]:
    w(f'    <mesh name="{g}" file="{g}.stl"/>')
w('  </asset>')
w('  <worldbody>')
w('    <light pos="0 -0.6 1.2" dir="0 0.4 -1" diffuse="0.8 0.8 0.8"/>')
w('    <geom name="floor" type="plane" size="1 1 0.01" material="grid" contype="1" conaffinity="1"/>')
w('    <camera name="overview" pos="0.55 -0.55 0.55" xyaxes="0.707 0.707 0 -0.35 0.35 0.87"/>')
if CONFIG["simple"]:
    # oriented boxes in place of the detailed static parts
    frame_parts = []
    keep = {"placa_suport": "base", "Nima 17": "motor", "prindere _metal": "mount", "bracket nema 17": "mount"}
    for k in groups["static"]:
        kind = next((v for kk, v in keep.items() if k.startswith(kk)), None)
        if kind is None:
            continue
        mw = to_world(load(k))
        if kind == "mount":   # keep shape, heavily decimated
            frame_parts.append(mw.simplify_quadric_decimation(face_count=min(len(mw.faces), 400)))
            continue
        if kind == "motor_old":   # body only, shaft along the hole axis
            sp, sd = hole(k, 2.5)
            sd = D(sd); sp = P(sp)
            ax = sd
            t = np.cross(ax, [0, 0, 1.0]); t = t / np.linalg.norm(t) if np.linalg.norm(t) > 1e-6 else np.array([1.0, 0, 0])
            b = np.cross(ax, t)
            proj = (mw.vertices - sp) @ ax
            # motor body = the big side of the shaft hole
            side = 1 if (proj > 0).sum() > (proj < 0).sum() else -1
            Rm = np.vstack([t, b, ax])
            c = sp + side * 0.0235 * ax
            w(f'    <geom type="box" size="0.021 0.021 0.0195" pos="{f(c)}" quat="{f(quat_from_R(Rm))}" rgba="0.15 0.15 0.17 1"/>')
            w(f'    <geom type="cylinder" size="0.0025 0.012" pos="{f(sp - side * 0.008 * ax)}" quat="{f(quat_from_R(Rm))}" rgba="0.8 0.8 0.8 1"/>')
            continue
        obb = mw.bounding_box_oriented
        T = obb.primitive.transform; ext = obb.primitive.extents / 2
        rgba = "0.55 0.42 0.28 1" if kind == "base" else "0.15 0.15 0.17 1"
        w(f'    <geom type="box" size="{f(ext)}" pos="{f(T[:3, 3])}" quat="{f(quat_from_R(T[:3, :3].T))}" rgba="{rgba}"/>')
    save_mesh("frame", trimesh.util.concatenate(frame_parts), np.zeros(3))
    w('    <geom type="mesh" mesh="frame" rgba="0.45 0.47 0.5 1"/>')
else:
    save_mesh("static", meshes["static"], np.zeros(3))
    w('    <geom name="static" type="mesh" mesh="static" material="static" mass="0"/>')

# Pi camera (looks up through the plate)
cam = load("Raspberry Pi HQ Camera:2")
cpos = P(cam.bounds.mean(axis=0))
w(f'    <camera name="picam" pos="{f(cpos)}" xyaxes="1 0 0 0 1 0" fovy="70"/>')

for a in arm_ids:
    A = arms[a]
    body = A["shaft"]
    save_mesh(f"crank{a}", meshes[f"crank{a}"], body)
    w(f'    <body name="crank{a}" pos="{f(body)}">')
    w(f'      <joint name="motor{a}" type="hinge" axis="{f(A["shaft_d"])}" range="-1.6 1.6"/>')
    w(f'      <geom type="mesh" mesh="crank{a}" material="arm" mass="{masses[f"crank{a}"]:.5f}"/>')
    w(f'      <site name="crank_tip{a}" pos="{f(A["cc"] - body)}" size="0.003"/>')
    w(f'      <site name="crank_tip{a}b" pos="{f(A["cc"] - body + 0.01 * A["ax"])}" size="0.002"/>')
    w('    </body>')

# plate (free body) carries links and couplers, loops are closed at the crank tips
w(f'    <body name="plate" pos="{f(pctr)}" quat="{f(quat_from_R(Rp))}">')
w('      <freejoint name="plate_free"/>')
save_mesh("plate", meshes["plate"], pctr, Rp)
w(f'      <geom type="mesh" mesh="plate" material="plate" mass="{masses["plate"]:.5f}"/>')
w(f'      <geom name="plate_top" type="box" size="{half[0]:.5f} {half[1]:.5f} 0.002" pos="0 0 -0.002" '
  f'rgba="0 0 0 0" contype="1" conaffinity="1" friction="0.6 0.005 0.0001" mass="0"/>')
w('      <site name="plate_centre" pos="0 0 0" size="0.004" rgba="1 0 0 1"/>')
for a in arm_ids:
    A = arms[a]
    lp = Rp @ (A["pn"] - pctr)
    w(f'      <body name="link{a}" pos="{f(lp)}">')
    w(f'        <joint name="pivot{a}" type="hinge" axis="{f(Rp @ A["pn_d"])}"/>')
    save_mesh(f"link{a}", meshes[f"link{a}"], A["pn"], Rp)
    w(f'        <geom type="mesh" mesh="link{a}" material="arm" mass="{masses[f"link{a}"]:.5f}"/>')
    cp = Rp @ (A["cl"] - A["pn"])
    w(f'        <body name="coupler{a}" pos="{f(cp)}">')
    w(f'          <joint name="elbow{a}" type="hinge" axis="{f(Rp @ A["ax"])}"/>')
    save_mesh(f"coupler{a}", meshes[f"coupler{a}"], A["cl"], Rp)
    w(f'          <geom type="mesh" mesh="coupler{a}" material="coupler" mass="{masses[f"coupler{a}"]:.5f}"/>')
    tip = Rp @ (A["cc"] - A["cl"])
    w(f'          <site name="coupler_end{a}" pos="{f(tip)}" size="0.003"/>')
    w(f'          <site name="coupler_end{a}b" pos="{f(tip + 0.01 * (Rp @ A["ax"]))}" size="0.002"/>')
    w('        </body>')
    w('      </body>')
w('    </body>')

# ball
r = CONFIG["ball_radius"]
w(f'    <body name="ball" pos="{f(pctr + np.array([0.03, 0.02, r + 0.002]))}">')
w('      <freejoint name="ball_free"/>')
w(f'      <geom name="ball" type="sphere" size="{r}" mass="{CONFIG["ball_mass"]}" material="ball" '
  f'contype="1" conaffinity="1" condim="6" friction="0.6 0.005 0.0001" solref="-20000 -4"/>')
w('    </body>')
w('  </worldbody>')

w('  <equality>')
for a in arm_ids:
    w(f'    <connect site1="crank_tip{a}" site2="coupler_end{a}"/>')
    w(f'    <connect site1="crank_tip{a}b" site2="coupler_end{a}b"/>')
w('  </equality>')
w('  <contact>')
w('    <exclude body1="plate" body2="ball"/>' if False else '')
w('  </contact>')
w('  <actuator>')
T = CONFIG["motor_torque"]
for a in arm_ids:
    w(f'    <position name="m{a}" joint="motor{a}" kp="{CONFIG["motor_kp"]}" kv="{CONFIG["motor_kv"]}" '
      f'ctrlrange="-1.6 1.6" forcerange="{-T} {T}"/>')
w('  </actuator>')
w('  <sensor>')
w('    <framepos name="ball_pos" objtype="body" objname="ball" reftype="site" refname="plate_centre"/>')
w('    <framequat name="plate_quat" objtype="body" objname="plate"/>')
w('  </sensor>')
w('</mujoco>')
open("octobouncer_simple.xml" if CONFIG["simple"] else "octobouncer.xml", "w").write("\n".join(l for l in xml if l))

print("masses (g):", {k: round(v * 1000, 1) for k, v in masses.items()})
print("plate centre (m):", np.round(pctr, 4), "half size (m):", np.round(half, 4))
for a in arm_ids:
    A = arms[a]
    print(f"arm{a}: crank {np.linalg.norm(A['cc'] - A['shaft']) * 1000:.1f} mm, coupler {np.linalg.norm(A['cl'] - A['cc']) * 1000:.1f} mm")
