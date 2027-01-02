#!/usr/bin/env python3
"""Convert the asr_sdm URDF into an AmphiX (Stonefish) robot definition.

Generates, from the expanded URDF and its binary STL visual meshes:
  - <data_asr_sdm_dir>/meshes/*.obj           visual meshes (AmphiX reads only ASCII STL)
  - <data_asr_sdm_dir>/meshes/physical/*.obj  low-poly physical meshes: the URDF
    collision cylinders, or the convex hull where the URDF has no collision
  - <out.scn>                                  the <robot> definition

Visual meshes made from CAD by tools/step2obj.py (<stem>.obj with its colour texture
<stem>.png) must already be in <data_asr_sdm_dir>/meshes: they are used as they are, in
place of an STL of the same name, and get a textured look instead of the plain gray one.

usage (from amphix_scenarios/):
  xacro data/asr_sdm/urdf/asr_sdm_wrapper.urdf.xacro > /tmp/asr_sdm.urdf
  python3 tools/step2obj.py data/asr_sdm/cad/screw_rotor_left_0.stp data/asr_sdm/meshes   # each .stp
  python3 tools/asr_sdm_urdf2scn.py /tmp/asr_sdm.urdf data/asr_sdm/meshes data/asr_sdm scenarios/asr_sdm.scn
"""
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

urdf_path, stl_dir, data_dir, out_path = sys.argv[1:5]
MESH_REL = 'asr_sdm/meshes'  # relative to amphix_scenarios/data

# Screw and body loads in water, from the tow-tank data of one screw-drive unit (body + 2
# rotors) in the ASR-SDM paper (Wang, Liu, Zhang). SCREW_KT and SCREW_KD were fitted to the
# forward-running points of its Fig. 9a (rms error 0.12 N) with the lead fixed and the
# locked-rotor drag of the unit held at the paper's d_nu; tank density taken as 1000 kg/m3.
# - The paper's Kt = 4.3038e-5 N/rpm^2 is the slope of the whole unit's force, not of one
#   rotor as in its Eq. (4), and averages over 0.1-0.5 m/s inflow; SCREW_KT is per rotor at
#   zero inflow, so it is larger (Kt alone would give 0.99).
# - d_lu = 1.9561 is left out: d_nu alone matches the measured surge drag, both together
#   exceed it by 0.2-1.0 N.
# - Heave uses the sway values (axisymmetric body): the paper did not measure it.
SCREW_LEAD = 0.16  # m/rev, measured on the six-start STEP blade tips
SCREW_KT = 1.38    # thrust / (rho n^2 D^4) at zero advance
SCREW_KD = 0.262   # locked-rotor axial drag / (rho u^2 D^2)
SCREW_KQ = 0.60    # torque / (rho n^2 D^5) at zero advance; not in the paper, provisional
UNIT_DNU = 13.2391               # N/(m/s)^2, surge, rotors locked
UNIT_DLV, UNIT_DNV = 2.2356, 24.9979  # N/(m/s) and N/(m/s)^2, sway
TANK_RHO = 1000.0  # kg/m^3

# Head camera rig on base_link (segment 0), placed as the head unit's RealSense D405
# and LED (data/asr_sdm/cad/head_unit.stp). The head's mounting face is at base_link
# x = 0.0055 m and its cabin on the body axis; head x points to base_link -Z, head y to
# +Y, head z to +X. The D405 axis is off the cabin axis by HEAD_D405_OFFSET (head x, y,
# z in m, as in data/asr_sdm/cad/frames.txt). The camera looks straight ahead, as the
# D405 is fixed in the head. It sits 0.5 mm ahead of the lens cover (front face 91.7 mm
# ahead of the D405 frame origin), not at the D405 itself (88.5 mm): AmphiX's colour
# camera draws geometry nearer than its 0.02 m near plane, so from behind the opaque
# cover its image was a uniform blue (the depth camera, near plane 0.05 m, was fine).
# The 3.7 mm shift is negligible. The light sits on the LED's axis (14 mm to head -x, i.e. above) just
# ahead of the cover (95.5 mm), so the cover does not shade it. The robot rests on its
# rotors (radius 0.047 m), so the optical centre is ~5 cm above the ground.
HEAD_FACE_X = 0.0055
HEAD_D405_OFFSET = (0.001101, 0.000171, 0.000156)


def head_to_base(x, y, z):
    """Point in the head's D405 frame (m) -> base_link."""
    ox, oy, oz = HEAD_D405_OFFSET
    return (HEAD_FACE_X + z + oz, y + oy, -(x + ox))


CAM_XYZ = head_to_base(0.0, 0.0, 0.0922)
CAM_TILT_DEG = 0.0          # optical axis pitched up from base_link +X
LIGHT_XYZ = head_to_base(-0.014, 0.0, 0.0955)
CAM_RES = (640, 480)
CAM_HFOV_DEG = 80.0
CAM_RATE = 10.0             # Hz, RGB and depth
DEPTH_RANGE = (0.05, 10.0)  # m
HEADLIGHT_LM = 20000.0      # luminous flux of the head light (AmphiX calls it illuminance)


# ---------- STL (binary) -> OBJ ----------
def stl_to_obj(src, dst):
    with open(src, 'rb') as f:
        f.read(80)
        (n,) = struct.unpack('<I', f.read(4))
        data = f.read(n * 50)
    verts, vidx, normals, faces = [], {}, [], []
    for i in range(n):
        rec = struct.unpack_from('<12f', data, i * 50)
        nx, ny, nz = rec[0:3]
        tri = []
        for k in range(3):
            p = tuple(round(c, 7) for c in rec[3 + 3 * k: 6 + 3 * k])
            if p not in vidx:
                vidx[p] = len(verts)
                verts.append(p)
            tri.append(vidx[p] + 1)
        a, b, c = (np.array(verts[t - 1]) for t in tri)
        nrm = np.cross(b - a, c - a)
        ln = np.linalg.norm(nrm)
        if ln < 1e-15:
            continue  # degenerate face
        nrm = nrm / ln
        normals.append(nrm)
        faces.append((tri, len(normals)))
    with open(dst, 'w') as f:
        f.write(f'# converted from {os.path.basename(src)} (binary STL)\n')
        for v in verts:
            f.write('v %.7f %.7f %.7f\n' % v)
        for nm in normals:
            f.write('vn %.6f %.6f %.6f\n' % tuple(nm))
        for tri, ni in faces:
            f.write('f %d//%d %d//%d %d//%d\n' % (tri[0], ni, tri[1], ni, tri[2], ni))
    v = np.array(verts)
    return v.min(0), v.max(0), len(faces)


VOLUMES = {}
os.makedirs(os.path.join(data_dir, 'meshes', 'physical'), exist_ok=True)
# Textured visual meshes from CAD (tools/step2obj.py): stem -> look name.
TEXTURED = {fn[:-4]: f'asr_sdm_{fn[:-4]}' for fn in sorted(os.listdir(os.path.join(data_dir, 'meshes')))
            if fn.endswith('.png') and os.path.isfile(os.path.join(data_dir, 'meshes', fn[:-4] + '.obj'))}
for fn in sorted(os.listdir(stl_dir) if os.path.isdir(stl_dir) else []):  # all from CAD: no STL dir
    if fn.endswith('.stl'):
        if fn[:-4] in TEXTURED:
            print(f'{fn}: skipped, {fn[:-4]}.obj comes from the STEP model')
            continue
        lo, hi, nf = stl_to_obj(os.path.join(stl_dir, fn),
                                os.path.join(data_dir, 'meshes', fn[:-4] + '.obj'))
        print(f'{fn}: {nf} faces, extent {np.round(hi - lo, 4)}')
for stem in TEXTURED:
    print(f'{stem}.obj: from the STEP model, textured with {stem}.png')


# ---------- low-poly physical meshes ----------
def write_obj(path, verts, faces):
    with open(path, 'w') as f:
        f.write('# low-poly physical mesh for AmphiX (generated)\n')
        for v in verts:
            f.write('v %.7f %.7f %.7f\n' % tuple(v))
        for a, b, c in faces:
            f.write('f %d %d %d\n' % (a + 1, b + 1, c + 1))


def cylinder_obj(path, radius, length, z_center, T=np.eye(4), n=24):
    verts = []
    for z in (z_center - length / 2, z_center + length / 2):
        for k in range(n):
            t = 2 * math.pi * k / n
            verts.append((radius * math.cos(t), radius * math.sin(t), z))
    verts += [(0, 0, z_center - length / 2), (0, 0, z_center + length / 2)]
    verts = [tuple((T @ np.array([*v, 1.0]))[:3]) for v in verts]
    cb, ct = 2 * n, 2 * n + 1
    faces = []
    for k in range(n):
        k2 = (k + 1) % n
        faces += [(k, k2, n + k2), (k, n + k2, n + k), (cb, k2, k), (ct, n + k, n + k2)]
    write_obj(path, verts, faces)
    return math.pi * radius ** 2 * length


def hull_obj(path, obj_src):
    from scipy.spatial import ConvexHull
    pts = np.array([[float(c) for c in l.split()[1:4]]
                    for l in open(obj_src) if l.startswith('v ')])
    hull = ConvexHull(pts)
    used = sorted(set(hull.simplices.ravel()))
    remap = {o: i for i, o in enumerate(used)}
    faces = []
    centroid = pts[used].mean(0)
    for s in hull.simplices:
        a, b, c = pts[s]
        if np.dot(np.cross(b - a, c - a), a - centroid) < 0:  # outward winding
            s = s[[0, 2, 1]]
        faces.append(tuple(remap[i] for i in s))
    write_obj(path, pts[used], faces)
    return hull.volume


# ---------- transforms ----------
def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(r), math.sin(r), math.cos(p),
                                                math.sin(p), math.cos(y), math.sin(y)))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = math.atan2(-R[1, 2], R[1, 1])
        y = 0.0
    return r, p, y


def T_from(origin):
    T = np.eye(4)
    if origin is not None:
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
        T[:3, :3] = rpy_to_R(*rpy)
        T[:3, 3] = xyz
    return T


def fmt(v):
    s = '%.9f' % v
    s = s.rstrip('0').rstrip('.')
    return '0.0' if s in ('-0', '0', '') else s


def origin_attr(T):
    r, p, y = R_to_rpy(T[:3, :3])
    x = T[:3, 3]
    return f'xyz="{fmt(x[0])} {fmt(x[1])} {fmt(x[2])}" rpy="{fmt(r)} {fmt(p)} {fmt(y)}"'


# ---------- parse URDF ----------
root = ET.parse(urdf_path).getroot()
links = {l.get('name'): l for l in root.findall('link')}
joints = root.findall('joint')

# URDF: base -> base_link -> screwdrive_segment_0 (fixed, rotated). In Stonefish the
# base link must carry geometry, so screwdrive_segment_0 is merged into base_link
# and every transform hanging off it is pre-multiplied by T_merge.
BASE = 'base_link'
MERGED = 'screwdrive_segment_0'
T_merge = None
for j in joints:
    if j.find('parent').get('link') == BASE and j.find('child').get('link') == MERGED:
        T_merge = T_from(j.find('origin'))
assert T_merge is not None


def stonefish_name(link):
    return BASE if link == MERGED else link


def unit_drag_xml(radius, length, n, axis, indent):
    """Drag coefficients that give a segment body (n-sided cylinder mesh along `axis` of its
    link frame) the measured drag of its screw-drive unit, less that of the rotors' blades,
    which ScrewDrive applies. AmphiX uses 0.5 rho Cd A v^2, with A the projected area, and
    rho Cf S v, with S the area weighted by the tangential share of the flow."""
    cap = 0.5 * n * radius**2 * math.sin(2 * math.pi / n)
    rotor_radius = float(links['screw_rotor_left_0'].find('collision/geometry/cylinder').get('radius'))
    blades = 2 * TANK_RHO * SCREW_KD * (2 * rotor_radius)**2
    cd = [UNIT_DNV / (0.5 * TANK_RHO * 2 * radius * length)] * 3
    cf = [UNIT_DLV / (TANK_RHO * (math.pi * radius * length + 2 * cap))] * 3
    cd[axis] = (UNIT_DNU - blades) / (0.5 * TANK_RHO * cap)
    cf[axis] = 0.0
    return (f'{indent}\t<hydrodynamics viscous_drag="{" ".join(f"{c:.4f}" for c in cf)}" '
            f'quadratic_drag="{" ".join(f"{c:.4f}" for c in cd)}"/>\n')


def link_xml(urdf_name, sf_name, tag, indent):
    L = links[urdf_name]
    T_off = T_merge if urdf_name == MERGED else np.eye(4)
    vis = L.find('visual')
    mesh = os.path.basename(vis.find('geometry/mesh').get('filename'))[:-4] + '.obj'
    T_vis = T_off @ T_from(vis.find('origin'))
    inert = L.find('inertial')
    mass = float(inert.find('mass').get('value'))
    I = inert.find('inertia')
    # AmphiX takes principal moments in a CG frame. A rotated CG frame on the base link
    # rotates the whole robot when it is placed (Featherstone base = CG frame), so the
    # CG frame is kept parallel to the link frame and the full inertia tensor is rotated
    # into the link frame instead; only its diagonal is kept (off-diagonal terms here
    # are below 1e-6 of the diagonal).
    I_cg = np.array([[float(I.get('ixx')), float(I.get('ixy')), float(I.get('ixz'))],
                     [float(I.get('ixy')), float(I.get('iyy')), float(I.get('iyz'))],
                     [float(I.get('ixz')), float(I.get('iyz')), float(I.get('izz'))]])
    T_cg = T_off @ T_from(inert.find('origin'))
    R_cg = T_cg[:3, :3]
    I_link = R_cg @ I_cg @ R_cg.T
    Ixx, Iyy, Izz = np.diag(I_link)
    T_cg = T_cg.copy()
    T_cg[:3, :3] = np.eye(3)
    # Physical mesh: the URDF collision cylinder if there is one, else the convex hull
    # of the visual mesh (joint units, which have no collision in the URDF).
    stem = 'base_link' if urdf_name == MERGED else mesh[:-4]  # base mesh is pre-transformed
    phy_mesh = f'physical/{stem}.obj'
    phy_path = os.path.join(data_dir, 'meshes', phy_mesh)
    col = L.find('collision')
    rotor = urdf_name.startswith('screw_rotor_')
    attrs = ''
    if col is not None:
        cyl = col.find('geometry/cylinder')
        T_col = T_from(col.find('origin'))
        # AmphiX places a robot by the base link's physical-mesh frame, so that frame
        # must equal the link frame: bake any offset into the vertices instead.
        # A finer rim reduces the periodic contact impulses of a spinning cylinder.
        sides = 64 if rotor else 24
        vol = cylinder_obj(phy_path, float(cyl.get('radius')), float(cyl.get('length')),
                           T_col[2, 3], T_off, n=sides)
        T_phy = np.eye(4)
    else:
        vol = hull_obj(phy_path, os.path.join(data_dir, 'meshes', mesh))
        T_phy = T_vis
        attrs += ' collisions="false"'
    # Screw rotors are thin blades; their collision cylinder would hugely overstate
    # displaced volume, so they get no buoyancy.
    buoyant = 'false' if rotor else 'true'
    VOLUMES[urdf_name] = (mass, vol if buoyant == 'true' else 0.0)
    i = indent
    loads = ''
    if rotor:
        # ScrewDrive applies the axial blade loads and the segment body carries the rest of
        # the unit's measured drag, so the solid contact proxy must not add its own.
        loads = (f'{i}\t<contact stiffness="25000" damping="200"/>\n'
                 f'{i}\t<hydrodynamics viscous_drag="0 0 0" quadratic_drag="0 0 0"/>\n')
    elif urdf_name.startswith('screwdrive_segment_'):
        axis = int(np.argmax(np.abs(T_off[:3, 2])))  # cylinder axis (URDF link z) in the link frame
        loads = unit_drag_xml(float(cyl.get('radius')), float(cyl.get('length')), sides, axis, i)
    return (f'{i}<{tag} name="{sf_name}" type="model" physics="submerged" buoyant="{buoyant}"{attrs}>\n'
            f'{i}\t<physical>\n'
            f'{i}\t\t<mesh filename="{MESH_REL}/{phy_mesh}" scale="1.0"/>\n'
            f'{i}\t\t<origin {origin_attr(T_phy)}/>\n'
            f'{i}\t</physical>\n'
            f'{i}\t<visual>\n'
            f'{i}\t\t<mesh filename="{MESH_REL}/{mesh}" scale="1.0"/>\n'
            f'{i}\t\t<origin {origin_attr(T_vis)}/>\n'
            f'{i}\t</visual>\n'
            f'{i}\t<material name="$(arg material)"/>\n'
            f'{i}\t<look name="{TEXTURED.get(mesh[:-4], "asr_sdm_gray")}"/>\n'
            f'{loads}'
            f'{i}\t<mass value="{fmt(mass)}"/>\n'
            f'{i}\t<inertia xyz="{Ixx:.6e} {Iyy:.6e} {Izz:.6e}"/>\n'
            f'{i}\t<cg {origin_attr(T_cg)}/>\n'
            f'{i}</{tag}>\n')


out = []
w = out.append
w('<?xml version="1.0"?>\n')
w('<!-- asr_sdm screw-drive snake robot, generated from data/asr_sdm/urdf/asr_sdm_wrapper.urdf.xacro.\n')
w('     Regenerate with tools/asr_sdm_urdf2scn.py; do not edit by hand.\n')
w('     Include it from a scene and pass: vehicle_name, position, orientation, material.\n')
w('     The model frame is the URDF base_link frame (+X forward, +Z up); use orientation\n')
w('     "3.14159 0 0" to place it upright in the NED world. -->\n')
w('<scenario>\n')
w('\t<looks>\n\t\t<look name="asr_sdm_gray" rgb="0.678 0.710 0.741" roughness="0.4" metalness="0.5"/>\n')
# The texture holds the CAD part colours; the look colour tints it, so it is white.
for stem, look in TEXTURED.items():
    w(f'\t\t<look name="{look}" gray="1.0" roughness="0.5" metalness="0.1" texture="{MESH_REL}/{stem}.png"/>\n')
w('\t</looks>\n\n')
w('\t<robot name="$(arg vehicle_name)" fixed="false" self_collisions="false">\n')
w(link_xml(MERGED, BASE, 'base_link', '\t\t'))
w('\n')
for name in links:
    if name in (BASE, MERGED, 'base') or links[name].find('visual') is None:
        continue
    w(link_xml(name, name, 'link', '\t\t'))
w('\n')

servo_joints, rotor_joints = [], []
for j in joints:
    parent, child = j.find('parent').get('link'), j.find('child').get('link')
    if child in (BASE, MERGED) or parent == 'base':
        continue
    jtype = j.get('type')
    T = T_from(j.find('origin'))
    if parent == MERGED:
        T = T_merge @ T
    name = j.get('name')
    w(f'\t\t<joint name="{name}" type="{"fixed" if jtype == "fixed" else "revolute"}">\n')
    w(f'\t\t\t<parent name="{stonefish_name(parent)}"/>\n')
    w(f'\t\t\t<child name="{child}"/>\n')
    w(f'\t\t\t<origin {origin_attr(T)}/>\n')
    if jtype != 'fixed':
        w(f'\t\t\t<axis xyz="{j.find("axis").get("xyz")}"/>\n')
    if jtype == 'revolute':
        lim = j.find('limit')
        w(f'\t\t\t<limits min="{lim.get("lower")}" max="{lim.get("upper")}"/>\n')
        servo_joints.append((name, lim))
    elif jtype == 'continuous':
        rotor_joints.append((name, j.find('limit'), child))
    w('\t\t</joint>\n')
w('\n')

w('\t\t<!-- Body joints (Dynamixel XM430-W350), position-controlled. -->\n')
for name, lim in servo_joints:
    w(f'\t\t<actuator name="servo_{name}" type="servo">\n'
      f'\t\t\t<joint name="{name}"/>\n'
      f'\t\t\t<controller position_gain="1.0" velocity_gain="0.5" max_torque="{lim.get("effort")}" max_velocity="{lim.get("velocity")}"/>\n'
      f'\t\t\t<initial position="0.0"/>\n'
      f'\t\t</actuator>\n')
w('\t\t<!-- Screw rotors, velocity-controlled. -->\n')
for name, lim, _ in rotor_joints:
    w(f'\t\t<actuator name="servo_{name}" type="servo">\n'
      f'\t\t\t<joint name="{name}"/>\n'
      f'\t\t\t<controller position_gain="1.0" velocity_gain="1.0" max_torque="{lim.get("effort")}" max_velocity="{lim.get("velocity")}"/>\n'
      f'\t\t\t<initial position="0.0"/>\n'
      f'\t\t</actuator>\n')

# The ROS wrapper enumerates servos only up to the first link actuator.
for _, _, rotor in rotor_joints:
    diameter = 2 * float(links[rotor].find('collision/geometry/cylinder').get('radius'))
    right = 'true' if rotor.startswith('screw_rotor_right_') else 'false'
    w(f'\t\t<actuator name="drive_{rotor}" type="screw_drive">\n'
      f'\t\t\t<link name="{rotor}"/>\n'
      f'\t\t\t<origin xyz="0 0 0" rpy="0 0 0"/>\n'
      f'\t\t\t<specs diameter="{fmt(diameter)}" lead="{SCREW_LEAD}" right="{right}" '
      f'thrust_coeff="{SCREW_KT}" torque_coeff="{SCREW_KQ}" drag_coeff="{SCREW_KD}"/>\n'
      f'\t\t\t<blade_contact material="$(arg material)"/>\n'
      f'\t\t</actuator>\n')
w('\n')
w('\t\t<sensor name="odometry" type="odometry" rate="100.0">\n'
  '\t\t\t<link name="base_link"/>\n'
  '\t\t\t<origin rpy="0.0 0.0 0.0" xyz="0.0 0.0 0.0"/>\n'
  '\t\t\t<ros_publisher topic="/robot/$(arg vehicle_name)/odometry"/>\n'
  '\t\t</sensor>\n\n'
  '\t\t<sensor name="imu" type="imu" rate="100.0">\n'
  '\t\t\t<link name="base_link"/>\n'
  '\t\t\t<origin rpy="0.0 0.0 0.0" xyz="0.0 0.0 0.0"/>\n'
  '\t\t\t<noise angle="0.000001745" angular_velocity="0.00001745"/>\n'
  '\t\t\t<ros_publisher topic="/robot/$(arg vehicle_name)/imu"/>\n'
  '\t\t</sensor>\n\n')

# Head camera rig. AmphiX cameras look along their local +Z with -Y up (the ROS optical
# frame: x right, y down, z forward), and spot lights shine along +Z. In base_link
# (+X forward, +Y left, +Z up) that is rpy (-pi/2, 0, -pi/2), here pitched up by the tilt.
t = math.radians(CAM_TILT_DEG)
R_cam = rpy_to_R(0.0, -t, 0.0) @ rpy_to_R(-math.pi / 2, 0.0, -math.pi / 2)
T_cam = np.eye(4)
T_cam[:3, :3] = R_cam
T_cam[:3, 3] = CAM_XYZ
cam_origin = origin_attr(T_cam)
T_light = T_cam.copy()
T_light[:3, 3] = LIGHT_XYZ
light_origin = origin_attr(T_light)
cam_specs = f'resolution_x="{CAM_RES[0]}" resolution_y="{CAM_RES[1]}" horizontal_fov="{fmt(CAM_HFOV_DEG)}"'
w(f'\t\t<!-- Head camera rig: RGB camera, a depth camera with the same pose and intrinsics\n'
  f'\t\t     (registered RGB-D) at the head unit D405, and a spot light at its LED. Camera pose in base_link: {cam_origin}\n'
  f'\t\t     (optical frame: x right, y down, z forward; tilted up {fmt(CAM_TILT_DEG)} deg). -->\n'
  f'\t\t<sensor name="camera" type="camera" rate="{fmt(CAM_RATE)}">\n'
  f'\t\t\t<link name="base_link"/>\n'
  f'\t\t\t<origin {cam_origin}/>\n'
  f'\t\t\t<specs {cam_specs}/>\n'
  f'\t\t\t<rendering near="0.02" far="100.0"/>\n'
  f'\t\t\t<ros_publisher topic="/robot/$(arg vehicle_name)/camera" frame_id="$(arg vehicle_name)/camera_optical"/>\n'
  f'\t\t</sensor>\n\n'
  f'\t\t<sensor name="depth_camera" type="depth_camera" rate="{fmt(CAM_RATE)}">\n'
  f'\t\t\t<link name="base_link"/>\n'
  f'\t\t\t<origin {cam_origin}/>\n'
  f'\t\t\t<specs {cam_specs} depth_min="{fmt(DEPTH_RANGE[0])}" depth_max="{fmt(DEPTH_RANGE[1])}"/>\n'
  f'\t\t\t<ros_publisher topic="/robot/$(arg vehicle_name)/depth" frame_id="$(arg vehicle_name)/camera_optical"/>\n'
  f'\t\t</sensor>\n\n'
  f'\t\t<light name="headlight">\n'
  f'\t\t\t<link name="base_link"/>\n'
  f'\t\t\t<specs illuminance="{fmt(HEADLIGHT_LM)}" radius="0.01" cone_angle="100.0"/>\n'
  f'\t\t\t<color temperature="5600.0"/>\n'
  f'\t\t\t<origin {light_origin}/>\n'
  f'\t\t</light>\n\n')
w('\t\t<world_transform xyz="$(arg position)" rpy="$(arg orientation)"/>\n\n')
# Commands as the real robot takes them: amphix_control_msgs/ActuatorCmd, units from head to
# tail, each with its left and right screw and the yaw and pitch joint behind it. ActuatorCmd turns
# the joints the other way than the URDF (joint_signs of asr_sdm_control_manager in amphix_robo).
CMD_JOINT_SIGN = -1
num_units = len(servo_joints) // 2 + 1
if len(servo_joints) % 2 or len(rotor_joints) != 2 * num_units:
    sys.exit(f'{len(servo_joints)} body joints and {len(rotor_joints)} rotors do not make a chain of units')
w('\t\t<ros_actuator_cmd_subscriber topic="/robot/$(arg vehicle_name)/actuator_cmd">\n')
for unit in range(num_units):
    w(f'\t\t\t<unit id="{unit}">\n')
    for side, (name, _, rotor) in zip(('left', 'right'), rotor_joints[2 * unit:2 * unit + 2]):
        if not rotor.startswith(f'screw_rotor_{side}_'):
            sys.exit(f'{rotor} should be the {side} rotor of unit {unit}')
        w(f'\t\t\t\t<screw name="{name}"/>\n')
    for name, _ in servo_joints[2 * unit:2 * unit + 2]:
        w(f'\t\t\t\t<joint name="{name}" sign="{CMD_JOINT_SIGN}"/>\n')
    w('\t\t\t</unit>\n')
w('\t\t</ros_actuator_cmd_subscriber>\n')
w('\t\t<ros_publisher servos="/robot/$(arg vehicle_name)/joint_states"/>\n')
w('\t\t<!-- TF world_ned -> $(arg vehicle_name)/base_link, for the camera pose. -->\n')
w('\t\t<ros_base_link_transform publish="true"/>\n')
w('\t</robot>\n</scenario>\n')

with open(out_path, 'w') as f:
    f.write(''.join(out))
print(f'wrote {out_path}: {len(servo_joints)} body servos, {len(rotor_joints)} rotors')
m = sum(v[0] for v in VOLUMES.values())
b = sum(v[1] for v in VOLUMES.values()) * 1031.0
print(f'total mass {m:.3f} kg, buoyancy (seawater) {b:.3f} kg')
