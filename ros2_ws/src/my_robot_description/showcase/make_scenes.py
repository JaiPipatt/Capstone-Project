#!/usr/bin/env python3
"""Pose the modules into showcase shapes and render pictures of them in Gazebo.

The shapes live in shapes.yaml next to this script. For each shape this writes a
static Gazebo world (no physics, so nothing falls over) and renders it headless
with a camera:

    out/<shape>/<view>_floor.png    grey floor + light sky, with shadows
    out/<shape>/<view>_key.png      chroma-green backdrop, no floor
    out/<shape>/<view>_cutout.png   the key render with the green made transparent:
                                    drop this into an AI background generator

Usage (source the workspace first, xacro needs to find the package):
    python3 make_scenes.py                    # every shape
    python3 make_scenes.py periscope walker   # some shapes
    python3 make_scenes.py walker --gui       # open in Gazebo to frame it by hand
                                              # (Screenshot button -> ~/.ignition/gui/pictures)
    python3 make_scenes.py --size 3840x2160   # bigger images

Module geometry comes from the URDF (xacro), so the poses follow the real meshes.
Faces: T = front (pan face, moves with tilt and pan), B = back, L = left, R = right.
"""
import argparse
import glob
import math
import os
import random
import shutil
import signal
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
KEY = (0.0, 1.0, 0.0)          # chroma backdrop colour
FACE_HALF = 0.107 / 2          # module width / 2 (grid in algo config)


# ------------------------------------------------------------------ transforms
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def axis_angle(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
    return T


def pose_str(T):
    R = T[:3, :3]
    if abs(R[2, 0]) > 0.999999:  # gimbal lock: pitch = +-90, put everything in roll
        pitch = -math.copysign(math.pi / 2, R[2, 0])
        yaw = 0.0
        roll = math.atan2(R[0, 1], R[1, 1]) if R[2, 0] < 0 else math.atan2(-R[0, 1], R[1, 1])
    else:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.asin(-R[2, 0])
        yaw = math.atan2(R[1, 0], R[0, 0])
    x, y, z = T[:3, 3]
    return f'{x:.5f} {y:.5f} {z:.5f} {roll:.5f} {pitch:.5f} {yaw:.5f}'


def floats(s, n=3):
    return [float(v) for v in s.split()] if s else [0.0] * n


# ------------------------------------------------------------------ robot model
class Module:
    """One module's links, joints and mesh vertices, read from the URDF."""

    def __init__(self):
        urdf = subprocess.run(['xacro', os.path.join(PKG, 'urdf', 'my_robot.urdf.xacro')],
                              check=True, capture_output=True, text=True).stdout
        root = ET.fromstring(urdf)
        colors = {m.get('name'): floats(m.find('color').get('rgba'), 4)
                  for m in root.findall('material') if m.find('color') is not None}
        self.visuals = {}  # link -> (mesh path, origin T, rgba)
        for link in root.findall('link'):
            v = link.find('visual')
            if v is None:
                continue
            o = v.find('origin')
            T = tf(floats(o.get('xyz')), floats(o.get('rpy'))) if o is not None else np.eye(4)
            mesh = v.find('geometry/mesh').get('filename').replace('package://my_robot_description', PKG)
            mat = v.find('material')
            rgba = colors.get(mat.get('name'), [0.7, 0.7, 0.7, 1]) if mat is not None else [0.7, 0.7, 0.7, 1]
            if mat is not None and mat.find('color') is not None:
                rgba = floats(mat.find('color').get('rgba'), 4)
            self.visuals[link.get('name')] = (mesh, T, rgba)
        self.joints = {}  # child -> (name, parent, origin T, axis)
        for j in root.findall('joint'):
            o = j.find('origin')
            ax = j.find('axis')
            self.joints[j.find('child').get('link')] = (
                j.get('name'), j.find('parent').get('link'),
                tf(floats(o.get('xyz')), floats(o.get('rpy'))),
                floats(ax.get('xyz')) if ax is not None else [1, 0, 0])
        self.verts = {}
        for link, (mesh, _, _) in self.visuals.items():
            vs = [list(map(float, l.split()[1:4])) for l in open(mesh) if l.startswith('v ')]
            self.verts[link] = np.hstack([np.array(vs), np.ones((len(vs), 1))])
        # docking centre: on the wheel axle
        self.center = self.joints['tilt_body'][2][:3, 3].copy()

    def link_frames(self, tilt, pan):
        q = {'tilt_body_joint': tilt, 'pan_face_joint': pan}
        frames = {'base_link': np.eye(4)}
        todo = dict(self.joints)
        while todo:
            for child, (name, parent, T, axis) in list(todo.items()):
                if parent in frames:
                    frames[child] = frames[parent] @ T @ axis_angle(axis, q.get(name, 0.0))
                    del todo[child]
        return frames

    def face(self, face, tilt, pan):
        """Face frame in base_link: origin on the face, x pointing out of the module."""
        c = self.center
        if face == 'T':
            frames = self.link_frames(tilt, pan)
            return frames['pan_face']  # its origin is the outer surface, x points forward
        xyz, yaw = {'B': ((-FACE_HALF, 0, 0), math.pi),
                    'L': ((0, FACE_HALF, 0), math.pi / 2),
                    'R': ((0, -FACE_HALF, 0), -math.pi / 2)}[face]
        return tf(c + np.array(xyz), (0, 0, yaw))


# ------------------------------------------------------------------ shape layout
def layout(model, shape):
    """World transform of every module's base_link, after docking and grounding."""
    mods = shape['modules']
    by_name = {m['name']: m for m in mods}
    world, comp = {}, {}
    pending = list(mods)
    while pending:
        progress = False
        for m in list(pending):
            tilt = math.radians(m.get('tilt', 0))
            pan = math.radians(m.get('pan', 0))
            if 'dock' in m:
                parent, pface, myface = m['dock']
                if parent not in world:
                    continue
                pm = by_name[parent]
                Fp = model.face(pface, math.radians(pm.get('tilt', 0)), math.radians(pm.get('pan', 0)))
                Fc = model.face(myface, tilt, pan)
                twist = axis_angle([1, 0, 0], math.radians(m.get('twist', 0)))
                world[m['name']] = world[parent] @ Fp @ twist @ tf(rpy=(0, 0, math.pi)) @ np.linalg.inv(Fc)
                comp[m['name']] = comp[parent]
            else:
                x, y, z, r, p, yw = (list(m.get('pose', [])) + [0] * 6)[:6]
                world[m['name']] = tf((x, y, z), tuple(math.radians(a) for a in (r, p, yw)))
                comp[m['name']] = m['name']
            pending.remove(m)
            progress = True
        if not progress:
            sys.exit(f"[{shape['name']}] dock parent missing for: {[m['name'] for m in pending]}")

    # Ground each connected group: shift it so its lowest mesh point sits at z = ground
    for root in {c for c in comp.values()}:
        g = by_name[root].get('ground')
        if g is None:
            continue
        members = [n for n, c in comp.items() if c == root]
        zmin = min(points(model, world[n], by_name[n])[:, 2].min() for n in members)
        for n in members:
            world[n][2, 3] += g - zmin
    return world


def points(model, T, m):
    frames = model.link_frames(math.radians(m.get('tilt', 0)), math.radians(m.get('pan', 0)))
    out = []
    for link, V in model.verts.items():
        out.append((T @ frames[link] @ model.visuals[link][1] @ V.T).T[:, :3])
    return np.vstack(out)


# ------------------------------------------------------------------ props
def expand_props(props):
    out = []
    for p in props or []:
        if p['type'] == 'rubble':
            rng = random.Random(p.get('seed', 0))
            cx, cy = p['center'][:2]
            lo, hi = p.get('size', [0.03, 0.08])
            for _ in range(p.get('count', 12)):
                a, r = rng.uniform(0, 2 * math.pi), p['radius'] * math.sqrt(rng.random())
                s = [rng.uniform(lo, hi) for _ in range(3)]
                s[2] *= 0.6
                out.append({'type': 'box', 'size': s,
                            'pose': [cx + r * math.cos(a), cy + r * math.sin(a), p.get('z', 0) + s[2] / 2 * 0.8,
                                     rng.uniform(-15, 15), rng.uniform(-15, 15), rng.uniform(0, 180)],
                            'color': p.get('color', [0.55, 0.52, 0.48])})
        else:
            out.append(p)
    return out


def prop_corners(p):
    T = tf(p['pose'][:3], tuple(math.radians(a) for a in p['pose'][3:6]))
    if p['type'] == 'box':
        h = np.array(p['size']) / 2
    else:
        h = np.array([p['radius'], p['radius'], p['length'] / 2])
    c = np.array([[sx * h[0], sy * h[1], sz * h[2], 1] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return (T @ c.T).T[:, :3]


# ------------------------------------------------------------------ cameras
def look_at(eye, target):
    d = np.asarray(target, float) - np.asarray(eye, float)
    d /= np.linalg.norm(d)
    return tf(eye, (0, -math.asin(d[2]), math.atan2(d[1], d[0])))


def auto_views(pts, hfov, aspect):
    lo, hi = pts.min(0), pts.max(0)
    c = (lo + hi) / 2
    radius = np.linalg.norm(hi - lo) / 2
    vfov = 2 * math.atan(math.tan(hfov / 2) / aspect)
    dist = radius / math.sin(min(hfov, vfov) / 2) * 0.75
    views = {}
    for name, az, el in (('hero', -50, 18), ('side', -90, 8), ('high', -35, 40), ('back', 140, 22)):
        a, e = math.radians(az), math.radians(el)
        eye = c + dist * np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
        views[name] = {'eye': eye.tolist(), 'target': c.tolist()}
    return views


# ------------------------------------------------------------------ SDF
def mat_xml(rgb):
    r, g, b = rgb[:3]
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.2 0.2 0.2 1</specular></material>')


def world_sdf(model, shape, world, props, views, variant, size, hfov, out_dir):
    W, H = size
    vis = []
    for m in shape['modules']:
        frames = model.link_frames(math.radians(m.get('tilt', 0)), math.radians(m.get('pan', 0)))
        for link, (mesh, Tv, rgba) in model.visuals.items():
            T = world[m['name']] @ frames[link] @ Tv
            vis.append(f'''      <visual name="{m['name']}_{link}"><pose>{pose_str(T)}</pose>
        <geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>{mat_xml(rgba)}</visual>''')
    for i, p in enumerate(props):
        T = tf(p['pose'][:3], tuple(math.radians(a) for a in p['pose'][3:6]))
        geo = (f"<box><size>{' '.join(map(str, p['size']))}</size></box>" if p['type'] == 'box' else
               f"<cylinder><radius>{p['radius']}</radius><length>{p['length']}</length></cylinder>")
        vis.append(f'''      <visual name="prop_{i}"><pose>{pose_str(T)}</pose>
        <geometry>{geo}</geometry>{mat_xml(p.get('color', [0.6, 0.6, 0.6]))}</visual>''')

    floor = variant == 'floor'
    bg = '0.92 0.93 0.95 1' if floor else f'{KEY[0]} {KEY[1]} {KEY[2]} 1'
    floor_xml = '''
    <model name="floor"><static>true</static><link name="l"><visual name="v">
      <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
      <material><ambient>0.75 0.75 0.75 1</ambient><diffuse>0.75 0.75 0.75 1</diffuse></material>
    </visual></link></model>''' if floor else ''
    cams = []
    for name, v in views.items():
        path = os.path.join(out_dir, f'_raw_{name}_{variant}')
        cams.append(f'''      <sensor name="cam_{name}" type="camera">
        <pose>{pose_str(look_at(v['eye'], v['target']))}</pose>
        <always_on>1</always_on><update_rate>4</update_rate>
        <camera><horizontal_fov>{v.get('hfov', hfov)}</horizontal_fov>
          <image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
          <clip><near>0.01</near><far>50</far></clip>
          <save enabled="true"><path>{path}</path></save></camera>
      </sensor>''')
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="showcase">
    <physics name="p" type="ode"><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene><ambient>0.45 0.45 0.45 1</ambient><background>{bg}</background>
      <grid>false</grid><shadows>{'true' if floor else 'false'}</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows>
      <pose>0 0 5 0 0 0</pose><diffuse>0.9 0.88 0.85 1</diffuse><specular>0.3 0.3 0.3 1</specular>
      <direction>-0.4 0.5 -0.9</direction></light>
    <light type="directional" name="fill"><cast_shadows>false</cast_shadows>
      <pose>0 0 5 0 0 0</pose><diffuse>0.35 0.37 0.42 1</diffuse><specular>0 0 0 1</specular>
      <direction>0.5 -0.6 -0.4</direction></light>{floor_xml}
    <model name="shape"><static>true</static>
      <link name="body">
{chr(10).join(vis)}
      </link>
    </model>
    <model name="cameras"><static>true</static><link name="l">
{chr(10).join(cams)}
    </link></model>
  </world>
</sdf>
'''


# ------------------------------------------------------------------ render + key
def render(world_file, views, timeout, headless):
    """Run the world headless. Fortress only renders a camera while something
    subscribes to its image topic (<save> alone is not enough), so subscribe to
    each one until it has delivered a few frames, then stop Gazebo."""
    env = dict(os.environ)
    env['IGN_GAZEBO_RESOURCE_PATH'] = os.path.dirname(PKG) + ':' + env.get('IGN_GAZEBO_RESOURCE_PATH', '')
    cmd = ['ign', 'gazebo', '-s', '-r', world_file] + (['--headless-rendering'] if headless else [])
    gz = subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subs = [subprocess.Popen(['ign', 'topic', '-e', '-n', '4', '-t',
                              f'/world/showcase/model/cameras/link/l/sensor/cam_{v}/image'],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for v in views]
    try:
        for s in subs:
            s.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        print('   (timed out waiting for camera frames)')
    for s in subs:
        s.kill()
    gz.send_signal(signal.SIGINT)
    try:
        gz.wait(timeout=10)
    except subprocess.TimeoutExpired:
        gz.kill()


def chroma_key(src, dst):
    from PIL import Image
    a = np.asarray(Image.open(src).convert('RGB')).astype(float) / 255
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    spill = g - np.maximum(r, b)                       # 1 on pure key green, ~0 on the robot
    alpha = 1 - np.clip((spill - 0.15) / 0.6, 0, 1)
    g2 = np.minimum(g, np.maximum(r, b))               # remove green fringe on edges
    rgba = np.dstack([r, g2, b, alpha])
    Image.fromarray((rgba * 255).astype(np.uint8), 'RGBA').save(dst)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('shapes', nargs='*', help='shape names (default: all)')
    ap.add_argument('--config', default=os.path.join(HERE, 'shapes.yaml'))
    ap.add_argument('--out', default=os.path.join(HERE, 'out'))
    ap.add_argument('--size', default='1920x1080', help='WIDTHxHEIGHT')
    ap.add_argument('--hfov', type=float, default=0.75, help='camera horizontal FOV [rad]')
    ap.add_argument('--gui', action='store_true', help='open the floor world in Gazebo instead of rendering')
    ap.add_argument('--worlds-only', action='store_true', help='write the .sdf worlds, do not render')
    ap.add_argument('--timeout', type=float, default=60)
    ap.add_argument('--no-headless', action='store_true',
                    help='render through the X display instead of EGL (if headless gives no images)')
    args = ap.parse_args()

    size = tuple(int(v) for v in args.size.lower().split('x'))
    cfg = yaml.safe_load(open(args.config))
    shapes = [s for s in cfg['shapes'] if not args.shapes or s['name'] in args.shapes]
    if not shapes:
        sys.exit(f'no such shape; have: {[s["name"] for s in cfg["shapes"]]}')
    model = Module()

    for shape in shapes:
        name = shape['name']
        out_dir = os.path.join(args.out, name)
        os.makedirs(out_dir, exist_ok=True)
        world = layout(model, shape)
        props = expand_props(shape.get('props'))
        pts = np.vstack([points(model, world[m['name']], m) for m in shape['modules']])
        print(f'[{name}] {len(shape["modules"])} modules, bbox '
              f'{np.round(pts.min(0), 3).tolist()} .. {np.round(pts.max(0), 3).tolist()}')
        for m in shape['modules']:
            print(f'   {m["name"]:10s} at {np.round(world[m["name"]][:3, 3], 3).tolist()}')
        frame_pts = np.vstack([pts] + [prop_corners(p) for p in props if p.get('frame', True)])
        views = auto_views(frame_pts, args.hfov, size[0] / size[1]) if shape.get('auto_views', True) else {}
        views.update(shape.get('cameras') or {})

        files = {}
        for variant in ('floor', 'key'):
            files[variant] = os.path.join(out_dir, f'world_{variant}.sdf')
            with open(files[variant], 'w') as f:
                f.write(world_sdf(model, shape, world, props, views, variant, size, args.hfov, out_dir))

        if args.gui:
            env = dict(os.environ)
            env['IGN_GAZEBO_RESOURCE_PATH'] = os.path.dirname(PKG)
            subprocess.run(['ign', 'gazebo', files['floor'], '--gui-config',
                            os.path.join(PKG, 'config', 'gui.config')], env=env)
            continue
        if args.worlds_only:
            continue

        for old in glob.glob(os.path.join(out_dir, '*.png')):
            os.remove(old)
        for variant in ('floor', 'key'):
            render(files[variant], views, args.timeout, not args.no_headless)
            for view in views:
                raw = os.path.join(out_dir, f'_raw_{view}_{variant}')
                shots = sorted(glob.glob(os.path.join(raw, '*.png')), key=os.path.getmtime)
                if not shots:
                    print(f'   !! no image for {view}/{variant} (see gazebo output: run with --gui to debug)')
                    continue
                dst = os.path.join(out_dir, f'{view}_{variant}.png')
                shutil.copy(shots[-1], dst)
                shutil.rmtree(raw)
                if variant == 'key':
                    chroma_key(dst, os.path.join(out_dir, f'{view}_cutout.png'))
        print(f'   -> {out_dir}')


if __name__ == '__main__':
    main()
