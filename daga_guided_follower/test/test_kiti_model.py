#!/usr/bin/env python3
"""Unit tests for the KITI look (v0.3.3, display only; v0.3.4: footprint.yaml follows it; v0.3.5: logo
on both side walls; v0.3.6: colours as in the pictures of the robot, with the blue lower band as
paint on the shell). No ROS master, no Gazebo, no RViz:
    python3 -m unittest discover -s test -p "test_kiti_model.py" -v      (from the package folder)

Covers kiti_model.py (URDF -> where every part sits, simulator model with the KITI picture,
standing-still URDF for RViz, STL and Collada reader), kiti_logo.py (the logo plates),
kiti_paint.py (the paint of the lower band), the drawing of scripts/kiti_model_check.py, and guards
the launch / RViz files:
  * the picture never changes the simulated vehicle (physics, LiDAR, IMU, ArduPilot plugin),
  * rover_model defaults to kiti since 2026-12-18 (user); rover_model:=box gives the plain rover,
  * the display files start no node that plans, steers or sends a command.
Tests that need kiti_description or daga_simulation next to this package are skipped without them.
"""
import importlib.util
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
SRC = os.path.abspath(os.path.join(PKG, '..'))
sys.path.insert(0, os.path.join(PKG, 'src'))

from daga_guided_follower import kiti_model as km  # noqa: E402
from daga_guided_follower import kiti_logo as kl  # noqa: E402
from daga_guided_follower import kiti_paint as kp  # noqa: E402
from daga_guided_follower import kiti_wheel as kw  # noqa: E402

KITI_XACRO = os.path.join(SRC, 'kiti_description', 'urdf', 'kiti.xacro')
KITI_MESHES = os.path.join(SRC, 'kiti_description', 'meshes')
LOOK_URDF = os.path.join(PKG, 'urdf', 'kiti_look.urdf')
SIM_SDF = os.path.join(SRC, 'daga_simulation', 'models', 'kiti_rover_sim', 'model.sdf')
USER_LOGO = os.path.join(SRC, 'kiti_description', 'Kiti-Logo.png')
MESHES = os.path.join(PKG, 'meshes')
BODY_PARTS = ('Front_part_01', 'Body_rear_02')              # the printed shell the logo lies on


def read(path):
    with open(path) as f:
        return f.read()


def finder(pkg):
    return os.path.join(SRC, pkg)


URDF = """<?xml version="1.0"?>
<robot name="toy">
  <material name="silver"><color rgba="0.7 0.7 0.7 1"/></material>
  <link name="base_link">
    <inertial><origin xyz="0.1 0 0.2" rpy="0 0 0"/><mass value="5"/></inertial>
    <visual><origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="package://toy_description/meshes/base_link.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="silver"/></visual>
  </link>
  <link name="arm">
    <visual><origin xyz="0.5 0 0" rpy="0 0 0"/><geometry><box size="0.2 0.1 0.05"/></geometry>
      <material name="red"><color rgba="1 0 0 1"/></material></visual>
  </link>
  <link name="hand">
    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><cylinder radius="0.03" length="0.1"/></geometry></visual>
  </link>
  <!-- a part exported the Fusion 360 way: the joint is somewhere odd and the visual is shifted back by it -->
  <link name="wheel_cad">
    <inertial><origin xyz="-0.9 1.2 -0.1" rpy="0 0 0"/><mass value="2"/></inertial>
    <visual><origin xyz="-1.0 1.0 -0.2" rpy="0 0 0"/>
      <geometry><mesh filename="package://toy_description/meshes/wheel_cad.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="silver"/></visual>
  </link>
  <joint name="base to arm" type="continuous">
    <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/><parent link="base_link"/><child link="arm"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="arm_to_hand" type="fixed">
    <origin xyz="1 0 0.3" rpy="0 0 0"/><parent link="arm"/><child link="hand"/>
  </joint>
  <joint name="Revolute 3" type="continuous">
    <origin xyz="1.0 -1.0 0.2" rpy="0 0 0"/><parent link="base_link"/><child link="wheel_cad"/><axis xyz="0 -1 0"/>
  </joint>
  <transmission name="t"><type>transmission_interface/SimpleTransmission</type></transmission>
  <gazebo><plugin name="control" filename="libgazebo_ros_control.so"/></gazebo>
  <gazebo reference="base_link"><mu1>0.2</mu1></gazebo>
</robot>
"""

SDF = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="rover">
    <link name="base_link">
      <pose>0 0 0.15 0 0 0</pose>
      <inertial><mass>12.0</mass></inertial>
      <collision name="c"><geometry><box><size>0.6 0.4 0.15</size></box></geometry></collision>
      <visual name="chassis_visual"><geometry><box><size>0.6 0.4 0.15</size></box></geometry></visual>
      <sensor name="imu_sensor" type="imu"><pose>0 0 0 3.141593 0 0</pose></sensor>
    </link>
    <link name="wheel">
      <pose>0.2 0.25 0.1 -1.5707963 0 0</pose>
      <collision name="c"><geometry><cylinder><radius>0.1</radius><length>0.06</length></cylinder></geometry></collision>
      <visual name="v"><geometry><cylinder><radius>0.1</radius><length>0.06</length></cylinder></geometry></visual>
    </link>
    <joint name="wheel_joint" type="revolute"><parent>base_link</parent><child>wheel</child>
      <axis><xyz>0 1 0</xyz></axis></joint>
    <link name="laser_link">
      <pose>0.1 0 0.33 0 0 0</pose>
      <visual name="v"><geometry><cylinder><radius>0.04</radius><length>0.05</length></cylinder></geometry></visual>
      <sensor name="lidar" type="ray"><update_rate>10</update_rate></sensor>
    </link>
    <plugin name="ap" filename="libArduPilotPlugin.so"><fdm_port_in>9002</fdm_port_in></plugin>
  </model>
</sdf>
"""


def visual_poses(sdf_text, link='base_link'):
    root = ET.fromstring(sdf_text)
    out = {}
    for l in root.iter('link'):
        if l.get('name') == link:
            for v in l.findall('visual'):
                out[v.get('name')] = [float(x) for x in v.find('pose').text.split()] if v.find('pose') is not None else None
    return out


class TestPoseMath(unittest.TestCase):
    def test_round_trip(self):
        rng = np.random.RandomState(1)
        for _ in range(200):
            xyz = rng.uniform(-2, 2, 3)
            rpy = (rng.uniform(-3.1, 3.1), rng.uniform(-1.5, 1.5), rng.uniform(-3.1, 3.1))
            T = km.pose_matrix(xyz, rpy)
            self.assertTrue(np.allclose(T[:3, :3].dot(T[:3, :3].T), np.eye(3), atol=1e-12))
            self.assertTrue(np.allclose(km.pose_matrix(km.matrix_pose(T)[:3], km.matrix_pose(T)[3:]), T, atol=1e-9))

    def test_yaw_turns_x_to_y(self):
        T = km.pose_matrix((0, 0, 0), (0, 0, 0.5 * math.pi))
        self.assertTrue(np.allclose(T[:3, :3].dot([1, 0, 0]), [0, 1, 0], atol=1e-12))

    def test_straight_up(self):
        T = km.pose_matrix((0, 0, 0), (0.0, 0.5 * math.pi, 0.3))
        self.assertTrue(np.allclose(km.pose_matrix((0, 0, 0), km.matrix_pose(T)[3:]), T, atol=1e-9))


class TestLoadUrdf(unittest.TestCase):
    def setUp(self):
        self.m = km.load_urdf(URDF)
        self.v = {v['link']: v for v in self.m['visuals']}

    def test_tree(self):
        self.assertEqual(self.m['name'], 'toy')
        self.assertEqual(self.m['root'], 'base_link')
        self.assertEqual(sorted(self.m['links']), ['arm', 'base_link', 'hand', 'wheel_cad'])
        self.assertEqual(self.m['links']['arm']['joint'], 'base to arm')      # a space in the name is kept
        self.assertEqual(self.m['links']['hand']['parent'], 'arm')
        self.assertEqual(self.m['links']['hand']['joint_type'], 'fixed')

    def test_part_positions_follow_the_joint_chain(self):
        # arm frame: at (1,0,0) turned 90 deg left, its visual 0.5 m along its own x = base +y
        self.assertTrue(np.allclose(self.v['arm']['T'][:3, 3], [1.0, 0.5, 0.0], atol=1e-9))
        self.assertAlmostEqual(km.matrix_pose(self.v['arm']['T'])[5], 0.5 * math.pi, places=9)
        # hand: 1 m further along the arm's x (= base +y), 0.3 up
        self.assertTrue(np.allclose(self.v['hand']['T'][:3, 3], [1.0, 1.0, 0.3], atol=1e-9))

    def test_fusion_style_part_sits_where_the_cad_put_it(self):
        # joint origin and visual origin cancel: the mesh is drawn in CAD coordinates
        self.assertTrue(np.allclose(self.v['wheel_cad']['T'], np.eye(4), atol=1e-12))
        self.assertTrue(np.allclose(self.m['links']['wheel_cad']['com'], [0.1, 0.2, 0.1], atol=1e-12))

    def test_geometry_and_colour(self):
        self.assertEqual(self.v['base_link']['kind'], 'mesh')
        self.assertEqual(self.v['base_link']['uri'], 'package://toy_description/meshes/base_link.stl')
        self.assertEqual(self.v['base_link']['scale'], (0.001, 0.001, 0.001))
        self.assertEqual(self.v['base_link']['rgba'], (0.7, 0.7, 0.7, 1.0))     # by material name
        self.assertEqual(self.v['arm']['rgba'], (1.0, 0.0, 0.0, 1.0))           # inline colour
        self.assertEqual(self.v['arm']['size'], (0.2, 0.1, 0.05))
        self.assertEqual((self.v['hand']['radius'], self.v['hand']['length']), (0.03, 0.1))
        self.assertIsNone(self.v['hand']['rgba'])

    def test_bad_urdf(self):
        with self.assertRaises(ValueError):
            km.load_urdf('<sdf/>')
        with self.assertRaises(ValueError):                 # two roots
            km.load_urdf('<robot name="x"><link name="a"/><link name="b"/></robot>')
        with self.assertRaises(ValueError):                 # a loop has no root
            km.load_urdf('<robot name="x"><link name="a"/><link name="b"/>'
                         '<joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint>'
                         '<joint name="j2" type="fixed"><parent link="b"/><child link="a"/></joint></robot>')

    def test_resolve_uri(self):
        f = lambda p: '/ws/src/' + p                        # noqa: E731
        self.assertEqual(km.resolve_uri('package://toy/meshes/a.stl', f), '/ws/src/toy/meshes/a.stl')
        self.assertEqual(km.resolve_uri('file:///tmp/a.stl', f), '/tmp/a.stl')
        self.assertEqual(km.resolve_uri('/tmp/a.stl', f), '/tmp/a.stl')
        self.assertIsNone(km.resolve_uri('model://x/a.stl', f))

        def missing(p):
            raise KeyError(p)
        self.assertIsNone(km.resolve_uri('package://nope/a.stl', missing))


class TestSimModel(unittest.TestCase):
    def setUp(self):
        self.m = km.load_urdf(URDF)
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)
        os.makedirs(os.path.join(self.tmp, 'toy_description', 'meshes'))
        for n in ('base_link', 'wheel_cad'):
            write_stl(os.path.join(self.tmp, 'toy_description', 'meshes', n + '.stl'), BOX_MM)
        self.find = lambda p: os.path.join(self.tmp, p)

    def test_only_the_look_changes(self):
        sdf, rep = km.sim_model_with_visuals(SDF, self.m, self.find)
        self.assertEqual(km.physics_signature(sdf), km.physics_signature(SDF))
        self.assertEqual(sorted(rep['removed']), ['base_link/chassis_visual', 'laser_link/v', 'wheel/v'])
        self.assertEqual(len(rep['added']), 4)
        self.assertEqual(rep['missing'], [])
        root = ET.fromstring(sdf)
        self.assertEqual(len(list(root.iter('collision'))), 2)
        self.assertEqual(len(list(root.iter('sensor'))), 2)
        self.assertEqual(len(list(root.iter('plugin'))), 1)
        self.assertEqual(len(list(root.iter('joint'))), 1)
        for l in root.iter('link'):                          # every picture part rides on the body
            self.assertEqual(len(l.findall('visual')), 4 if l.get('name') == 'base_link' else 0)

    def test_move_link_moves_only_that_link(self):
        moved = km.move_link(SDF, 'laser_link', (0.196, 0.0, 0.645))
        root = ET.fromstring(moved)
        pose = [l.find('pose').text for l in root.iter('link') if l.get('name') == 'laser_link'][0]
        self.assertEqual([float(v) for v in pose.split()][:3], [0.196, 0.0, 0.645])
        self.assertNotEqual(km.physics_signature(moved), km.physics_signature(SDF))
        # every other link, the sensor itself and the plugins are as they were
        old = [l.find('pose').text for l in ET.fromstring(SDF).iter('link') if l.get('name') == 'laser_link'][0]
        self.assertEqual(km.physics_signature(moved.replace(pose, old)), km.physics_signature(SDF))
        # the picture on a model with the moved LiDAR changes nothing else either
        sdf, _ = km.sim_model_with_visuals(moved, self.m, self.find)
        self.assertEqual(km.physics_signature(sdf), km.physics_signature(moved))
        with self.assertRaises(ValueError):
            km.move_link(SDF, 'no_such_link', (0, 0, 0))

    def test_signature_notices_a_physics_change(self):
        for old, new in (('<mass>12.0</mass>', '<mass>12.5</mass>'), ('0.6 0.4 0.15</size></box></geometry></collision>',
                                                                        '0.7 0.4 0.15</size></box></geometry></collision>'),
                         ('<fdm_port_in>9002', '<fdm_port_in>9012'), ('<update_rate>10', '<update_rate>5'),
                         ('<xyz>0 1 0</xyz>', '<xyz>0 -1 0</xyz>')):
            self.assertIn(old, SDF)
            self.assertNotEqual(km.physics_signature(SDF.replace(old, new)), km.physics_signature(SDF), old)
        # a different look alone does not change it
        self.assertEqual(km.physics_signature(SDF.replace('<visual name="v">', '<visual name="w">')),
                         km.physics_signature(SDF))

    def test_parts_are_placed_on_the_ground_frame(self):
        sdf, _ = km.sim_model_with_visuals(SDF, self.m, self.find)
        p = visual_poses(sdf)
        # the body link is 0.15 m above the model frame; the URDF root is laid on the model frame
        self.assertTrue(np.allclose(p['kiti_base_link_0'], [0, 0, -0.15, 0, 0, 0], atol=1e-6))
        self.assertTrue(np.allclose(p['kiti_wheel_cad_0'], [0, 0, -0.15, 0, 0, 0], atol=1e-6))
        self.assertTrue(np.allclose(p['kiti_arm_0'], [1.0, 0.5, -0.15, 0, 0, 0.5 * math.pi], atol=1e-6))

    def test_offset_and_turning_round(self):
        sdf, _ = km.sim_model_with_visuals(SDF, self.m, self.find, offset_xyz=(0.1, 0.0, 0.02), offset_yaw=math.pi)
        self.assertEqual(km.physics_signature(sdf), km.physics_signature(SDF))
        p = visual_poses(sdf)
        self.assertTrue(np.allclose(p['kiti_base_link_0'][:3], [0.1, 0.0, -0.13], atol=1e-6))
        self.assertAlmostEqual(abs(p['kiti_base_link_0'][5]), math.pi, places=5)
        self.assertTrue(np.allclose(p['kiti_arm_0'][:3], [0.1 - 1.0, -0.5, -0.13], atol=1e-6))   # mirrored through the middle

    def test_mesh_files(self):
        sdf, rep = km.sim_model_with_visuals(SDF, self.m, self.find)
        uris = [u.text for u in ET.fromstring(sdf).iter('uri')]
        self.assertEqual(len(uris), 2)
        for u in uris:
            self.assertTrue(u.startswith('file:///'), u)
            self.assertTrue(os.path.isfile(u[len('file://'):]), u)
        scales = [s.text for s in ET.fromstring(sdf).iter('scale')]
        self.assertEqual(scales, ['0.001 0.001 0.001'] * 2)
        os.remove(os.path.join(self.tmp, 'toy_description', 'meshes', 'wheel_cad.stl'))
        _, rep = km.sim_model_with_visuals(SDF, self.m, self.find)
        self.assertEqual([(m[0], m[1]) for m in rep['missing']],
                         [('wheel_cad', 'package://toy_description/meshes/wheel_cad.stl')])
        self.assertEqual([m[0] for m in km.missing_meshes(self.m, self.find)], ['wheel_cad'])

    def test_keep_some_plain_visuals(self):
        sdf, rep = km.sim_model_with_visuals(SDF, self.m, self.find, strip_links=['base_link', 'wheel'])
        self.assertEqual(sorted(rep['removed']), ['base_link/chassis_visual', 'wheel/v'])
        self.assertEqual(list(visual_poses(sdf, 'laser_link')), ['v'])
        self.assertEqual(km.physics_signature(sdf), km.physics_signature(SDF))

    def test_unknown_link(self):
        with self.assertRaises(ValueError):
            km.sim_model_with_visuals(SDF, self.m, self.find, mount_link='chassis')
        with self.assertRaises(ValueError):
            km.sim_model_with_visuals('<sdf version="1.6"><world name="w"/></sdf>', self.m, self.find)


class TestFreeze(unittest.TestCase):
    def test_every_joint_fixed_nothing_else_moved(self):
        frozen = km.freeze_joints(URDF)
        r = ET.fromstring(frozen)
        self.assertEqual([j.get('type') for j in r.findall('joint')], ['fixed'] * 3)
        self.assertEqual([j.get('name') for j in r.findall('joint')], ['base to arm', 'arm_to_hand', 'Revolute 3'])
        for j in r.findall('joint'):
            self.assertEqual(sorted(c.tag for c in j), ['child', 'origin', 'parent'])
        self.assertEqual(r.findall('transmission') + r.findall('gazebo'), [])
        self.assertEqual(list(r.iter('inertial')) + list(r.iter('collision')), [])   # a picture only
        self.assertEqual(len(list(r.iter('visual'))), len(list(ET.fromstring(URDF).iter('visual'))))
        a, b = km.load_urdf(URDF), km.load_urdf(frozen)
        self.assertEqual(sorted(a['links']), sorted(b['links']))
        for va, vb in zip(a['visuals'], b['visuals']):
            self.assertEqual((va['link'], va['kind'], va['uri'], va['rgba']), (vb['link'], vb['kind'], vb['uri'], vb['rgba']))
            self.assertTrue(np.allclose(va['T'], vb['T'], atol=1e-12))

    def test_not_a_urdf(self):
        with self.assertRaises(ValueError):
            km.freeze_joints(SDF)


BOX_MM = (-300.0, -200.0, 0.0, 300.0, 200.0, 150.0)       # a 0.6 x 0.4 x 0.15 m box in millimetres


def box_triangles(b):
    x0, y0, z0, x1, y1, z1 = b
    c = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (0, 4, 7, 3)]
    tri = []
    for q in quads:
        tri.append([c[q[0]], c[q[1]], c[q[2]]])
        tri.append([c[q[0]], c[q[2]], c[q[3]]])
    return np.array(tri, dtype=float)


def write_stl(path, b, ascii_=False):
    tri = box_triangles(b)
    if ascii_:
        with open(path, 'w') as f:
            f.write('solid box\n')
            for t in tri:
                f.write(' facet normal 0 0 0\n  outer loop\n')
                for v in t:
                    f.write('   vertex %g %g %g\n' % tuple(v))
                f.write('  endloop\n endfacet\n')
            f.write('endsolid box\n')
        return
    with open(path, 'wb') as f:
        f.write(b'binary stl made by the test'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tri)))
        for t in tri:
            f.write(struct.pack('<12fH', 0, 0, 0, *t.reshape(-1), 0))


class TestStl(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)

    def test_binary_and_ascii_agree(self):
        a, b = os.path.join(self.tmp, 'a.stl'), os.path.join(self.tmp, 'b.stl')
        write_stl(a, BOX_MM)
        write_stl(b, BOX_MM, ascii_=True)
        ta, tb = km.read_stl(a), km.read_stl(b)
        self.assertEqual(ta.shape, (12, 3, 3))
        self.assertTrue(np.allclose(ta, tb))
        self.assertTrue(np.allclose(ta.reshape(-1, 3).min(axis=0), BOX_MM[:3]))
        self.assertTrue(np.allclose(ta.reshape(-1, 3).max(axis=0), BOX_MM[3:]))

    def test_volume_and_centroid(self):
        vol, c = km.mesh_volume_centroid(box_triangles(BOX_MM))
        self.assertAlmostEqual(vol, 600.0 * 400.0 * 150.0, places=3)
        self.assertTrue(np.allclose(c, [0.0, 0.0, 75.0], atol=1e-6))
        vol, c = km.mesh_volume_centroid(box_triangles((10.0, 20.0, 30.0, 12.0, 23.0, 34.0)))   # away from the origin
        self.assertAlmostEqual(vol, 24.0, places=6)
        self.assertTrue(np.allclose(c, [11.0, 21.5, 32.0], atol=1e-9))

    def test_not_an_stl(self):
        p = os.path.join(self.tmp, 'x.stl')
        with open(p, 'w') as f:
            f.write('hello')
        with self.assertRaises(ValueError):
            km.read_stl(p)

    def test_bounds_in_metres_in_the_root_frame(self):
        os.makedirs(os.path.join(self.tmp, 'toy_description', 'meshes'))
        write_stl(os.path.join(self.tmp, 'toy_description', 'meshes', 'base_link.stl'), BOX_MM)
        m = km.load_urdf(URDF)
        b = km.bounds(m, lambda p: os.path.join(self.tmp, p))
        # wheel_cad.stl is not there; the box and the cylinder of the toy robot are built in
        self.assertEqual(sorted(k for k in b if k), ['arm_0', 'base_link_0', 'hand_0'])
        lo, hi, n = b['base_link_0']
        self.assertEqual(n, 12)
        self.assertTrue(np.allclose(lo, [-0.3, -0.2, 0.0]) and np.allclose(hi, [0.3, 0.2, 0.15]))
        # arm: a 0.2 x 0.1 x 0.05 box, turned 90 deg, centred on (1, 0.5, 0)
        self.assertTrue(np.allclose(b['arm_0'][0], [0.95, 0.4, -0.025]) and np.allclose(b['arm_0'][1], [1.05, 0.6, 0.025]))
        # hand: a cylinder r 0.03, length 0.1 along z at (1, 1, 0.3)
        self.assertTrue(np.allclose(b['hand_0'][0], [0.97, 0.97, 0.25], atol=1e-3) and np.allclose(b['hand_0'][1], [1.03, 1.03, 0.35], atol=1e-3))
        self.assertTrue(np.allclose(b[None][0], [-0.3, -0.2, -0.025]) and np.allclose(b[None][1], [1.05, 1.03, 0.35], atol=1e-3))

    def test_built_in_shapes_face_outwards(self):
        for tri, vol in ((km._unit_box(), 1.0), (km._unit_cylinder(400), math.pi)):
            v, c = km.mesh_volume_centroid(tri)
            self.assertAlmostEqual(v, vol, places=3)                   # positive volume = outward winding
            self.assertTrue(np.allclose(c, 0.0, atol=1e-9))


@unittest.skipUnless(os.path.isfile(KITI_XACRO), 'kiti_description is not in this workspace')
class TestRealKitiDescription(unittest.TestCase):
    """The description the user supplied on 2026-12-16 (a Fusion 360 export), as it is."""

    @classmethod
    def setUpClass(cls):
        try:
            cls.urdf = subprocess.check_output(['xacro', KITI_XACRO]).decode()
        except (OSError, subprocess.CalledProcessError) as e:
            raise unittest.SkipTest('xacro could not expand the description: %s' % e)
        cls.m = km.load_urdf(cls.urdf)

    def test_every_part_is_drawn_where_the_cad_put_it(self):
        # the export shifts every visual back by its joint origin, so a wrong joint origin
        # (three wheels and the two top parts have one) does not move the picture
        self.assertEqual(self.m['root'], 'base_link')
        self.assertGreaterEqual(len(self.m['visuals']), 2)
        for v in self.m['visuals']:
            self.assertEqual(v['kind'], 'mesh', v['link'])
            self.assertTrue(np.allclose(v['T'], np.eye(4), atol=1e-6), v['link'])

    def test_wheels_stand_on_the_ground_around_the_middle(self):
        wheels = [l for l in self.m['links'].values() if l['joint_type'] == 'continuous']
        com = np.array([w['com'] for w in wheels])
        self.assertGreaterEqual(len(wheels), 4)
        self.assertLess(abs(com[:, 0].mean()), 0.02)                  # root frame = middle of the robot
        self.assertLess(abs(com[:, 1].mean()), 0.02)
        self.assertTrue(np.all(com[:, 2] > 0.03) and np.all(com[:, 2] < 0.20), com[:, 2])   # axle height = wheel radius
        self.assertLess(com[:, 2].max() - com[:, 2].min(), 0.005)     # all wheels at one height

    def test_standing_still_urdf(self):
        r = ET.fromstring(km.freeze_joints(self.urdf))
        self.assertEqual({j.get('type') for j in r.findall('joint')}, {'fixed'})
        self.assertEqual(len(r.findall('link')), len(self.m['links']))

    @unittest.skipUnless(os.path.isfile(SIM_SDF), 'daga_simulation is not in this workspace')
    def test_on_the_real_simulator_model_only_the_look_changes(self):
        plain = read(SIM_SDF)
        for yaw in (0.0, math.pi):
            sdf, rep = km.sim_model_with_visuals(plain, self.m, finder, offset_yaw=yaw)
            self.assertEqual(km.physics_signature(sdf), km.physics_signature(plain))
            self.assertEqual(len(rep['added']), len(self.m['visuals']))
            self.assertEqual(len(rep['removed']), 6)                  # chassis, 4 wheels, LiDAR
            root = ET.fromstring(sdf)
            self.assertEqual(root.find('model').get('name'), 'kiti_rover_sim')
            self.assertEqual(len(list(root.iter('collision'))), 5)
            self.assertEqual([p.get('filename') for p in root.iter('plugin')],
                             ['libgazebo_ros_laser.so', 'libArduPilotPlugin.so'])
            self.assertEqual(len(root.findall('model/plugin/control')), 4)


class TestKitiLookUrdf(unittest.TestCase):
    """urdf/kiti_look.urdf: the user's STL parts put together on the frame of kiti.xacro."""

    @classmethod
    def setUpClass(cls):
        cls.text = read(LOOK_URDF)
        cls.m = km.load_urdf(cls.text)
        cls.have = os.path.isdir(KITI_MESHES) and not km.missing_meshes(cls.m, finder)
        cls.p = {}
        if cls.have:
            cls.p = {v['name']: km.visual_triangles(v, finder).reshape(-1, 3) for v in cls.m['visuals']}

    def need_meshes(self):
        if not self.have:
            self.skipTest('the STL files of kiti_description/meshes are not in this workspace')

    def test_it_is_a_picture_only(self):
        r = ET.fromstring(self.text)
        self.assertEqual([l.get('name') for l in r.findall('link')], ['base_link'])
        for tag in ('joint', 'inertial', 'collision', 'gazebo', 'transmission', 'sensor', 'plugin'):
            self.assertEqual(list(r.iter(tag)), [], tag)
        names = [v['name'] for v in self.m['visuals']]
        self.assertEqual(len(names), len(set(names)))                 # Gazebo needs unique visual names
        # 19 STL parts of the user + the paint of the lower band + 2 logo plates + 6 wheels of 3 parts
        self.assertEqual(sum(1 for v in self.m['visuals'] if v['kind'] == 'mesh'), 40)
        self.assertEqual(sum(1 for v in self.m['visuals'] if v['kind'] == 'cylinder'), 2)
        for v in self.m['visuals']:
            if v['name'].startswith(('wheel_', 'holes_', 'hub_')):
                # made by this package in the frame of one wheel, metres; only moved to its place
                self.assertTrue(v['uri'].startswith('package://daga_guided_follower/meshes/kiti_wheel_'), v['uri'])
                self.assertEqual(v['scale'], (1.0, 1.0, 1.0))
                self.assertTrue(np.allclose(v['T'][:3, :3], np.eye(3)), v['name'])
                self.assertIsNotNone(v['rgba'])
                continue
            if v['name'] == 'paint_lower_band':
                # made by this package in base_link, metres; a plain coloured part like the STL parts
                self.assertEqual(v['uri'], 'package://daga_guided_follower/meshes/' + kp.BAND_FILE)
                self.assertEqual(v['scale'], (1.0, 1.0, 1.0))
                self.assertTrue(np.allclose(v['T'], np.eye(4)))
                self.assertIsNotNone(v['rgba'])
                continue
            if v['name'] in ('logo_left', 'logo_right'):
                # the plate files bring their own picture: no colour, metres, written in base_link
                self.assertIsNone(v['rgba'], v['name'])
                self.assertEqual(v['uri'], 'package://daga_guided_follower/meshes/kiti_%s.dae' % v['name'])
                self.assertEqual(v['scale'], (1.0, 1.0, 1.0))
                self.assertTrue(np.allclose(v['T'], np.eye(4)), v['name'])
                continue
            self.assertIsNotNone(v['rgba'], v['name'])
            if v['kind'] == 'mesh':
                self.assertTrue(v['uri'].startswith('package://kiti_description/meshes/'), v['uri'])
                self.assertEqual(v['scale'], (0.001, 0.001, 0.001))    # the STL files are in millimetres
        self.assertEqual(ET.fromstring(km.freeze_joints(self.text)).findall('link')[0].get('name'), 'base_link')

    def test_footprint_yaml_is_the_outline_of_this_picture(self):
        """v0.3.4: config/nav/footprint.yaml (the body of the collision monitor) is the outline of
        the put-together robot seen from above: nothing of the picture sticks out, and the
        rectangle is nowhere more than 2 mm larger."""
        self.need_meshes()
        with open(os.path.join(PKG, 'config', 'nav', 'footprint.yaml')) as f:
            fp = np.array(yaml.safe_load(f)['footprint'], dtype=float)
        allp = np.vstack(list(self.p.values()))
        lo, hi = allp.min(axis=0), allp.max(axis=0)
        for name, edge, part in (('front', fp[:, 0].max(), hi[0]), ('rear', -fp[:, 0].min(), -lo[0]),
                                 ('left', fp[:, 1].max(), hi[1]), ('right', -fp[:, 1].min(), -lo[1])):
            self.assertGreaterEqual(edge, part - 1e-6, name)
            self.assertLess(edge - part, 0.002, name)
        # the two ends are the printed bumpers, the two sides are the wheels
        self.assertAlmostEqual(self.p['Front_bamper'][:, 0].max(), hi[0], places=6)
        self.assertAlmostEqual(self.p['Rear_bamper_09'][:, 0].min(), lo[0], places=6)
        wheels = np.vstack([v for k, v in self.p.items() if k.startswith('wheel_')])
        self.assertAlmostEqual(wheels[:, 1].max(), hi[1], places=6)
        self.assertAlmostEqual(wheels[:, 1].min(), lo[1], places=6)

    def test_stands_on_the_ground_and_is_centred(self):
        self.need_meshes()
        allp = np.vstack(list(self.p.values()))
        lo, hi = allp.min(axis=0), allp.max(axis=0)
        self.assertAlmostEqual(lo[2], 0.0, delta=0.001)               # the wheels touch the ground
        self.assertTrue(1.05 < hi[2] < 1.15, hi[2])                   # top of the flag
        self.assertTrue(-0.33 < lo[0] < -0.30 and 0.31 < hi[0] < 0.34, (lo[0], hi[0]))   # bumper to bumper 0.64 m
        self.assertTrue(-0.285 < lo[1] and hi[1] < 0.285, (lo[1], hi[1]))               # 0.56 m over the wheels
        for n in ('Front_part_01', 'Body_rear_02', 'Cover_front_04', 'Cover_rear_05', 'Chesis_07', 'Front_bamper',
                  'Rear_bamper_09', 'Front_LightCamera_mount_03', 'Lidar_mount_14'):
            mid = 0.5 * (self.p[n][:, 1].min() + self.p[n][:, 1].max())
            self.assertLess(abs(mid), 0.002, n)
        self.assertGreater(self.p['Front_bamper'][:, 0].min(), 0.2)   # the front is at +X
        self.assertLess(self.p['Rear_bamper_09'][:, 0].max(), -0.2)
        self.assertLess(self.p['Back_light_11_left'][:, 0].max(), -0.2)
        self.assertGreater(self.p['Back_light_11_left'][:, 1].min(), 0.0)      # left = +Y
        self.assertLess(self.p['Back_light_11_right'][:, 1].max(), 0.0)

    def test_the_parts_meet(self):
        self.need_meshes()
        p = self.p
        z = lambda n: (p[n][:, 2].min(), p[n][:, 2].max())           # noqa: E731
        # front and rear half of the body, body on the chassis, cover ring on the body rim
        self.assertAlmostEqual(p['Front_part_01'][:, 0].min(), p['Body_rear_02'][:, 0].max(), delta=0.001)
        self.assertAlmostEqual(min(z('Front_part_01')[0], z('Body_rear_02')[0]), z('Chesis_07')[1], delta=0.001)
        self.assertAlmostEqual(z('CoverToBodyMount_06')[0], z('Front_part_01')[1], delta=0.001)
        self.assertLess(abs(z('CoverToBodyMount_06')[1] - z('Body_rear_02')[1]), 0.002)   # flush with the tab
        # the cover follows the outline of the body (a lid 3 mm larger all round)
        for body, cover, sign in (('Front_part_01', 'Cover_front_04', 1), ('Body_rear_02', 'Cover_rear_05', -1)):
            self.assertLess(abs(sign * (p[cover][:, 0] * sign).max() - sign * (p[body][:, 0] * sign).max()), 0.006)
            for side in (1, -1):
                self.assertLess(abs((p[cover][:, 1] * side).max() - (p[body][:, 1] * side).max()), 0.006)
        # the sloped underside of the LiDAR mount lies on the sloped front cover
        mount, cover = p['Lidar_mount_14'], p['Cover_front_04']
        for x, y in ((0.245, 0.0), (0.225, 0.04), (0.225, -0.04), (0.185, 0.0), (0.165, 0.04), (0.165, -0.04)):
            a = mount[(np.abs(mount[:, 0] - x) < 0.008) & (np.abs(mount[:, 1] - y) < 0.008)]
            b = cover[(np.abs(cover[:, 0] - x) < 0.008) & (np.abs(cover[:, 1] - y) < 0.008)]
            self.assertTrue(len(a) and len(b), (x, y))
            self.assertLess(abs(a[:, 2].min() - b[:, 2].max()), 0.003, (x, y))
        # the LiDAR stand-in sits on its mount plate, the camera plate is inside the front band
        self.assertAlmostEqual(p['lidar_rplidar_a3'][:, 2].min(), z('Lidar_mount_top_15')[1], delta=0.001)
        band, cam = p['Front_LightCamera_mount_03'], p['Front_camera_mount_10']
        self.assertTrue(band[:, 2].min() < cam[:, 2].min() and cam[:, 2].max() < band[:, 2].max())
        self.assertTrue(band[:, 0].min() < cam[:, 0].min() and cam[:, 0].max() < band[:, 0].max())
        # flag holder on the right side wall, flag and pole on its axis
        hold = p['Antena_mount_bottom_16']
        self.assertTrue(hold[:, 1].min() < p['Body_rear_02'][:, 1].min() < hold[:, 1].max())
        pole = p['flag_pole']
        self.assertTrue(hold[:, 0].min() < pole[:, 0].mean() < hold[:, 0].max())
        self.assertAlmostEqual(pole[:, 2].max(), p['Flag_17'][:, 2].max(), delta=0.002)

    @unittest.skipUnless(os.path.isfile(KITI_XACRO), 'kiti_description is not in this workspace')
    def test_agrees_with_the_description_of_the_real_robot(self):
        try:
            real = km.load_urdf(subprocess.check_output(['xacro', KITI_XACRO]).decode())
        except (OSError, subprocess.CalledProcessError) as e:
            self.skipTest('xacro could not expand the description: %s' % e)
        self.assertEqual(self.m['root'], real['root'])
        want = sorted(tuple(np.round(l['com'], 3)) for l in real['links'].values() if l['joint_type'] == 'continuous')
        got = sorted(tuple(np.round(v['T'][:3, 3], 3)) for v in self.m['visuals'] if v['name'].startswith('wheel_'))
        self.assertEqual(len(got), 6)
        self.assertTrue(np.allclose(want, got, atol=0.006), (want, got))        # six wheels where kiti.xacro has them
        lidar = [v for v in self.m['visuals'] if v['name'] == 'lidar_rplidar_a3'][0]['T'][:3, 3]
        self.assertTrue(np.allclose(lidar[:2], real['links']['old_component__2__1']['com'][:2], atol=0.008))
        if self.have:                                               # camera of kiti.xacro is at the camera plate
            cam, c = self.p['Front_camera_mount_10'], real['links']['old_component__1__1']['com']
            self.assertTrue(np.all(cam.min(axis=0) - 0.01 < c) and np.all(c < cam.max(axis=0) + 0.01), c)

    @unittest.skipUnless(os.path.isfile(SIM_SDF), 'daga_simulation is not in this workspace')
    def test_on_the_real_simulator_model_only_the_look_changes(self):
        plain = read(SIM_SDF)
        sdf, rep = km.sim_model_with_visuals(plain, self.m, finder)
        self.assertEqual(km.physics_signature(sdf), km.physics_signature(plain))
        self.assertEqual((len(rep['added']), len(rep['removed'])), (42, 6))
        root = ET.fromstring(sdf)
        vis = [v for l in root.iter('link') for v in l.findall('visual')]
        self.assertEqual(len(vis), 42)
        self.assertEqual(len({v.get('name') for v in vis}), 42)
        self.assertEqual(len(list(root.iter('collision'))), 5)
        # the two logo plates keep the picture of their own file: Gazebo gets no colour for them
        self.assertEqual(rep['textured'], ['kiti_logo_left', 'kiti_logo_right'])
        for v in vis:
            self.assertEqual(v.find('material') is None, v.get('name') in rep['textured'], v.get('name'))
        if self.have:
            self.assertEqual(rep['missing'], [])
            for u in root.iter('uri'):
                self.assertTrue(os.path.isfile(u.text[len('file://'):]), u.text)
        # every part ends up in Gazebo where the URDF puts it (the body link is 0.15 m above the model frame)
        body = [l for l in root.iter('link') if l.get('name') == 'base_link'][0]
        T_link = km._link_pose(body)
        want = {'kiti_' + v['name']: v['T'] for v in self.m['visuals']}
        for v in body.findall('visual'):
            pose = [float(x) for x in v.find('pose').text.split()]
            self.assertTrue(np.allclose(T_link.dot(km.pose_matrix(pose[:3], pose[3:])), want[v.get('name')], atol=2e-6),
                            v.get('name'))


def toy_plate():
    """A logo plate on the right wall of the 0.6 x 0.4 x 0.15 m toy box."""
    return kl.plate(box_triangles(BOX_MM) / 1000.0, kl.RIGHT, centre_x=0.0, centre_z=0.075, width=0.2, aspect=2.0,
                    gap=0.002, cell=0.05)


def write_png(path, rows):
    """A tiny true-colour PNG from rows of (r, g, b) tuples, without any picture library."""
    import zlib
    raw = b''.join(b'\x00' + bytes(bytearray(v for px in row for v in px)) for row in rows)

    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', len(rows[0]), len(rows), 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw)) + chunk(b'IEND', b''))


class TestCollada(unittest.TestCase):
    """The simple Collada files this package writes for a part with a picture on it."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)
        self.p = toy_plate()
        self.text = kl.dae_text(self.p, 'logo.png', name='toy', note='a toy plate')
        self.dae = os.path.join(self.tmp, 'toy.dae')
        with open(self.dae, 'w') as f:
            f.write(self.text)

    def test_written_and_read_back(self):
        d = km.read_dae(self.dae)
        p = self.p
        self.assertEqual(d['tri'].shape, (len(p['faces']), 3, 3))
        self.assertTrue(np.allclose(d['tri'], p['vertices'][p['faces']], atol=1e-6))
        self.assertTrue(np.allclose(d['uv'], p['uv'][p['faces']], atol=1e-6))
        self.assertEqual(d['image'], os.path.join(self.tmp, 'logo.png'))      # the picture is looked for next to the file
        self.assertEqual(km.read_dae(self.dae, geometry=False), dict(tri=None, uv=None, image=d['image']))
        self.assertTrue(np.allclose(km.mesh_triangles(self.dae), d['tri']))
        self.assertEqual(km.mesh_texture(self.dae), d['image'])
        self.assertIsNone(km.mesh_texture(os.path.join(self.tmp, 'nothing.dae')))
        self.assertIsNone(km.mesh_texture(os.path.join(self.tmp, 'box.stl')))

    def test_text_is_what_gazebo_and_rviz_read(self):
        r = ET.fromstring(self.text)
        for el in r.iter():
            el.tag = el.tag.rsplit('}', 1)[-1]
        # Gazebo classic splits number lists at every single blank and does not skip empty pieces
        lists = [el.text for el in r.iter('float_array')] + [r.find('.//triangles/p').text]
        self.assertEqual(len(lists), 4)
        for t in lists:
            self.assertTrue(re.match(r'^\S+( \S+)*$', t), t[:60])
        for el in r.iter('float_array'):
            self.assertEqual(int(el.get('count')), len(el.text.split()))
        tri = r.find('.//triangles')
        self.assertEqual(int(tri.get('count')) * 9, len(tri.find('p').text.split()))
        # Gazebo counts one number per <input>: every input needs its own offset
        self.assertEqual(sorted((i.get('semantic'), i.get('offset')) for i in tri.findall('input')),
                         [('NORMAL', '1'), ('TEXCOORD', '2'), ('VERTEX', '0')])
        # metres and Z up: Gazebo ignores the up axis, RViz drops the turn that comes with it
        self.assertEqual(r.find('asset/up_axis').text, 'Z_UP')
        self.assertEqual(r.find('asset/unit').get('meter'), '1')
        for node in r.iter('node'):
            self.assertEqual([c.tag for c in node], ['instance_geometry'])     # not moved, not turned
        # the picture: a diffuse texture, white under it, no shine; the material is bound by its symbol
        self.assertEqual(r.find('library_images/image/init_from').text, 'logo.png')
        ph = r.find('.//technique/phong')
        self.assertEqual(ph.find('diffuse/texture').get('texture'), 'toy_sampler')
        self.assertEqual((ph.find('ambient/color').text, ph.find('specular/color').text), ('1 1 1 1', '0 0 0 1'))
        self.assertEqual(ph.find('shininess/float').text, '0')
        # nothing in the file asks for blending: both viewers draw the picture as it is
        self.assertIsNone(ph.find('transparent'))
        self.assertIsNone(ph.find('transparency'))
        # the shine can be set so that the plate is lit like the plain part behind it
        shiny = kl.dae_text(self.p, 'logo.png', name='toy', specular=kl.plate_shine((204, 204, 199)))
        self.assertIn('<specular><color>0.125 0.125 0.1281 1</color></specular>', shiny)
        self.assertEqual(kl.plate_shine((255, 255, 255)), (kl.PART_SPECULAR,) * 3)
        im = r.find('.//instance_material')
        self.assertEqual(im.get('symbol'), tri.get('material'))
        self.assertEqual(im.get('target'), '#' + r.find('library_materials/material').get('id'))

    def test_what_it_cannot_draw_is_refused(self):
        for old, new in (('<up_axis>Z_UP</up_axis>', '<up_axis>Y_UP</up_axis>'),
                         ('<instance_geometry url="#toy_mesh">', '<translate>0 0 1</translate><instance_geometry url="#toy_mesh">'),
                         ('<input semantic="POSITION" source="#toy_positions"/>', '')):
            self.assertIn(old, self.text)
            with open(self.dae, 'w') as f:
                f.write(self.text.replace(old, new))
            with self.assertRaises(ValueError):
                km.read_dae(self.dae)
        with open(self.dae, 'w') as f:
            f.write('<robot/>')
        with self.assertRaises(ValueError):
            km.read_dae(self.dae)
        self.assertIsNone(km.mesh_texture(self.dae))

    def test_unit_and_polylist(self):
        t = self.text.replace('meter="1"', 'meter="0.001"').replace('<triangles', '<polylist').replace('</triangles>', '</polylist>')
        t = t.replace('<p>', '<vcount>%s</vcount><p>' % ' '.join(['3'] * len(self.p['faces'])))
        with open(self.dae, 'w') as f:
            f.write(t)
        self.assertTrue(np.allclose(km.read_dae(self.dae)['tri'], 0.001 * self.p['vertices'][self.p['faces']], atol=1e-9))
        with open(self.dae, 'w') as f:
            f.write(t.replace('<vcount>3 ', '<vcount>4 '))
        with self.assertRaises(ValueError):
            km.read_dae(self.dae)

    def urdf_with_plate(self):
        os.makedirs(os.path.join(self.tmp, 'toy_description', 'meshes'))
        for n in ('base_link', 'wheel_cad'):
            write_stl(os.path.join(self.tmp, 'toy_description', 'meshes', n + '.stl'), BOX_MM)
        shutil.copy(self.dae, os.path.join(self.tmp, 'toy_description', 'meshes', 'toy.dae'))
        plate = ('<visual name="plate"><origin xyz="0 0 0.5" rpy="0 0 0"/><geometry>'
                 '<mesh filename="package://toy_description/meshes/toy.dae"/></geometry></visual>\n  </link>\n  <link name="arm">')
        return km.load_urdf(URDF.replace('</link>\n  <link name="arm">', plate, 1)), (lambda p: os.path.join(self.tmp, p))

    def test_part_with_a_picture_in_the_model(self):
        m, find = self.urdf_with_plate()
        v = [x for x in m['visuals'] if x['name'] == 'plate'][0]
        png = os.path.join(self.tmp, 'toy_description', 'meshes', 'logo.png')
        # the picture file is not there yet: the part counts as missing, with the picture's path
        self.assertEqual(km.missing_meshes(m, find), [('base_link', 'package://toy_description/meshes/toy.dae', png)])
        _, rep = km.sim_model_with_visuals(SDF, m, find)
        self.assertEqual(rep['missing'], [('base_link', 'package://toy_description/meshes/toy.dae', png)])
        write_png(png, [[(255, 0, 0), (0, 255, 0)], [(0, 0, 255), (255, 255, 255)]])
        self.assertEqual(km.missing_meshes(m, find), [])
        # drawn where the URDF puts it, in metres
        tri = km.visual_triangles(v, find)
        self.assertTrue(np.allclose(tri, self.p['vertices'][self.p['faces']] + [0, 0, 0.5], atol=1e-6))
        uv, image = km.visual_texture(v, find)
        self.assertEqual((uv.shape, image), ((len(tri), 3, 2), png))
        self.assertIsNone(km.visual_texture(m['visuals'][0], find))                # an STL part has no picture
        self.assertIn('plate', km.bounds(m, find))
        # in the simulator model the plate keeps its own picture: no <material>; the other parts keep their colour
        sdf, rep = km.sim_model_with_visuals(SDF, m, find)
        self.assertEqual(km.physics_signature(sdf), km.physics_signature(SDF))
        self.assertEqual((rep['textured'], rep['missing']), (['kiti_plate'], []))
        for vis in ET.fromstring(sdf).iter('visual'):
            self.assertEqual(vis.find('material') is None, vis.get('name') == 'kiti_plate', vis.get('name'))
            if vis.get('name') == 'kiti_plate':
                self.assertEqual(vis.find('geometry/mesh/uri').text, 'file://' + os.path.join(self.tmp, 'toy_description', 'meshes', 'toy.dae'))
                self.assertEqual(vis.find('geometry/mesh/scale').text, '1 1 1')
                self.assertTrue(np.allclose([float(x) for x in vis.find('pose').text.split()], [0, 0, 0.35, 0, 0, 0]))
        # a Collada file this module cannot read is not drawn, but it is not reported missing either
        with open(os.path.join(self.tmp, 'toy_description', 'meshes', 'toy.dae'), 'w') as f:
            f.write(self.text.replace('Z_UP', 'Y_UP'))
        self.assertIsNone(km.visual_triangles(v, find))
        self.assertIsNone(km.visual_texture(v, find))

    def test_picture_as_small_coloured_triangles(self):
        # one square, two triangles, a 2 x 2 picture: red green on top, blue white below
        tri = np.array([[(0, 0, 0), (1, 0, 0), (1, 0, 1)], [(0, 0, 0), (1, 0, 1), (0, 0, 1)]], dtype=float)
        uv = np.array([[(0, 0), (1, 0), (1, 1)], [(0, 0), (1, 1), (0, 1)]], dtype=float)
        img = np.array([[(1, 0, 0), (0, 1, 0)], [(0, 0, 1), (1, 1, 1)]], dtype=float)
        small, rgb = km.textured_triangles(tri, uv, img, cell=0.125)
        # the longest edge (the diagonal, 1.414) is cut into 12 pieces of at most 0.125: 12 x 12 small ones per triangle
        self.assertEqual((small.shape, rgb.shape), ((2 * 144, 3, 3), (2 * 144, 3)))
        edges = np.linalg.norm(small - np.roll(small, 1, axis=1), axis=2)
        self.assertLessEqual(edges.max(), 0.125)
        area = 0.5 * np.linalg.norm(np.cross(small[:, 1] - small[:, 0], small[:, 2] - small[:, 0]), axis=1)
        self.assertAlmostEqual(area.sum(), 1.0, places=9)
        n = np.cross(small[:, 1] - small[:, 0], small[:, 2] - small[:, 0])
        self.assertTrue(np.all(n[:, 1] < 0))                                       # wound like their parents
        c = small.mean(axis=1)
        for (x, z), want in (((0.2, 0.8), (1, 0, 0)), ((0.8, 0.8), (0, 1, 0)), ((0.2, 0.2), (0, 0, 1)), ((0.8, 0.2), (1, 1, 1))):
            k = np.argmin((c[:, 0] - x) ** 2 + (c[:, 2] - z) ** 2)
            self.assertEqual(tuple(rgb[k]), want, (x, z))                         # v = 0 is the bottom row of the picture


class TestLogoPlate(unittest.TestCase):
    """kiti_logo.py on a toy box: 0.6 m long, 0.4 m wide, 0.15 m high."""

    def setUp(self):
        self.box = box_triangles(BOX_MM) / 1000.0

    def test_side_surface(self):
        xs, zs = np.array([-0.31, -0.2, 0.0, 0.29]), np.array([-0.01, 0.01, 0.1, 0.16])
        for side in (kl.LEFT, kl.RIGHT):
            s = kl.side_surface(self.box, side, xs, zs)
            self.assertEqual(s.shape, (4, 4))
            self.assertTrue(np.allclose(s[1:3, 1:], 0.2))                           # the side wall
            self.assertTrue(np.isnan(s[0]).all() and np.isnan(s[3]).all() and np.isnan(s[:, 0]).all())
        # a block standing on the right wall is seen from the right only
        block = box_triangles((-50.0, -230.0, 50.0, 50.0, -200.0, 100.0)) / 1000.0
        both = np.vstack([self.box, block])
        self.assertAlmostEqual(kl.side_surface(both, kl.RIGHT, [0.0], [0.075])[0, 0], 0.23)
        self.assertAlmostEqual(kl.side_surface(both, kl.RIGHT, [0.1], [0.075])[0, 0], 0.2)
        self.assertAlmostEqual(kl.side_surface(both, kl.LEFT, [0.0], [0.075])[0, 0], 0.2)

    def test_plate_lies_on_the_wall_and_faces_out(self):
        for side in (kl.LEFT, kl.RIGHT):
            p = kl.plate(self.box, side, centre_x=0.05, centre_z=0.075, width=0.2, aspect=2.0, gap=0.002, cell=0.05)
            v, f = p['vertices'], p['faces']
            self.assertEqual((len(v), len(f)), (5 * 3, 4 * 2 * 2))
            self.assertTrue(np.allclose(v[:, 1], side * 0.202))
            self.assertTrue(np.allclose([v[:, 0].min(), v[:, 0].max(), v[:, 2].min(), v[:, 2].max()], [-0.05, 0.15, 0.025, 0.125]))
            self.assertTrue(np.allclose(p['size'], (0.2, 0.1)) and np.allclose(p['clear'], (0.002, 0.002)))
            n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
            self.assertTrue(np.all(side * n[:, 1] > 0))                             # anticlockwise seen from outside
            self.assertTrue(np.allclose(p['normals'], [0, side, 0]))
            self.assertAlmostEqual(0.5 * np.linalg.norm(n, axis=1).sum(), 0.2 * 0.1, places=9)

    def test_logo_is_not_mirrored_on_either_side(self):
        for side in (kl.LEFT, kl.RIGHT):
            p = kl.plate(self.box, side, centre_x=0.0, centre_z=0.075, width=0.2, aspect=2.0, cell=0.05)
            v, uv = p['vertices'], p['uv']
            self.assertTrue(np.allclose([uv.min(axis=0), uv.max(axis=0)], [[0, 0], [1, 1]]))   # the whole picture, once
            # seen from outside: the viewer's right is the front (+x) on the right wall, the rear on the left wall
            right_of_viewer = -side * v[:, 0]
            self.assertTrue(np.allclose(uv[:, 0], (right_of_viewer - right_of_viewer.min()) / np.ptp(right_of_viewer)))
            self.assertTrue(np.allclose(uv[:, 1], (v[:, 2] - v[:, 2].min()) / np.ptp(v[:, 2])))    # top of the picture is up

    def test_plate_follows_a_bent_wall(self):
        # the right wall turns in by 30 mm over the front 0.2 m (a wedge standing on it makes the rear part thicker)
        wedge = np.array([[(-0.3, -0.2, 0), (-0.3, -0.23, 0), (0.1, -0.23, 0)], [(-0.3, -0.2, 0), (0.1, -0.23, 0), (0.3, -0.2, 0)]])
        top = wedge + [0, 0, 0.15]
        wall = np.array([[(-0.3, -0.23, 0), (0.1, -0.23, 0.15), (-0.3, -0.23, 0.15)], [(-0.3, -0.23, 0), (0.1, -0.23, 0), (0.1, -0.23, 0.15)],
                         [(0.1, -0.23, 0), (0.3, -0.2, 0.15), (0.1, -0.23, 0.15)], [(0.1, -0.23, 0), (0.3, -0.2, 0), (0.3, -0.2, 0.15)]])
        body = np.vstack([self.box, wedge, top, wall])
        p = kl.plate(body, kl.RIGHT, centre_x=0.1, centre_z=0.075, width=0.2, aspect=2.0, gap=0.002, cell=0.01)
        v = p['vertices']
        want = np.where(v[:, 0] <= 0.1, 0.232, 0.232 - 0.15 * (v[:, 0] - 0.1))
        self.assertTrue(np.allclose(-v[:, 1], want, atol=1e-9))
        self.assertGreater(p['size'][0], 0.2)                                      # measured along the wall
        front = p['normals'][v[:, 0] > 0.15]
        self.assertTrue(np.all(front[:, 0] > 0.1) and np.all(front[:, 1] < -0.9))   # turned towards the front there
        self.assertTrue(np.allclose(np.linalg.norm(p['normals'], axis=1), 1.0))
        # the picture is spread evenly along the wall, not along x
        u = p['uv'][:21, 0]
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(v[:21, 0]), np.diff(v[:21, 1])))]
        self.assertTrue(np.allclose(u, s / s[-1]))

    def test_only_squares_with_a_piece_of_the_logo_exist(self):
        # a 40 x 20 pixel picture on a sheet of 20 x 10 squares of 1 cm: one square = 2 x 2 pixels
        alpha = np.zeros((20, 40), dtype=np.uint8)
        alpha[0:6, 0:6] = 255                     # a block in the top left corner of the picture
        alpha[14:20, 30:40] = 200                 # one in the bottom right corner
        alpha[10, 20] = kl.ALPHA_INK              # too faint to count
        whole = kl.plate(self.box, kl.RIGHT, centre_x=0.0, centre_z=0.075, width=0.2, aspect=2.0, cell=0.01)
        self.assertEqual(len(whole['faces']), 2 * 20 * 10)
        for side in (kl.LEFT, kl.RIGHT):
            p = kl.plate(self.box, side, centre_x=0.0, centre_z=0.075, width=0.2, aspect=2.0, cell=0.01, alpha=alpha)
            v, f = p['vertices'], p['faces']
            # 3 x 3 squares hold the first block, plus one pixel of safety on its open sides: 4 x 4; second: 6 x 4
            self.assertEqual(len(f), 2 * (4 * 4 + 6 * 4))
            self.assertEqual(sorted(np.unique(f)), list(range(len(v))))          # no corner point left over
            self.assertEqual((len(p['normals']), len(p['uv'])), (len(v), len(v)))
            # the sheet is the same, the plate is only where the logo is
            self.assertEqual((p['x'], p['z'], p['size']), (whole['x'], whole['z'], whole['size']))
            c, uv = v[f].mean(axis=1), p['uv'][f].mean(axis=1)
            top_left, bottom_right = (uv[:, 0] < 0.5), (uv[:, 0] > 0.5)
            self.assertTrue(np.all(c[top_left, 2] > 0.075) and np.all(c[bottom_right, 2] < 0.075))
            # top left of the picture is at the rear on the right wall, at the front on the left wall
            self.assertTrue(np.all(-side * c[top_left, 0] < -0.05) and np.all(-side * c[bottom_right, 0] > 0.03))
            # where the picture is see-through there is nothing: the wall itself is seen
            see = kl.side_surface(v[f], side, [0.0], [0.075])
            self.assertTrue(np.isnan(see).all())
            self.assertAlmostEqual(kl.side_surface(v[f], side, [side * 0.09], [0.12])[0, 0], 0.202)
            n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
            self.assertTrue(np.all(side * n[:, 1] > 0))
            self.assertEqual(p['drawn'], (v[:, 0].min(), v[:, 0].max(), v[:, 2].min(), v[:, 2].max()))
        with self.assertRaises(ValueError):                                         # a picture without any logo
            kl.plate(self.box, kl.LEFT, centre_x=0.0, centre_z=0.075, width=0.2, aspect=2.0, alpha=np.zeros((20, 40)))

    def test_size_is_the_size_of_the_drawn_logo(self):
        alpha = np.zeros((50, 100), dtype=np.uint8)
        alpha[10:40, 20:80] = 255                 # the logo fills 60 % of the picture's width
        self.assertEqual(kl.ink_box(alpha), (20, 10, 80, 40))
        with self.assertRaises(ValueError):
            kl.ink_box(np.zeros((5, 5)))
        p = kl.logo_plate(self.box, kl.LEFT, alpha, centre_x=0.0, centre_z=0.075, logo_width=0.12, cell=0.005)
        self.assertAlmostEqual(p['x'][1] - p['x'][0], 0.2, places=9)              # the whole picture: 0.12 / 0.6
        self.assertAlmostEqual(p['size'][1], 0.1, places=9)                       # 100 : 50
        d = p['drawn']
        self.assertTrue(0.12 <= d[1] - d[0] <= 0.12 + 2 * 0.005 + 1e-9, d)        # the logo, to the next square
        self.assertAlmostEqual(0.5 * (d[0] + d[1]), 0.0, delta=0.0051)
        self.assertAlmostEqual(0.5 * (d[2] + d[3]), 0.075, delta=0.0051)

    def test_no_wall_no_plate(self):
        with self.assertRaises(ValueError):                                         # longer than the box
            kl.plate(self.box, kl.LEFT, centre_x=0.25, centre_z=0.075, width=0.2, aspect=2.0)
        with self.assertRaises(ValueError):                                         # a 20 mm bump between two columns
            bump = box_triangles((-1.0, 200.0, 0.0, 1.0, 220.0, 150.0)) / 1000.0 + [0.025, 0, 0]
            kl.plate(np.vstack([self.box, bump]), kl.LEFT, centre_x=0.0, centre_z=0.075, width=0.2, aspect=2.0, cell=0.05)


class TestKitiLogoFiles(unittest.TestCase):
    """v0.3.5: the KITI logo on the two side walls of urdf/kiti_look.urdf (meshes/ of this package)."""

    @classmethod
    def setUpClass(cls):
        cls.m = km.load_urdf(read(LOOK_URDF))
        cls.logo = {v['name']: v for v in cls.m['visuals'] if v['name'].startswith('logo_')}
        cls.have = os.path.isdir(KITI_MESHES) and not km.missing_meshes(cls.m, finder)
        cls.others = {}
        if cls.have:
            cls.others = {v['name']: km.visual_triangles(v, finder) for v in cls.m['visuals'] if v['name'] not in cls.logo}

    def plate_file(self, side):
        d = km.read_dae(os.path.join(MESHES, kl.PLATE_FILES[side]))
        return d['tri'], d['uv']

    def test_files_are_there_and_the_urdf_shows_them(self):
        self.assertEqual(sorted(self.logo), ['logo_left', 'logo_right'])
        self.assertEqual(sorted(os.listdir(MESHES)),
                         ['kiti_logo.png', 'kiti_logo_left.dae', 'kiti_logo_right.dae', kp.BAND_FILE, 'kiti_web.bin', 'kiti_web_sprites.png',
                          kw.HOLES_FILE, kw.HUB_FILE, kw.TIRE_FILE])
        for side, name in ((kl.LEFT, 'logo_left'), (kl.RIGHT, 'logo_right')):
            self.assertEqual(km.resolve_uri(self.logo[name]['uri'], finder), os.path.join(MESHES, kl.PLATE_FILES[side]))
            uv, image = km.visual_texture(self.logo[name], finder)
            self.assertEqual(image, os.path.join(MESHES, kl.TEXTURE_FILE))
            self.assertTrue(os.path.isfile(image))
        # the package installs them, and nothing in kiti_description is needed for the logo itself
        self.assertRegex(read(os.path.join(PKG, 'CMakeLists.txt')), r'install\(DIRECTORY[^)]*\bmeshes\b')
        self.assertIn('scripts/kiti_logo_make.py', read(os.path.join(PKG, 'CMakeLists.txt')))

    def alpha(self):
        try:
            return kl.texture_alpha(os.path.join(MESHES, kl.TEXTURE_FILE))
        except ImportError:
            self.skipTest('python3-pil is not installed')

    def body_colour(self):
        """The colour of the printed shell, 0..255, as the picture file stores it."""
        return tuple(int(round(255 * c)) for c in [v for v in self.m['visuals'] if v['name'] == 'Body_rear_02'][0]['rgba'][:3])

    def test_reads_correctly_from_both_sides(self):
        for side in (kl.LEFT, kl.RIGHT):
            tri, uv = self.plate_file(side)
            n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            self.assertTrue(np.all(side * n[:, 1] > 0))                             # faces look away from the robot
            self.assertTrue(np.all(side * tri[:, :, 1] > 0.2))                      # on its own side
            x, z, u, v = tri[:, :, 0].ravel(), tri[:, :, 2].ravel(), uv[:, :, 0].ravel(), uv[:, :, 1].ravel()
            self.assertTrue(0.0 <= u.min() < 0.05 and 0.95 < u.max() <= 1.0, (u.min(), u.max()))
            self.assertTrue(0.0 <= v.min() < 0.05 and 0.95 < v.max() <= 1.0, (v.min(), v.max()))
            # a viewer beside the robot: the left edge of the picture is on the viewer's left, its top is up
            right_of_viewer = -side * x
            self.assertGreater(np.corrcoef(right_of_viewer, u)[0, 1], 0.9999)
            fit = np.polyfit(z, v, 1)
            self.assertGreater(fit[0], 0.0)
            self.assertLess(np.abs(np.polyval(fit, z) - v).max(), 1e-5)             # v grows evenly with the height
            # the little robot of the logo (the left tenth of the picture) is at the rear end on the
            # right wall and at the front end on the left wall
            mid = 0.5 * (x.min() + x.max())
            figure = x[u < 0.1]
            self.assertTrue(len(figure) > 50)
            self.assertTrue(np.all(side * (figure - mid) > 0.03), side)
        # the two plates carry the same picture at the same place and size
        (lt, _), (rt, _) = self.plate_file(kl.LEFT), self.plate_file(kl.RIGHT)
        lo_l, hi_l = lt.reshape(-1, 3).min(axis=0), lt.reshape(-1, 3).max(axis=0)
        lo_r, hi_r = rt.reshape(-1, 3).min(axis=0), rt.reshape(-1, 3).max(axis=0)
        self.assertTrue(np.allclose(lo_l[[0, 2]], lo_r[[0, 2]], atol=kl.LOGO_CELL_M) and np.allclose(hi_l[[0, 2]], hi_r[[0, 2]], atol=kl.LOGO_CELL_M))
        self.assertTrue(np.allclose([lo_l[1], hi_l[1]], [-hi_r[1], -lo_r[1]], atol=0.0003))
        self.assertLess(abs(len(lt) - len(rt)), 0.02 * len(lt))

    def test_in_the_middle_of_both_side_walls_like_a_sticker(self):
        if not self.have:
            self.skipTest('the STL files of kiti_description/meshes are not in this workspace')
        shell = np.vstack([self.others[n] for n in BODY_PARTS])
        mid = 0.5 * (shell.reshape(-1, 3).min(axis=0) + shell.reshape(-1, 3).max(axis=0))
        # in height: the middle of the GREY wall, as in the pictures of the robot. The grey begins at
        # the upper edge of the blue lower band and ends at the blue rim of the top cover
        low = max(e['high'] for e in kp.eye_openings(shell).values())
        high = self.others['CoverToBodyMount_06'].reshape(-1, 3)[:, 2].min()
        self.assertTrue(0.21 < low < 0.23 and 0.55 < high < 0.58, (low, high))
        mid[2] = 0.5 * (low + high)
        body = np.vstack(list(self.others.values()))
        for side in (kl.LEFT, kl.RIGHT):
            tri, _ = self.plate_file(side)
            p = tri.reshape(-1, 3)
            lo, hi = p.min(axis=0), p.max(axis=0)
            # middle of the printed body shell along the robot, middle of its grey part in height
            # (to one and a half squares), and the whole logo on the grey, clear of both blue parts
            self.assertAlmostEqual(0.5 * (lo[0] + hi[0]), mid[0], delta=1.5 * kl.LOGO_CELL_M)
            self.assertAlmostEqual(0.5 * (lo[2] + hi[2]), mid[2], delta=1.5 * kl.LOGO_CELL_M)
            self.assertGreater(lo[2], low + 0.10)
            self.assertLess(hi[2], high - 0.10)
            # the drawn logo is LOGO_WIDTH_M long (to the next square) and about half as high
            self.assertTrue(kl.LOGO_WIDTH_M <= hi[0] - lo[0] <= kl.LOGO_WIDTH_M + 2.5 * kl.LOGO_CELL_M, hi[0] - lo[0])
            self.assertTrue(0.45 * kl.LOGO_WIDTH_M < hi[2] - lo[2] < 0.55 * kl.LOGO_WIDTH_M, hi[2] - lo[2])
            # the user's word of 2026-12-16: at least 50 % smaller than the first version (0.36 x 0.18 m)
            self.assertLessEqual(hi[0] - lo[0], 0.5 * 0.36)
            self.assertLessEqual(hi[2] - lo[2], 0.5 * 0.18)
            # where there is plate it is 2 mm off the wall: never inside it, never standing off
            xs = np.linspace(lo[0] + 0.0005, hi[0] - 0.0005, 160)
            zs = np.linspace(lo[2] + 0.0005, hi[2] - 0.0005, 80)
            plate = kl.side_surface(tri, side, xs, zs)
            wall = kl.side_surface(body, side, xs, zs)
            there = ~np.isnan(plate)
            self.assertFalse(np.isnan(wall).any())
            self.assertTrue(0.4 < there.mean() < 0.7, there.mean())                # a logo, not a full sheet
            gap = (plate - wall)[there]
            self.assertGreater(gap.min(), 0.0015, side)
            self.assertLess(gap.max(), 0.0025, side)
            # clear of the wheels below and of the flag holder above; inside the body of footprint.yaml
            wheels = np.vstack([v for k, v in self.others.items() if k.startswith('wheel_')]).reshape(-1, 3)
            self.assertGreater(lo[2], wheels[:, 2].max() + 0.05)
            self.assertLess(hi[2], self.others['Antena_mount_bottom_16'].reshape(-1, 3)[:, 2].min() - 0.02)
            self.assertLess(np.abs(p[:, 1]).max(), np.abs(wheels[:, 1]).max() - 0.03)

    def test_only_the_logo_is_drawn_no_background(self):
        """The user's word of 2026-12-16: no background, only the logo, the body colour shows."""
        alpha = self.alpha()
        ph, pw = alpha.shape
        ink = alpha > kl.ALPHA_INK
        for side in (kl.LEFT, kl.RIGHT):
            tri, uv = self.plate_file(side)
            covered = np.zeros_like(ink)
            for t in uv:                                           # each triangle is half of one square of the picture
                c0, c1 = int(np.floor(t[:, 0].min() * pw)), int(np.ceil(t[:, 0].max() * pw))
                r0, r1 = int(np.floor((1 - t[:, 1].max()) * ph)), int(np.ceil((1 - t[:, 1].min()) * ph))
                # every square of the plate holds a piece of the logo (one pixel of safety round it)
                self.assertTrue(ink[max(0, r0 - 1):r1 + 1, max(0, c0 - 1):c1 + 1].any(), (side, r0, c0))
                covered[r0:r1, c0:c1] = True
            self.assertTrue(covered[ink].all())                    # no piece of the logo is missing
            # more than a third of the picture is not there at all, and no square is far from the logo
            self.assertTrue(0.50 < covered.mean() < 0.62, covered.mean())
            self.assertLess((covered & ~ink).mean(), 0.16)
            # places of the picture (u from its left edge, v from its bottom edge) that are see-through
            # in the logo file, far from anything drawn: above the letters, between the letters, the
            # four corners. Nothing is there: the wall itself is seen
            x, z, u, v = tri[:, :, 0].ravel(), tri[:, :, 2].ravel(), uv[:, :, 0].ravel(), uv[:, :, 1].ravel()
            order = np.argsort(u)
            to_z = np.polyfit(v, z, 1)

            def seen(pu, pv):
                return kl.side_surface(tri, side, [np.interp(pu, u[order], x[order])], [np.polyval(to_z, pv)])

            for pu, pv in ((0.505, 0.933), (0.938, 0.927), (0.577, 0.456), (0.808, 0.462), (0.825, 0.259), (0.592, 0.200),
                           (0.004, 0.99), (0.996, 0.99), (0.004, 0.01), (0.996, 0.01)):
                self.assertEqual(alpha[int((1 - pv) * ph), int(pu * pw)], 0, (pu, pv))
                self.assertTrue(np.isnan(seen(pu, pv)).all(), (side, pu, pv))
            # ... and where the picture is drawn there is plate
            for pu, pv in ((0.25, 0.5), (0.45, 0.5), (0.70, 0.75), (0.95, 0.5)):
                self.assertEqual(alpha[int((1 - pv) * ph), int(pu * pw)], 255, (pu, pv))
                self.assertFalse(np.isnan(seen(pu, pv)).any(), (side, pu, pv))
        # the file names no blending and the Gazebo model gives the plates no colour of its own
        for side in (kl.LEFT, kl.RIGHT):
            text = read(os.path.join(MESHES, kl.PLATE_FILES[side]))
            self.assertNotIn('<transparen', text)
            self.assertIn('<shininess><float>0</float></shininess>', text)

    def test_files_are_what_the_tool_makes_for_this_urdf(self):
        """Guards against plate files left over from another body, place, size or picture."""
        if not self.have:
            self.skipTest('the STL files of kiti_description/meshes are not in this workspace')
        alpha = self.alpha()
        body = np.vstack(list(self.others.values()))
        for side in (kl.LEFT, kl.RIGHT):
            p = kl.logo_plate(body, side, alpha)
            tri, uv = self.plate_file(side)
            self.assertEqual(tri.shape, (len(p['faces']), 3, 3))
            self.assertTrue(np.allclose(tri, p['vertices'][p['faces']], atol=2e-6))
            self.assertTrue(np.allclose(uv, p['uv'][p['faces']], atol=2e-6))
            self.assertLess(abs(p['clear'][0] - kl.LOGO_GAP_M), 0.0003)
            self.assertLess(abs(p['clear'][1] - kl.LOGO_GAP_M), 0.0003)
            text = read(os.path.join(MESHES, kl.PLATE_FILES[side]))
            self.assertIn('<init_from>%s</init_from>' % kl.TEXTURE_FILE, text)
            # lit like the body part behind it: the shine of a plain part, taken through the body colour
            self.assertEqual(text, kl.dae_text(p, kl.TEXTURE_FILE, name='kiti_logo_' + ('left' if side == kl.LEFT else 'right'),
                                               note=re.search(r'<!-- (.*?) -->', text).group(1),
                                               specular=kl.plate_shine(self.body_colour())))

    def picture(self):
        try:
            from PIL import Image
        except ImportError:
            self.skipTest('python3-pil is not installed')
        return Image, Image.open(os.path.join(MESHES, kl.TEXTURE_FILE))

    def test_picture_is_the_logo_the_right_way_up_without_a_background(self):
        Image, im = self.picture()
        self.assertEqual((im.mode, im.size), ('RGBA', kl.TEXTURE_SIZE))            # see-through channel kept, powers of two
        a = np.asarray(im).astype(int)
        h, w = a.shape[:2]
        rgb, al = a[..., :3], a[..., 3]
        body = self.body_colour()
        self.assertEqual(body, (204, 204, 199))
        for y, x in ((0, 0), (0, w - 1), (h - 1, 0), (h - 1, w - 1), (2, w // 2), (h - 3, w // 2)):
            self.assertEqual(tuple(a[y, x]), body + (0,), (y, x))                  # a free, see-through rim all round
        # see-through where the user's file is: more than half of the picture, the holes of the robot too
        self.assertGreater((al == 0).mean(), 0.5)
        self.assertGreater((al == 255).mean(), 0.35)
        # under every see-through pixel the colour is exactly the body colour, never white:
        # a viewer that does not blend shows the body colour there
        self.assertEqual(np.unique(rgb[al == 0], axis=0).tolist(), [list(body)])
        soft = (al > 0) & (al <= kl.ALPHA_INK)
        self.assertLess(np.abs(rgb[soft] - body).max(), 0.1 * 255)
        solid = al > 200
        blue = solid & (rgb[..., 2] > 180) & (rgb[..., 0] < 60) & (rgb[..., 1] > 120)            # the letters K I T I
        yellow = solid & (rgb[..., 0] > 220) & (rgb[..., 1] > 200) & (rgb[..., 2] < 80)          # parts of the little robot
        purple = solid & (rgb[..., 0] < 90) & (rgb[..., 1] < 80) & (rgb[..., 2] > 90) & (rgb[..., 2] < 180)   # robot, line of text
        for name, mask in (('blue', blue), ('yellow', yellow), ('purple', purple)):
            self.assertGreater(mask.sum(), 1500, name)
        self.assertGreater((blue | yellow | purple).sum(), 0.97 * solid.sum())     # nothing but the three colours of the logo
        ys, xs = np.nonzero(yellow)
        self.assertLess(xs.max(), 0.25 * w)                                        # the robot stands at the LEFT end
        self.assertLess(ys.mean(), 0.5 * h)                                        # its yellow face is in the upper half
        ys, xs = np.nonzero(blue)
        self.assertGreater(xs.mean(), 0.5 * w)                                     # the letters fill the right part
        self.assertGreater(xs.max(), 0.95 * w)
        self.assertLess(ys.max(), 0.88 * h)                                        # the letters end above the line of text
        band = purple[int(0.88 * h):]                                              # "I AM YOUR DELIVERY ASSISTANT" at the BOTTOM
        self.assertGreater(band.sum(), 1500)
        self.assertGreater(np.ptp(np.nonzero(band.any(axis=0))[0]), 0.8 * w)
        self.assertEqual(purple[:int(0.02 * h)].sum(), 0)
        # the drawn logo fills the picture but for a small rim
        box = kl.ink_box(al)
        self.assertTrue(box[0] < 0.03 * w and box[2] > 0.97 * w and box[1] < 0.03 * h and box[3] > 0.97 * h, box)

    @unittest.skipUnless(os.path.isfile(USER_LOGO), 'kiti_description/Kiti-Logo.png is not in this workspace')
    def test_picture_is_made_from_the_users_logo_file(self):
        Image, im = self.picture()
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp, ignore_errors=True)
        info = kl.logo_texture(USER_LOGO, os.path.join(tmp, 'again.png'), self.body_colour())
        self.assertEqual(info['aspect'], 2.0)
        again = np.asarray(Image.open(os.path.join(tmp, 'again.png'))).astype(int)
        self.assertEqual(again.shape, np.asarray(im).shape)
        self.assertLessEqual(np.abs(again - np.asarray(im).astype(int)).max(), 2)
        self.assertTrue(np.array_equal(kl.texture_alpha(os.path.join(tmp, 'again.png')), again[..., 3]))
        # nothing of the drawing is cut off: the cut-out box holds every pixel that is not see-through
        src = np.asarray(Image.open(USER_LOGO).convert('RGBA'))
        ys, xs = np.nonzero(src[..., 3] > 8)
        self.assertEqual(info['box'], (xs.min(), ys.min(), xs.max() + 1, ys.max() + 1))
        # as see-through as the user's file: the same share of drawn pixels inside the cut-out box
        cut = src[ys.min():ys.max() + 1, xs.min():xs.max() + 1, 3]
        self.assertAlmostEqual((again[..., 3] > 127).mean() / 0.9404, (cut > 127).mean(), delta=0.01)
        # another colour under the see-through parts is used as asked, and a fully see-through logo is refused
        kl.logo_texture(USER_LOGO, os.path.join(tmp, 'white.png'), (255, 255, 255), size=(64, 32))
        white = Image.open(os.path.join(tmp, 'white.png'))
        self.assertEqual((white.size, white.getpixel((0, 0))), ((64, 32), (255, 255, 255, 0)))
        Image.new('RGBA', (8, 8), (0, 0, 0, 0)).save(os.path.join(tmp, 'empty.png'))
        with self.assertRaises(ValueError):
            kl.logo_texture(os.path.join(tmp, 'empty.png'), os.path.join(tmp, 'x.png'), (0, 0, 0))


def tube(columns, radius=0.3):
    """
    An upright many-sided tube round the vertical axis, looking outwards: `columns` is a list of
    (angle0, angle1 [deg], [(z0, z1, radius or None), ...]), one wall piece of two triangles for
    every entry of the list of a column. None = the `radius` of the tube.
    """
    tri = []
    for a0, a1, rows in columns:
        for z0, z1, r in rows:
            r = radius if r is None else r
            c0, s0, c1, s1 = (f(math.radians(a)) for a in (a0, a1) for f in (math.cos, math.sin))
            p00, p10 = (r * c0, r * s0, z0), (r * c1, r * s1, z0)
            p11, p01 = (r * c1, r * s1, z1), (r * c0, r * s0, z1)
            tri += [(p00, p10, p11), (p00, p11, p01)]
    return np.array(tri, dtype=float)


STEP = 2.5                                                   # degrees per wall piece of the toy tubes
PIECE = 2 * 0.3 * math.sin(math.radians(STEP / 2))           # its width [m]


def toy_shell():
    """
    A toy body shell: a tube of radius 0.3 m from z 0.10 to 0.60. Like the real one it has two
    openings for lower front lights (20 .. 37.5 degrees on both sides, z 0.197 .. 0.222) and a wall
    that is set back 12 mm below z 0.19 on both sides (60 .. 120 degrees): the wheel recess.
    """
    cols = []
    for k in range(int(round(360 / STEP))):
        a0 = -180.0 + k * STEP
        mid = abs(a0 + STEP / 2)
        rows = [(0.10, 0.19, 0.288 if 60 < mid < 120 else None), (0.19, 0.197, None)]
        if not 20 < mid < 37.5:
            rows.append((0.197, 0.222, None))
        rows += [(0.222, 0.30, None), (0.30, 0.60, None)]
        cols.append((a0, a0 + STEP, rows))
    return tube(cols)


class TestPaint(unittest.TestCase):
    """kiti_paint.py on toy shapes: cutting, outline, light openings, lifting, the band."""

    def test_cut_at_a_height(self):
        up = np.array([[(0, 0, 0), (1, 0, 0), (0, 0, 1)]], dtype=float)           # one corner above
        down = np.array([[(0, 0, 1), (0, 0, 0), (1, 0, 1)]], dtype=float)         # two corners above
        for t, want in ((up, 0.5 - 0.5 * 0.75 * 0.75), (down, 0.5 * 0.25 * 0.25)):
            cut = kp.below(t, 0.25)
            n, area = kp.unit_normals(cut)
            self.assertAlmostEqual(area.sum(), want, places=12)
            self.assertLessEqual(cut[:, :, 2].max(), 0.25 + 1e-12)
            self.assertTrue(np.allclose(n, kp.unit_normals(t)[0][0]))             # still looking the same way
        both = np.concatenate([up, down, up + [0, 0, 5.0], up - [0, 0, 5.0]])
        cut = kp.below(both, 0.25)
        self.assertAlmostEqual(kp.unit_normals(cut)[1].sum(), 0.5 - 0.5 * 0.75 * 0.75 + 0.5 * 0.25 * 0.25 + 0.5, places=12)
        self.assertEqual(len(kp.below(up + [0, 0, 5.0], 0.25)), 0)                 # wholly above: nothing

    def test_outline_of_a_tube(self):
        t = toy_shell()
        self.assertTrue(kp.facing_out(t).all())
        self.assertFalse(kp.facing_out(t[:, ::-1]).any())                          # turned inside out
        lid = np.array([[(0, 0, 1), (1, 0, 1), (0, 1, 1)], [(0.2, 0, 0.5), (0.3, 0, 0.5), (0.3, 0, 0.6)]], dtype=float)
        self.assertFalse(kp.facing_out(lid).any())                                 # a ceiling; a wall seen edge-on
        a = np.arange(-180.0, 180.0, 0.5)
        flat = 0.3 * math.cos(math.radians(STEP / 2))                              # middle of a wall piece
        r = kp.skin_radius(t, 0.24, a)
        self.assertTrue(np.all((r > flat - 1e-9) & (r < 0.3 + 1e-9)))
        self.assertAlmostEqual(kp.skin_radius(t, 0.24, [STEP / 2])[0], flat, places=9)
        self.assertAlmostEqual(kp.skin_radius(t, 0.24, [STEP])[0], 0.3, places=9)            # a corner of the tube
        low = kp.skin_radius(t, 0.15, a)                                           # through the recess
        side = (np.abs(a) > 61) & (np.abs(a) < 119)
        self.assertTrue(np.all(low[side] < 0.2881) and np.all(low[side] > 0.287))
        self.assertTrue(np.allclose(low[np.abs(a) < 59], r[np.abs(a) < 59]))
        hole = kp.skin_radius(t, 0.21, a)                                          # through the light openings
        self.assertTrue(np.isnan(hole[(np.abs(a) > 20.5) & (np.abs(a) < 37)]).all())
        self.assertFalse(np.isnan(hole[(np.abs(a) < 19.5) | (np.abs(a) > 38)]).any())
        self.assertTrue(np.isnan(kp.skin_radius(t, 0.9, a)).all())                 # above the tube
        self.assertEqual(kp.section(t, 0.24).shape, (int(round(360 / STEP)) * 2, 2, 2))

    def test_light_openings_are_found(self):
        eyes = kp.eye_openings(toy_shell())
        for side in (1, -1):
            e = eyes[side]
            self.assertAlmostEqual(e['inner_deg'], 20.0, delta=0.002)               # corner points are read to 0.01 mm
            self.assertAlmostEqual(e['outer_deg'], 37.5, delta=0.002)
            self.assertAlmostEqual(e['low'], 0.197, places=9)
            self.assertAlmostEqual(e['high'], 0.222, places=9)
            self.assertEqual(e['edges'], 2 * 7 + 2)
        # one opening missing, or an opening somewhere else on the shell: refused
        t = toy_shell()
        closed = np.concatenate([t, tube([(20.0 + k * STEP, 22.5 + k * STEP, [(0.197, 0.222, None)]) for k in range(7)])])
        with self.assertRaisesRegex(ValueError, 'left'):
            kp.eye_openings(closed)
        rear = t.copy()
        rear[:, :, :2] *= -1                                                       # the shell turned round
        with self.assertRaises(ValueError):
            kp.eye_openings(rear)

    def test_outline_normals(self):
        grid = np.arange(-180.0, 180.0, 0.25)
        a = np.radians(grid)
        # a round tube looks straight away from its axis (a drawn one: to within half a wall piece)
        n = kp.outline_normals(grid, kp.skin_radius(toy_shell(), 0.24, grid))
        self.assertTrue(np.allclose(np.linalg.norm(n, axis=1), 1.0))
        self.assertTrue(np.all(n[:, 0] * np.cos(a) + n[:, 1] * np.sin(a) > math.cos(math.radians(STEP / 2)) - 1e-9))
        self.assertTrue(np.allclose(n[np.argmin(np.abs(grid - 90.0))], [0.0, 1.0], atol=1e-9))     # at a corner of the tube
        # an egg shape (half axes 0.3 and 0.2 m): the normal at (x, y) is along (x / 0.3^2, y / 0.2^2)
        r = 0.3 * 0.2 / np.sqrt((0.2 * np.cos(a)) ** 2 + (0.3 * np.sin(a)) ** 2)
        want = np.stack([r * np.cos(a) / 0.09, r * np.sin(a) / 0.04], axis=1)
        want /= np.linalg.norm(want, axis=1)[:, None]
        self.assertTrue(np.allclose(kp.outline_normals(grid, r), want, atol=2e-4))
        # values known all round are read at any angle, also across the rear (+-180 degrees)
        self.assertTrue(np.allclose(kp.all_round(grid, grid, r), r))
        self.assertAlmostEqual(kp.all_round([180.0], grid, r)[0], r[0], places=12)
        self.assertAlmostEqual(kp.all_round([179.875], grid, r)[0], 0.5 * (r[0] + r[-1]), places=12)
        self.assertEqual(kp.all_round([10.0, 20.0, 30.0], grid, want).shape, (3, 2))
        self.assertTrue(np.allclose(kp.all_round([90.0], grid, want), [[0.0, 1.0]], atol=1e-9))

    def test_paint_keeps_its_seams_closed(self):
        t = toy_shell()
        skin, paint = kp.lower_band(t, gap=0.0)['tri'], kp.lower_band(t, gap=0.001)['tri']
        self.assertEqual(skin.shape, paint.shape)
        move = paint - skin
        self.assertTrue(np.allclose(move[:, :, 2], 0.0))                          # not up or down
        self.assertTrue(np.allclose(np.hypot(move[:, :, 0], move[:, :, 1]), 0.001, atol=1e-9))     # every corner 1 mm
        points = lambda x: len(np.unique(np.round(x.reshape(-1, 3), 7), axis=0))  # noqa: E731
        self.assertEqual(points(paint), points(skin))                             # shared corners stay shared
        own = skin + 0.001 * kp.unit_normals(skin)[0][:, None, :]                 # every triangle along its own normal
        self.assertGreater(points(own), 1.5 * points(skin))                       # ... would tear every seam open
        n0, n1 = kp.unit_normals(skin)[0], kp.unit_normals(paint)[0]
        self.assertTrue(np.allclose(n0, n1, atol=1e-6))                           # and no triangle is turned

    def test_band_on_the_toy_shell(self):
        t = toy_shell()
        b = kp.lower_band(t)
        self.assertAlmostEqual(b['top'], 0.222, places=9)                          # the height of the openings' top
        self.assertAlmostEqual(b['front_deg'], 37.5, delta=0.002)
        band = b['tri']
        # everything below that height all round, but not the openings and not the wall set back
        pieces = int(round(360 / STEP))
        want = PIECE * (pieces * 0.122 - 2 * 24 * 0.09 - 2 * 7 * 0.025)
        self.assertAlmostEqual(b['area'], want, delta=1e-9)
        self.assertAlmostEqual(band[:, :, 2].max(), 0.222, places=9)
        self.assertAlmostEqual(band[:, :, 2].min(), 0.10, places=9)
        r = np.hypot(band[:, :, 0], band[:, :, 1])
        self.assertTrue(np.all(np.abs(r - 0.301) < 2e-6))                          # 1 mm off the skin, none on the recess
        a = np.arange(-180.0, 180.0, 0.5)
        self.assertTrue(np.isnan(kp.skin_radius(band, 0.15, a)[(np.abs(a) > 61) & (np.abs(a) < 119)]).all())
        self.assertFalse(np.isnan(kp.skin_radius(band, 0.15, a)[(np.abs(a) < 59) | (np.abs(a) > 121)]).any())
        self.assertFalse(np.isnan(kp.skin_radius(band, 0.193, a)).any())           # the stripe over the recess goes all round
        self.assertTrue(np.isnan(kp.skin_radius(band, 0.21, a)[(np.abs(a) > 20.5) & (np.abs(a) < 37)]).all())
        self.assertTrue(np.all(kp.facing_out(band)))                               # looks outwards like the skin
        self.assertEqual(kp.lower_band(t, gap=0.003)['tri'].shape, band.shape)
        wide = kp.lower_band(t, gap=0.003)['tri']
        self.assertTrue(np.all(np.abs(np.hypot(wide[:, :, 0], wide[:, :, 1]) - 0.303) < 2e-6))
        # a face that does not look the way the outline looks is not skin: here a small wall piece
        # that stands across the tube wall, like the end faces where the two shell halves meet
        # (on the skin, looking outwards, but 60 degrees away from the way the wall looks there)
        p0 = np.array([0.0, 0.2999, 0.12])
        across = np.array([[p0, p0 + [0.0, 0.0, 0.03], p0 + 0.0002 * np.array([0.5, -0.866, 0.0])]])
        self.assertTrue(kp.facing_out(across).all())
        self.assertTrue(np.allclose(kp.unit_normals(across)[0], [[0.866, 0.5, 0.0]], atol=1e-3))
        self.assertEqual(kp.lower_band(np.concatenate([t, across]))['tri'].shape, band.shape)
        self.assertEqual(len(kp.lower_band(np.concatenate([t, across]), tol=0.02)['tri']), len(band) + 2 * 48)   # tol: the recess too

    def test_front_follows_the_line_of_the_shell_the_rest_is_cut(self):
        """Between the lights the band ends where the triangles of the shell end (the line drawn in
        it); round the rest of the body there is no such line and the triangles are cut."""
        cols = []
        for k in range(int(round(360 / STEP))):
            a0 = -180.0 + k * STEP
            front = abs(a0 + STEP / 2) < 30
            cols.append((a0, a0 + STEP, [(0.10, 0.19, None), (0.19, 0.60, None)] if front else [(0.10, 0.60, None)]))
        eyes = {s: dict(inner_deg=15.0, outer_deg=30.0, low=0.2, high=0.222, edges=9) for s in (1, -1)}
        b = kp.lower_band(tube(cols), eyes=eyes)
        c = b['tri'].mean(axis=1)
        ang, top = np.abs(kp.angle_deg(c)), b['tri'][:, :, 2].max(axis=1)
        self.assertAlmostEqual(top[ang < 30].max(), 0.19, places=9)                # whole triangles, up to their own line
        self.assertAlmostEqual(top[ang > 30].max(), 0.222, places=9)               # cut at the height of the lights
        pieces = int(round(360 / STEP))
        self.assertAlmostEqual(b['area'], PIECE * (24 * 0.09 + (pieces - 24) * 0.122), delta=1e-9)
        with self.assertRaisesRegex(ValueError, 'not closed'):                     # a shell that is open at the reference height
            kp.lower_band(tube(cols[:100]), eyes=eyes)

    def test_stl_text(self):
        t = toy_shell()[:5]
        raw = kp.stl_bytes(t, name='toy')
        self.assertEqual(len(raw), 84 + 50 * 5)
        self.assertEqual(raw[:3], b'toy')
        self.assertFalse(raw.startswith(b'solid'))                                 # a binary file must not look like a text one
        d = tempfile.mkdtemp()
        try:
            path = os.path.join(d, 'toy.stl')
            with open(path, 'wb') as f:
                f.write(raw)
            self.assertTrue(np.allclose(km.read_stl(path), t, atol=1e-7))
        finally:
            shutil.rmtree(d)


class TestKitiColours(unittest.TestCase):
    """v0.3.6: the colours of urdf/kiti_look.urdf as in kiti_description/Figure 1.jpg and One.3.24.jpg:
    a blue band round the lower part of the body, dark lower front lights, body and bumpers grey."""

    @classmethod
    def setUpClass(cls):
        cls.m = km.load_urdf(read(LOOK_URDF))
        cls.v = {v['name']: v for v in cls.m['visuals']}
        cls.have = os.path.isdir(KITI_MESHES) and not km.missing_meshes(cls.m, finder)
        cls.t = {}
        if cls.have:
            cls.t = {v['name']: km.visual_triangles(v, finder) for v in cls.m['visuals']}
            cls.shell = np.vstack([cls.t[n] for n in kp.SHELL_PARTS])
            cls.eyes = kp.eye_openings(cls.shell)
            cls.band = cls.t['paint_lower_band']

    def need_meshes(self):
        if not self.have:
            self.skipTest('the STL files of kiti_description/meshes are not in this workspace')

    def test_which_part_has_which_colour(self):
        rgb = lambda n: self.v[n]['rgba'][:3]                                       # noqa: E731
        blue, grey, dark = rgb('Cover_rear_05'), rgb('Body_rear_02'), rgb('Chesis_07')
        self.assertEqual(kp.SHELL_PARTS, BODY_PARTS)
        for n in ('Cover_front_04', 'CoverToBodyMount_06', 'Front_LightCamera_mount_03', 'paint_lower_band'):
            self.assertEqual(rgb(n), blue, n)                                       # one blue, top and bottom
        for n in ('Front_part_01', 'Front_bamper', 'Rear_bamper_09'):
            self.assertEqual(rgb(n), grey, n)
        for n in ('Front_bottom_13_left', 'Front_bottom_13_right'):
            self.assertEqual(rgb(n), dark, n)
        # blue is blue, the body is a light grey, the lights are dark
        self.assertTrue(blue[2] > 0.7 and blue[2] > blue[1] + 0.2 and blue[1] > blue[0] + 0.3, blue)
        self.assertTrue(min(grey) > 0.7 and max(grey) - min(grey) < 0.05, grey)
        self.assertLess(max(dark), 0.3)
        # no material is left that no part uses
        root = ET.fromstring(read(LOOK_URDF))
        named = {m.get('name') for m in root.findall('material')}
        used = {m.get('name') for v in root.iter('visual') for m in v.findall('material')}
        self.assertEqual(named, used)

    def test_band_file_is_what_the_tool_makes_for_this_urdf(self):
        """Guards against a paint file left over from another shell or another rule."""
        self.need_meshes()
        with open(os.path.join(MESHES, kp.BAND_FILE), 'rb') as f:
            raw = f.read()
        b = kp.lower_band(self.shell)
        self.assertEqual(raw, kp.stl_bytes(b['tri'], name=kp.BAND_NOTE))
        self.assertEqual(len(raw), 84 + 50 * len(b['tri']))                         # RViz tells a binary STL by this
        self.assertEqual(km.resolve_uri(self.v['paint_lower_band']['uri'], finder), os.path.join(MESHES, kp.BAND_FILE))
        self.assertIn('scripts/kiti_paint_make.py', read(os.path.join(PKG, 'CMakeLists.txt')))

    def test_light_openings_of_the_real_shell(self):
        self.need_meshes()
        for side in (1, -1):
            e = self.eyes[side]
            self.assertTrue(19 < e['inner_deg'] < 22 and 35 < e['outer_deg'] < 39, e)
            self.assertTrue(0.19 < e['low'] < 0.20 and 0.22 < e['high'] < 0.225, e)
        for k in ('inner_deg', 'outer_deg', 'low', 'high'):                         # the same on both sides
            self.assertAlmostEqual(self.eyes[1][k], self.eyes[-1][k], delta=0.02 if k.endswith('deg') else 2e-4)

    def test_where_the_band_is(self):
        """As in the pictures: the whole lower front, a stripe along both sides over the wheel recess
        that goes down before and behind it, and (assumed) the rear like the front."""
        self.need_meshes()
        top = max(e['high'] for e in self.eyes.values())
        band, shell = self.band, self.shell
        self.assertAlmostEqual(band[:, :, 2].max(), top, delta=1e-4)
        self.assertAlmostEqual(band[:, :, 2].min(), shell[:, :, 2].min(), delta=0.002)       # down to the lower edge
        there = lambda z, a: ~np.isnan(kp.skin_radius(band, z, np.atleast_1d(np.asarray(a, dtype=float))))   # noqa: E731
        # straight ahead and between the lights: from the lower edge up to the line drawn in the shell,
        # which is lower than the tips of the lights; nothing above it
        ahead = np.arange(-18.0, 18.1, 2.0)
        for z in (0.110, 0.130, 0.150, 0.170, 0.185):
            self.assertTrue(there(z, ahead).all(), z)
        for z in (0.200, 0.210, 0.220):
            self.assertFalse(there(z, ahead).any(), z)
        # round the front corners, outside the lights, it is as high as their tips
        for a in (40.0, 44.0, -40.0, -44.0):
            self.assertTrue(there(top - 0.002, a).all(), a)
            self.assertFalse(there(top + 0.002, a).any(), a)
        # the two sides: the stripe over the recess (straight to the side: +-90 degrees) ...
        for a in (70.0, 90.0, 110.0, -70.0, -90.0, -110.0):
            for z in (0.200, 0.210, 0.220):
                self.assertTrue(there(z, a).all(), (a, z))
            for z in (0.110, 0.140, 0.170, 0.180):                                  # ... the set-back wall under it stays grey
                self.assertFalse(there(z, a).any(), (a, z))
            self.assertFalse(there(top + 0.002, a).any(), a)
        # ... which goes down to the lower edge behind the recess, and all of the rear is blue
        rear = np.arange(140.0, 221.0, 4.0)
        for z in (0.110, 0.160, 0.170, 0.200, 0.220):
            self.assertTrue(there(z, rear).all(), z)
        self.assertFalse(there(top + 0.002, rear).any())
        # the holes of the two back lights are left free
        back = self.t['Back_light_11_left'].reshape(-1, 3)
        y, z = 0.5 * (back[:, 1].min() + back[:, 1].max()), 0.5 * (back[:, 2].min() + back[:, 2].max())
        for side in (1, -1):
            self.assertFalse(there(z, math.degrees(math.atan2(side * y, shell[:, :, 0].min()))).any())

    def test_band_is_paint_on_the_skin(self):
        """A millimetre off the shell wherever it is, on nothing but the outer skin, with closed seams."""
        self.need_meshes()
        a = np.arange(-180.0, 180.0, 1.0)
        seen = 0
        for z in (0.110, 0.150, 0.185, 0.200, 0.215):
            paint, skin = kp.skin_radius(self.band, z, a), kp.skin_radius(self.shell, z, a)
            there = ~np.isnan(paint)
            seen += there.sum()
            off = (paint - skin)[there]                                             # measured along the line from the axis
            self.assertFalse(np.isnan(off).any(), z)
            self.assertGreater(off.min(), 0.0006, z)                                # never in the wall
            self.assertLess(off.max(), 0.0025, z)                                   # never standing off
            self.assertLess(np.median(off), 0.0011, z)
            # where there is no paint at this height the wall is set back, is an opening, or is
            # above the line at the front
            ref = kp.skin_radius(self.shell, kp.SKIN_REF_Z, a)
            flush = ~np.isnan(skin) & (np.abs(skin - ref) < 0.0002)
            if z < 0.19:
                self.assertTrue(there[flush].all(), z)
                self.assertFalse(there[~np.isnan(skin) & (ref - skin > 0.002)].any(), z)
        self.assertGreater(seen, 1000)
        self.assertTrue(np.all(kp.facing_out(self.band, least=0.2)))
        # at right angles to the skin: the same pieces of skin without the gap are the skin itself.
        # Every corner moved 1 mm, level; no triangle (but hair-thin ones) is turned by it
        skin = kp.lower_band(self.shell, gap=0.0)['tri']
        self.assertEqual(skin.shape, self.band.shape)
        move = self.band - skin
        self.assertTrue(np.allclose(move[:, :, 2], 0.0, atol=1e-7))
        self.assertTrue(np.allclose(np.hypot(move[:, :, 0], move[:, :, 1]), kp.PAINT_GAP_M, atol=2e-7))
        n0, area = kp.unit_normals(skin)
        real = area > 1e-8
        off = np.einsum('ijk,ik->ij', move, n0)[real]
        self.assertGreater(off.min(), 0.0007)
        self.assertLessEqual(off.max(), kp.PAINT_GAP_M + 1e-7)
        self.assertGreater(off.mean(), 0.00095)
        turned = np.einsum('ij,ij->i', n0, kp.unit_normals(self.band)[0])[real]
        self.assertGreater(turned.min(), math.cos(math.radians(5.0)))
        # closed seams: every corner point is shared, as on the skin under it
        points = np.unique(np.round(self.band.reshape(-1, 3), 6), axis=0)
        self.assertLess(len(points), 0.4 * 3 * len(self.band))
        # it does not change the outline of the robot seen from above (config/nav/footprint.yaml)
        every = np.vstack([t.reshape(-1, 3) for n, t in self.t.items() if n != 'paint_lower_band'])
        p = self.band.reshape(-1, 3)
        self.assertTrue(np.all(p[:, :2].min(axis=0) > every[:, :2].min(axis=0)))
        self.assertTrue(np.all(p[:, :2].max(axis=0) < every[:, :2].max(axis=0)))

    def test_lower_front_lights_sit_in_their_openings(self):
        self.need_meshes()
        left, right = self.t['Front_bottom_13_right'], self.t['Front_bottom_13_left']    # file names: seen from the front
        for side, lamp in ((1, left), (-1, right)):
            e = self.eyes[side]
            p = lamp.reshape(-1, 3)
            ang = side * kp.angle_deg(p)
            # as large as the opening, with a rim of a few millimetres behind the skin
            self.assertTrue(e['inner_deg'] - 1.5 < ang.min() < e['inner_deg'] + 0.1, ang.min())
            self.assertTrue(e['outer_deg'] - 0.1 < ang.max() < e['outer_deg'] + 2.5, ang.max())
            self.assertTrue(e['low'] - 0.004 < p[:, 2].min() < e['low'] + 0.0005, p[:, 2].min())
            self.assertTrue(e['high'] - 0.0005 < p[:, 2].max() < e['high'] + 0.004, p[:, 2].max())
            # its glass follows the skin, 2 mm proud of it: in front of the paint round it
            a = side * np.linspace(e['inner_deg'] + 4.0, e['outer_deg'] - 6.0, 7)
            z = e['low'] + 0.006
            glass = kp.skin_radius(lamp, z, a)
            wall = kp.skin_radius(self.shell, kp.SKIN_REF_Z, a)
            self.assertFalse(np.isnan(glass).any(), side)
            self.assertTrue(np.all(np.abs(glass - wall - 0.002) < 0.0005), glass - wall)
            self.assertTrue(np.all(glass - wall > kp.PAINT_GAP_M + 0.0005))
            # not turned inside out by the way it is put on
            volume = np.einsum('ij,ij->i', lamp[:, 0], np.cross(lamp[:, 1], lamp[:, 2])).sum() / 6.0
            self.assertGreater(volume, 5e-6, side)
        # the two are mirror images of each other
        lo_l, hi_l = left.reshape(-1, 3).min(axis=0), left.reshape(-1, 3).max(axis=0)
        lo_r, hi_r = right.reshape(-1, 3).min(axis=0), right.reshape(-1, 3).max(axis=0)
        self.assertTrue(np.allclose(lo_l[[0, 2]], lo_r[[0, 2]], atol=1e-4) and np.allclose(hi_l[[0, 2]], hi_r[[0, 2]], atol=1e-4))
        self.assertTrue(np.allclose([lo_l[1], hi_l[1]], [-hi_r[1], -lo_r[1]], atol=1e-4))
        area = lambda t: kp.unit_normals(t)[1].sum()                                # noqa: E731
        self.assertAlmostEqual(area(left), area(right), delta=0.005 * area(left))


class TestKitiWheels(unittest.TestCase):
    """v0.3.6: the six wheels of urdf/kiti_look.urdf as honeycomb tyres, in the size the 3D model had."""

    @classmethod
    def setUpClass(cls):
        cls.m = km.load_urdf(read(LOOK_URDF))
        cls.v = {v['name']: v for v in cls.m['visuals']}

    def test_tyre_is_a_closed_shape_of_the_asked_size(self):
        rubber, inside = kw.tire_parts()
        whole = kw.tire()
        self.assertEqual(len(whole), len(rubber) + len(inside))
        self.assertEqual(kw.open_edges(whole), 0)                    # closed, looking one way everywhere ...
        self.assertGreater(kw.volume(whole), 0.0)                    # ... outwards
        self.assertGreater(kw.open_edges(rubber), 0)                 # the rubber alone has the holes open
        self.assertGreater(kw.open_edges(np.concatenate([whole[:-1], whole[-1:, ::-1]])), 0)    # one triangle turned round
        p = whole.reshape(-1, 3)
        r = np.hypot(p[:, 0], p[:, 2])
        self.assertAlmostEqual(r.max(), kw.WHEEL_RADIUS_M, places=9)
        self.assertAlmostEqual(p[:, 1].max(), kw.WHEEL_WIDTH_M / 2, places=9)
        self.assertAlmostEqual(p[:, 1].min(), -kw.WHEEL_WIDTH_M / 2, places=9)
        self.assertAlmostEqual(r.min(), kw.ROW_RADII[0], places=9)
        self.assertAlmostEqual(p[np.argmax(r), 1], 0.0, places=9)    # the largest radius is on the centre line
        # round the axle: the same seen from the front and from above, to a part in a thousand
        self.assertAlmostEqual(p[:, 0].max(), p[:, 2].max(), delta=1e-4)
        self.assertAlmostEqual(p[:, 2].min(), -kw.WHEEL_RADIUS_M, places=9)    # a point stands on the ground
        solid = math.pi * (kw.WHEEL_RADIUS_M ** 2 - kw.ROW_RADII[0] ** 2) * kw.WHEEL_WIDTH_M
        self.assertTrue(0.75 * solid < kw.volume(whole) < solid)
        # another size keeps the shape rules; a wheel too small for the hole rows is refused
        big = kw.tire(radius=0.127, width=0.06).reshape(-1, 3)
        self.assertAlmostEqual(np.hypot(big[:, 0], big[:, 2]).max(), 0.127, places=9)
        self.assertAlmostEqual(np.ptp(big[:, 1]), 0.06, places=9)
        with self.assertRaises(ValueError):
            kw.tire(radius=0.06)
        with self.assertRaises(ValueError):
            kw.tire(hole_radii=(0.006, 0.0036))

    def test_honeycomb_holes(self):
        """Two rows of round pockets in each side wall, the outer row standing between the inner one."""
        rubber, inside = kw.tire_parts()
        c = inside.mean(axis=1)
        floor = np.abs(np.abs(c[:, 1]) - (kw.WHEEL_WIDTH_M / 2 - kw.HOLE_DEPTH_M)) < 1e-9
        self.assertEqual(floor.sum(), 2 * 2 * kw.HOLES * 2 * (kw.ALONG + kw.ACROSS))       # a fan per hole
        n = np.cross(inside[:, 1] - inside[:, 0], inside[:, 2] - inside[:, 0])
        self.assertTrue(np.all(n[floor][:, 1] * c[floor][:, 1] > 0))               # floors look out of the wheel
        # all of the inside lies within the two rows and below the side wall face
        r = np.hypot(inside[:, :, 0], inside[:, :, 2])
        self.assertTrue(kw.ROW_RADII[0] < r.min() and r.max() < kw.ROW_RADII[2])
        self.assertLessEqual(np.abs(inside[:, :, 1]).max(), kw.WHEEL_WIDTH_M / 2 + 1e-12)
        for side in (1, -1):
            for row, (r_in, r_out, rho) in enumerate(zip(kw.ROW_RADII[:-1], kw.ROW_RADII[1:], kw.HOLE_RADII)):
                f = floor & (side * c[:, 1] > 0) & (np.hypot(c[:, 0], c[:, 2]) > r_in) & (np.hypot(c[:, 0], c[:, 2]) < r_out)
                # the middle of a hole is the corner that all triangles of its floor share
                corners, count = np.unique(np.round(inside[f].reshape(-1, 3), 9), axis=0, return_counts=True)
                mid, rim = corners[count == 2 * (kw.ALONG + kw.ACROSS)], corners[count == 2]
                self.assertEqual(len(mid), kw.HOLES, (side, row))
                self.assertEqual(len(rim), kw.HOLES * 2 * (kw.ALONG + kw.ACROSS))
                self.assertTrue(np.allclose(np.hypot(mid[:, 0], mid[:, 2]), 0.5 * (r_in + r_out)))
                ang = np.sort(np.degrees(np.arctan2(mid[:, 2], mid[:, 0])) % 360.0)
                step = 360.0 / kw.HOLES
                self.assertTrue(np.allclose(np.diff(ang), step))
                self.assertAlmostEqual(ang[0] % step, (0.5 + 0.5 * row) * step % step, places=6)   # rows half a cell apart
                d = np.linalg.norm(rim[:, None, :] - mid[None], axis=2).min(axis=1)
                self.assertTrue(np.all(np.abs(d - rho) < 0.03 * rho), (d.min(), d.max()))            # round
        # the rubber's side wall face has the holes cut out: nothing of it over a hole's middle
        face = rubber[np.abs(np.abs(rubber[:, :, 1].mean(axis=1)) - kw.WHEEL_WIDTH_M / 2) < 1e-12]
        area = 0.5 * np.linalg.norm(np.cross(face[:, 1] - face[:, 0], face[:, 2] - face[:, 0]), axis=1).sum()
        ring = math.pi * (kw.ROW_RADII[2] ** 2 - kw.ROW_RADII[0] ** 2)
        holes = kw.HOLES * math.pi * (kw.HOLE_RADII[0] ** 2 + kw.HOLE_RADII[1] ** 2)
        self.assertAlmostEqual(area, 2 * (ring - holes), delta=0.03 * 2 * ring)
        self.assertLess(area, 2 * ring * 0.93)

    def test_hub(self):
        h = kw.hub()
        self.assertEqual(kw.open_edges(h), 0)
        self.assertGreater(kw.volume(h), 0.0)
        p = h.reshape(-1, 3)
        r = np.hypot(p[:, 0], p[:, 2])
        self.assertTrue(kw.ROW_RADII[0] < r.max() < kw.ROW_RADII[0] + 0.001)       # its rim is just inside the tyre
        self.assertLess(np.abs(p[:, 1]).max(), kw.WHEEL_WIDTH_M / 2)               # and it does not stand out of it
        self.assertTrue(np.allclose(np.sort(p[:, 1]), np.sort(-p[:, 1]), atol=1e-12))    # the same on both sides

    def test_files_and_the_urdf(self):
        rubber, inside = kw.tire_parts()
        for name, note, tri in ((kw.TIRE_FILE, kw.TIRE_NOTE, rubber), (kw.HOLES_FILE, kw.HOLES_NOTE, inside),
                                (kw.HUB_FILE, kw.HUB_NOTE, kw.hub())):
            with open(os.path.join(MESHES, name), 'rb') as f:
                self.assertEqual(f.read(), kp.stl_bytes(tri, name=note), name)
            self.assertLessEqual(len(note), 80)
        self.assertIn('scripts/kiti_wheel_make.py', read(os.path.join(PKG, 'CMakeLists.txt')))
        places = set()
        for side, y in (('left', 0.256), ('right', -0.256)):
            for end, x in (('front', 0.2032), ('middle', 0.0), ('rear', -0.2032)):
                for kind, file in (('wheel', kw.TIRE_FILE), ('holes', kw.HOLES_FILE), ('hub', kw.HUB_FILE)):
                    v = self.v['%s_%s_%s' % (kind, side, end)]
                    self.assertEqual(v['uri'], 'package://daga_guided_follower/meshes/' + file)
                    # where the cylinders of v0.3.3 were: on the axle of kiti.xacro, standing on the ground
                    self.assertTrue(np.allclose(v['T'][:3, 3], [x, y, kw.WHEEL_RADIUS_M], atol=1e-9), v['name'])
                    self.assertTrue(np.allclose(v['T'][:3, :3], np.eye(3)))
                    places.add(v['name'])
        self.assertEqual(len(places), 18)
        rgb = lambda n: self.v[n]['rgba'][:3]                                       # noqa: E731
        self.assertTrue(max(rgb('holes_left_front')) < 0.1 < min(rgb('wheel_left_front')) and max(rgb('wheel_left_front')) < 0.25)
        tri = km.visual_triangles(self.v['wheel_left_front'], finder).reshape(-1, 3)
        self.assertAlmostEqual(tri[:, 2].min(), 0.0, places=6)                     # on the ground
        self.assertAlmostEqual(tri[:, 2].max(), 2 * kw.WHEEL_RADIUS_M, places=6)
        self.assertAlmostEqual(tri[:, 1].max(), 0.256 + kw.WHEEL_WIDTH_M / 2, places=6)   # the outline of footprint.yaml


def check_script():
    """scripts/kiti_model_check.py as a module (its drawing is tested here)."""
    spec = importlib.util.spec_from_file_location('kiti_model_check', os.path.join(PKG, 'scripts', 'kiti_model_check.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestDrawing(unittest.TestCase):
    """The offline picture of kiti_model_check.py: every pixel shows the nearest surface, so a layer
    of paint a millimetre on a wall is drawn on the wall, and behind what stands in front of it."""

    GREY, BLUE, BLACK = np.array([0.8, 0.8, 0.8]), np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, 0.0])

    @classmethod
    def setUpClass(cls):
        try:
            cls.chk = check_script()
        except ImportError as e:
            raise unittest.SkipTest('kiti_model_check.py cannot be loaded here: %s' % e)

    @staticmethod
    def square(x, y0, y1, z0, z1, n=1):
        """A wall piece at the distance x in front of the origin, looking forward (+x): n x n squares."""
        ys, zs = np.linspace(y0, y1, n + 1), np.linspace(z0, z1, n + 1)
        tri = []
        for i in range(n):
            for k in range(n):
                a, b, c, d = (x, ys[i], zs[k]), (x, ys[i + 1], zs[k]), (x, ys[i + 1], zs[k + 1]), (x, ys[i], zs[k + 1])
                tri += [(a, b, c), (a, c, d)]
        return np.array(tri, dtype=float)

    def look(self, parts, px=200.0):
        u, v, d = self.chk.view_axes(0.0, 0.0)                    # the camera in front of the robot
        self.assertTrue(np.allclose(d, [-1, 0, 0]) and np.allclose(u, [0, 1, 0]) and np.allclose(v, [0, 0, 1]))
        return self.chk.raster(parts, u, v, d, (-0.5, 0.5, 0.0, 1.0), px)

    def at(self, img, y, z, px=200.0):
        return img[int(z * px), int((y + 0.5) * px)]

    def test_nearest_surface_wins_whatever_the_order(self):
        wall = (self.GREY, self.square(0.0, -0.4, 0.4, 0.1, 0.9))                    # two large triangles
        paint = (self.BLUE, self.square(0.001, -0.2, 0.2, 0.3, 0.5, n=8))           # 1 mm on it, small triangles
        post = (self.BLACK, self.square(0.3, 0.1, 0.3, 0.0, 1.0))                   # stands in front of both
        for parts in ([wall, paint, post], [post, paint, wall], [paint, post, wall]):
            img = self.look(parts)
            self.assertEqual(img.shape, (200, 200, 3))
            on_wall, on_paint = self.at(img, -0.3, 0.7), self.at(img, -0.1, 0.4)
            self.assertTrue(on_wall[0] == on_wall[1] == on_wall[2] and 0.5 < on_wall[0] < 0.8, on_wall)   # grey, shaded
            self.assertTrue(on_paint[0] == on_paint[1] == 0.0 and on_paint[2] > 0.6, on_paint)            # blue
            self.assertTrue(np.all(self.at(img, 0.2, 0.4) == 0.0))                   # the post hides paint ...
            self.assertTrue(np.all(self.at(img, 0.2, 0.8) == 0.0))                   # ... and wall
            self.assertTrue(np.all(self.at(img, -0.45, 0.5) == 1.0))                 # nothing there: white
            self.assertTrue(np.all(self.at(img, 0.0, 0.95) == 1.0))
        # the whole painted patch is blue: no pixel of the wall shines through at a seam
        img = self.look([wall, paint])
        patch = img[61:99, 61:139]
        self.assertTrue(np.all(patch[:, :, 0] == 0.0) and np.all(patch[:, :, 2] > 0.6))
        # paint that lies BEHIND the wall is not seen
        behind = (self.BLUE, self.square(-0.001, -0.2, 0.2, 0.3, 0.5, n=8))
        self.assertTrue(np.array_equal(self.look([wall, behind]), self.look([wall])))

    def test_faces_turned_away_are_not_drawn(self):
        wall = self.square(0.0, -0.4, 0.4, 0.1, 0.9)
        self.assertTrue(np.all(self.look([(self.GREY, wall[:, ::-1])]) == 1.0))
        self.assertLess(self.look([(self.GREY, wall)]).min(), 0.9)

    def test_a_colour_per_triangle_and_the_scale(self):
        t = self.square(0.0, -0.25, 0.25, 0.25, 0.75, n=2)                           # four squares of 0.25 m
        rgb = np.repeat(np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0], [0, 0, 0]]), 2, axis=0)
        img = self.look([(rgb, t)], px=100.0)
        self.assertEqual(img.shape, (100, 100, 3))
        self.assertEqual(int(np.argmax(self.at(img, -0.125, 0.375, 100.0))), 0)      # left low: red
        self.assertEqual(int(np.argmax(self.at(img, -0.125, 0.625, 100.0))), 1)      # left high: green
        self.assertEqual(int(np.argmax(self.at(img, 0.125, 0.375, 100.0))), 2)       # right low: blue
        drawn = (img < 0.999).any(axis=2)
        self.assertEqual(drawn.sum(), 50 * 50)                                       # 0.5 x 0.5 m at 100 px/m
        rows, cols = np.nonzero(drawn)
        self.assertEqual((rows.min(), rows.max(), cols.min(), cols.max()), (25, 74, 25, 74))


class TestLaunchAndRvizFiles(unittest.TestCase):
    def test_default_is_the_plain_rover(self):
        s = read(os.path.join(PKG, 'launch', 'guided_nav_sim.launch'))
        self.assertIn('<arg name="rover_model" default="kiti"/>', s)   # default since 2026-12-18
        self.assertIn('<include unless="$(eval rover_model == \'kiti\')" file="$(find daga_simulation)/launch/gazebo_rover.launch">', s)
        self.assertEqual(s.count('gazebo_rover.launch">'), 1)
        self.assertEqual(s.count('<group if="$(eval rover_model == \'kiti\')">'), 1)
        # kiti_description is touched only inside that group, never by the default launch
        self.assertNotIn('kiti_description)', s)
        g = s[s.index('<group if="$(eval rover_model == \'kiti\')">'):]
        g = g[:g.index('</group>')]
        self.assertIn('include/kiti_model.launch', g)
        self.assertIn('include/gazebo_kiti.launch', g)

    def test_display_files_start_no_planner_and_no_command_source(self):
        for name, allowed in (('kiti_model.launch', {('robot_state_publisher', 'robot_state_publisher'),
                                                     ('tf2_ros', 'static_transform_publisher')}),
                              ('gazebo_kiti.launch', {('daga_guided_follower', 'sim_spawn_kiti_rover.py')})):
            r = ET.parse(os.path.join(PKG, 'launch', 'include', name)).getroot()
            nodes = {(n.get('pkg'), n.get('type')) for n in r.iter('node')}
            self.assertEqual(nodes, allowed, name)
        for script in ('sim_spawn_kiti_rover.py', 'kiti_display_urdf.py', 'kiti_model_check.py', 'kiti_logo_make.py'):
            s = read(os.path.join(PKG, 'scripts', script))
            for word in ('Publisher(', 'cmd_vel', 'setpoint', 'move_base', 'Subscriber('):
                self.assertNotIn(word, s, '%s: %s' % (script, word))
            self.assertTrue(os.access(os.path.join(PKG, 'scripts', script), os.X_OK), script)
        for module in ('kiti_model.py', 'kiti_logo.py'):
            self.assertFalse(re.search(r'^\s*(import|from)\s+(rospy|rospkg)', read(os.path.join(PKG, 'src', 'daga_guided_follower', module)), re.M), module)

    def test_gazebo_settings_match_the_plain_launch(self):
        mine = ET.parse(os.path.join(PKG, 'launch', 'include', 'gazebo_kiti.launch')).getroot()
        inc = mine.find('include')
        args = {a.get('name'): a.get('value') for a in inc.findall('arg')}
        self.assertEqual(inc.get('file'), '$(find gazebo_ros)/launch/empty_world.launch')
        self.assertEqual(args['world_name'], '$(find daga_simulation)/worlds/map$(arg map_id).world')
        self.assertEqual((args['paused'], args['use_sim_time']), ('false', 'false'))
        theirs = os.path.join(SRC, 'daga_simulation', 'launch', 'gazebo_rover.launch')
        if os.path.isfile(theirs):
            t = ET.parse(theirs).getroot().find('include')
            self.assertEqual(args, {a.get('name'): a.get('value') for a in t.findall('arg')})
            self.assertEqual(inc.get('file'), t.get('file'))

    def test_rviz_config_shows_the_model_and_the_navigation_data(self):
        d = yaml.safe_load(read(os.path.join(PKG, 'config', 'nav', 'guided_nav_kiti.rviz')))
        disp = d['Visualization Manager']['Displays']
        model = [x for x in disp if x['Class'] == 'rviz/RobotModel']
        self.assertEqual(len(model), 1)
        self.assertEqual(model[0]['Robot Description'], '/kiti_model/robot_description')
        self.assertEqual(model[0]['TF Prefix'], 'kiti')
        self.assertTrue(model[0]['Enabled'])
        topics = {x.get('Topic') for x in disp}
        old = yaml.safe_load(read(os.path.join(PKG, 'config', 'nav', 'guided_nav.rviz')))
        for x in old['Visualization Manager']['Displays']:          # nothing of the old view is lost
            if x.get('Topic'):
                self.assertIn(x['Topic'], topics)
        self.assertEqual(d['Visualization Manager']['Global Options']['Fixed Frame'], 'odom')
        m = read(os.path.join(PKG, 'launch', 'include', 'kiti_model.launch'))
        self.assertIn('<group ns="kiti_model">', m)
        self.assertIn('<arg name="tf_prefix" default="kiti"/>', m)
        self.assertIn('<arg name="urdf" default="$(find daga_guided_follower)/urdf/kiti_look.urdf"/>', m)


if __name__ == '__main__':
    unittest.main()
