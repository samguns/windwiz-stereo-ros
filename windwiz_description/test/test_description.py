# SPDX-License-Identifier: Apache-2.0

"""Checks for the WindWiz camera description."""

import hashlib
import math
import os
import struct
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory('windwiz_description'))
SOURCE = Path(__file__).resolve().parents[1]
REPO = SOURCE.parent
MACRO = SHARE / 'urdf' / '_windwiz.urdf.xacro'
STANDALONE = SHARE / 'urdf' / 'test_windwiz_camera.urdf.xacro'

# Frame suffixes published by windwiz_camera, from windwiz_camera/include/windwiz_camera/calibration.hpp.
DRIVER_SUFFIXES = {
    'link',
    'left_frame',
    'left_optical_frame',
    'right_frame',
    'right_optical_frame',
    'color_frame',
    'color_optical_frame',
    'depth_frame',
    'depth_optical_frame',
    'imu_optical_frame',
}


def expand(path, **mappings):
    command = ['xacro', str(path)] + [f'{key}:={value}' for key, value in mappings.items()]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    return ET.fromstring(result.stdout)


def expand_macro(tmp_path, instances):
    body = '\n'.join(instances)
    document = f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test">
  <xacro:include filename="{MACRO}"/>
  <link name="base_link"/>
  <link name="mount_link"/>
  {body}
</robot>
"""
    path = tmp_path / 'robot.urdf.xacro'
    path.write_text(document)
    return expand(path)


def links(root):
    return {link.get('name') for link in root.findall('link')}


def joints(root):
    return {joint.get('name'): joint for joint in root.findall('joint')}


def floats(text):
    return [float(value) for value in text.split()]


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]
    ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]

    def multiply(a, b):
        return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

    return multiply(rz, multiply(ry, rx))


def apply(matrix, translation, point):
    return [sum(matrix[i][k] * point[k] for k in range(3)) + translation[i] for i in range(3)]


def stl_vertices(path):
    data = Path(path).read_bytes()
    count = struct.unpack('<I', data[80:84])[0]
    vertices = []
    for index in range(count):
        offset = 84 + index * 50 + 12
        for vertex in range(3):
            start = offset + vertex * 12
            vertices.append(struct.unpack('<fff', data[start:start + 12]))
    return vertices


def test_installed_mesh_is_the_supplied_mesh():
    installed = SHARE / 'meshes' / 'vikit_triple_lens.stl'
    supplied = REPO / 'vikit_triple_lens.stl'
    assert installed.is_file()
    if supplied.is_file():
        assert hashlib.sha256(installed.read_bytes()).digest() == hashlib.sha256(supplied.read_bytes()).digest()


def test_visual_uses_supplied_mesh_at_physical_size():
    root = expand(STANDALONE)
    link = next(item for item in root.findall('link') if item.get('name') == 'camera_link')
    mesh = link.find('visual/geometry/mesh')
    assert mesh is not None
    assert mesh.get('filename') == 'package://windwiz_description/meshes/vikit_triple_lens.stl'
    scale = floats(mesh.get('scale'))
    assert scale == [0.001, 0.001, 0.001]

    origin = link.find('visual/origin')
    rotation = rpy_matrix(*floats(origin.get('rpy')))
    translation = floats(origin.get('xyz'))
    points = [
        apply(rotation, translation, [coordinate * factor for coordinate, factor in zip(vertex, scale)])
        for vertex in stl_vertices(SHARE / 'meshes' / 'vikit_triple_lens.stl')
    ]
    extents = [max(p[i] for p in points) - min(p[i] for p in points) for i in range(3)]
    # Body X is depth, body Y is width, body Z is height.
    assert extents[0] == pytest.approx(0.0278, abs=0.001)
    assert extents[1] == pytest.approx(0.105, abs=0.001)
    assert extents[2] == pytest.approx(0.030, abs=0.001)

    # Mesh +Z, the lens face, points along body +X.
    forward = apply(rotation, [0, 0, 0], [0, 0, 1])
    assert forward == pytest.approx([1, 0, 0], abs=1e-9)

    # Left stereo lens center, (-26.8, 15.4034, 13.9) mm, lies at the link origin.
    lens = apply(rotation, translation, [-0.0268, 0.0154034, 0.0139])
    assert lens == pytest.approx([0, 0, 0], abs=0.0005)


def test_collision_box_encloses_body():
    root = expand(STANDALONE)
    link = next(item for item in root.findall('link') if item.get('name') == 'camera_link')
    box = link.find('collision/geometry/box')
    assert box is not None
    size = floats(box.get('size'))
    center = floats(link.find('collision/origin').get('xyz'))

    origin = link.find('visual/origin')
    rotation = rpy_matrix(*floats(origin.get('rpy')))
    translation = floats(origin.get('xyz'))
    points = [
        apply(rotation, translation, [coordinate * 0.001 for coordinate in vertex])
        for vertex in stl_vertices(SHARE / 'meshes' / 'vikit_triple_lens.stl')
    ]
    for axis in range(3):
        low = min(p[axis] for p in points)
        high = max(p[axis] for p in points)
        assert center[axis] - size[axis] / 2 <= low + 1e-6
        assert center[axis] + size[axis] / 2 >= high - 1e-6


def test_box_visual_can_replace_mesh():
    root = expand(STANDALONE, visual='box')
    link = next(item for item in root.findall('link') if item.get('name') == 'camera_link')
    assert link.find('visual/geometry/mesh') is None
    assert floats(link.find('visual/geometry/box').get('size')) == pytest.approx([0.0278, 0.105, 0.030])


def test_invalid_visual_is_reported(tmp_path):
    result = subprocess.run(['xacro', str(STANDALONE), 'visual:=sphere'],
                            capture_output=True, text=True, check=False)
    assert result.returncode != 0
    assert "sensor_windwiz_visual_must_be_mesh_or_box" in result.stderr


def test_frame_names_match_driver():
    root = expand(STANDALONE)
    names = links(root) - {'base_link'}
    assert names == {'camera_' + suffix for suffix in DRIVER_SUFFIXES}

    header = REPO / 'windwiz_camera' / 'include' / 'windwiz_camera' / 'calibration.hpp'
    if header.is_file():
        text = header.read_text()
        for suffix in DRIVER_SUFFIXES:
            assert f'prefix + "{suffix}"' in text


def test_name_and_prefix_follow_driver_naming():
    root = expand(STANDALONE, name='front', prefix='robot/')
    names = links(root) - {'base_link'}
    assert names == {'robot/front_' + suffix for suffix in DRIVER_SUFFIXES}


def test_mount_pose_is_applied(tmp_path):
    root = expand_macro(tmp_path, [
        '<xacro:sensor_windwiz parent="mount_link" name="camera" '
        'origin_xyz="0.1 0.2 0.3" origin_rpy="0 0 1.5707963267948966"/>',
    ])
    joint = joints(root)['camera_joint']
    assert joint.find('parent').get('link') == 'mount_link'
    assert joint.find('child').get('link') == 'camera_link'
    assert floats(joint.find('origin').get('xyz')) == pytest.approx([0.1, 0.2, 0.3])
    assert floats(joint.find('origin').get('rpy')) == pytest.approx([0, 0, math.pi / 2])


def test_two_cameras_have_distinct_names(tmp_path):
    root = expand_macro(tmp_path, [
        '<xacro:sensor_windwiz parent="base_link" name="camera1"/>',
        '<xacro:sensor_windwiz parent="mount_link" name="camera2"/>',
    ])
    link_names = [link.get('name') for link in root.findall('link')]
    joint_names = [joint.get('name') for joint in root.findall('joint')]
    assert len(link_names) == len(set(link_names))
    assert len(joint_names) == len(set(joint_names))
    assert {'camera1_' + suffix for suffix in DRIVER_SUFFIXES} <= set(link_names)
    assert {'camera2_' + suffix for suffix in DRIVER_SUFFIXES} <= set(link_names)


def test_nominal_sensor_frames_follow_driver_layout():
    root = expand(STANDALONE)
    by_child = {joint.find('child').get('link'): joint for joint in root.findall('joint')}

    right = by_child['camera_right_frame']
    assert right.find('parent').get('link') == 'camera_link'
    assert floats(right.find('origin').get('xyz')) == pytest.approx([0, -0.080, 0])

    color = by_child['camera_color_frame']
    assert floats(color.find('origin').get('xyz')) == pytest.approx([0, -0.040, 0])

    for optical in ('camera_left_optical_frame', 'camera_right_optical_frame', 'camera_color_optical_frame'):
        rotation = rpy_matrix(*floats(by_child[optical].find('origin').get('rpy')))
        expected = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
        for row, expected_row in zip(rotation, expected):
            assert row == pytest.approx(expected_row, abs=1e-9)

    assert by_child['camera_depth_optical_frame'].find('parent').get('link') == 'camera_left_optical_frame'


def test_nominal_extrinsics_can_be_disabled_to_avoid_driver_conflict():
    root = expand(STANDALONE, use_nominal_extrinsics='false')
    assert links(root) == {'base_link', 'camera_link'}
    assert 'camera_imu_optical_frame' not in links(root)
    link = next(item for item in root.findall('link') if item.get('name') == 'camera_link')
    assert link.find('visual/geometry/mesh') is not None


def test_launch_and_rviz_files_are_installed():
    for relative in (
        'launch/view_model.launch.py',
        'launch/default.launch.py',
        'rviz/urdf.rviz',
        'rviz/urdf_joint_default.rviz',
        'rviz/rgbd.rviz',
    ):
        assert (SHARE / relative).is_file(), relative


def test_no_infrared_naming():
    paths = list((SHARE / 'urdf').glob('*')) + list((SHARE / 'launch').glob('*')) + list((SHARE / 'rviz').glob('*'))
    for path in (item for item in paths if item.is_file()):
        text = path.read_text().lower()
        assert 'infra' not in text, path
        assert 'infrared' not in text, path


def test_tree_is_connected():
    root = expand(STANDALONE)
    children = {joint.find('child').get('link') for joint in root.findall('joint')}
    assert links(root) - children == {'base_link'}
    assert os.path.isfile(SHARE / 'meshes' / 'vikit_triple_lens.stl')
