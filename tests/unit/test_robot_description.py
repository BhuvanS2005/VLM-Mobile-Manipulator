"""Static checks of the robot description (xacro -> URDF) and its ros2_control config."""
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
XACRO = os.path.join(ROOT, 'src', 'robot_description', 'urdf',
                     'industrial_mobile_manipulator.urdf.xacro')
CONTROLLERS = os.path.join(ROOT, 'config', 'controllers', 'ros2_controllers.yaml')

pytestmark = pytest.mark.skipif(shutil.which('xacro') is None, reason='source ROS 2 first')


@pytest.fixture(scope='module')
def urdf():
    out = subprocess.run(['xacro', XACRO, f'controllers_config:={CONTROLLERS}'],
                         capture_output=True, text=True, check=True).stdout
    return ET.fromstring(out)


def test_single_tree_rooted_at_base_footprint(urdf):
    links = {link.get('name') for link in urdf.findall('link')}
    children = {j.find('child').get('link') for j in urdf.findall('joint')}
    assert links - children == {'base_footprint'}


def test_moving_links_have_inertia_and_collision(urdf):
    moving = {j.find('child').get('link') for j in urdf.findall('joint') if j.get('type') != 'fixed'}
    for link in urdf.findall('link'):
        if link.get('name') in moving:
            assert link.find('inertial') is not None, link.get('name')
            assert link.find('collision') is not None, link.get('name')
            assert float(link.find('inertial/mass').get('value')) > 0


def test_actuated_joints_have_limits(urdf):
    for j in urdf.findall('joint'):
        if j.get('type') in ('revolute', 'prismatic'):
            lim = j.find('limit')
            assert float(lim.get('lower')) < float(lim.get('upper')), j.get('name')
            assert float(lim.get('effort')) > 0 and float(lim.get('velocity')) > 0


def test_design_preserved(urdf):
    """Key mechanical numbers from the user's original model (docs/architecture/urdf_changes.md)."""
    joints = {j.get('name'): j for j in urdf.findall('joint')}
    def xyz(name):
        return [float(v) for v in joints[name].find('origin').get('xyz').split()]
    assert float(joints['arm_shoulder_joint'].find('limit').get('upper')) == 1.2
    assert xyz('arm_base_mount_joint') == pytest.approx([0.10, 0, 0.192])
    assert xyz('front_left_wheel_joint') == pytest.approx([0.29, 0.33, 0])
    assert len([j for j in joints.values() if j.get('type') != 'fixed']) == 10


def test_ros2_control_joints_match_controllers(urdf):
    rc = urdf.find('ros2_control')
    commanded = {j.get('name') for j in rc.findall('joint') if j.find('command_interface') is not None}
    with open(CONTROLLERS) as fh:
        cfg = yaml.safe_load(fh)
    configured = set(cfg['arm_controller']['ros__parameters']['joints'] +
                     cfg['gripper_controller']['ros__parameters']['joints'])
    assert commanded == configured


def test_controller_config_path_is_not_hardcoded(urdf):
    params = urdf.find(".//plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']/parameters")
    assert params.text == CONTROLLERS


def test_camera_optical_frames(urdf):
    names = {link.get('name') for link in urdf.findall('link')}
    for cam in ('ptz_camera', 'depth_camera', 'wrist_camera'):
        assert f'{cam}_optical_frame' in names
