"""Planar IK of the user's 4-DOF arm, validated against FK parsed from the real URDF."""
import math
import os
import shutil
import subprocess
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'manipulation'))
from manipulation.kinematics import PlanarArm  # noqa: E402

pytestmark = pytest.mark.skipif(shutil.which('xacro') is None, reason='source ROS 2 first')


@pytest.fixture(scope='module')
def arm():
    xml = subprocess.run(['xacro', os.path.join(ROOT, 'src', 'robot_description', 'urdf',
                                                'industrial_mobile_manipulator.urdf.xacro'),
                          'controllers_config:=x'], capture_output=True, text=True, check=True).stdout
    return PlanarArm(xml)


def test_geometry_read_from_urdf(arm):
    assert arm.base == pytest.approx([0.10, 0.0, 0.362])
    assert (arm.L1, arm.L2, arm.L3) == pytest.approx((0.085, 0.34, 0.27))
    assert (arm.o2, arm.o3, arm.o4) == pytest.approx((-0.35, 1.65, 0.60))


def test_ik_roundtrip_random(arm):
    rng = np.random.default_rng(1)
    for _ in range(100):
        q = [rng.uniform(lo + 0.03, hi - 0.03) for lo, hi in arm.limits]
        p, pitch = arm.tcp(q)
        sols = arm.ik(p[0], p[2], pitch, q_ref=q)
        assert sols
        p2, pitch2 = arm.tcp(sols[0])
        assert p2[[0, 2]] == pytest.approx(p[[0, 2]], abs=2e-3) and pitch2 == pytest.approx(pitch, abs=2e-3)


def test_solutions_respect_limits(arm):
    for q in arm.ik(0.85, 0.55, math.pi / 2):
        assert all(lo < v < hi for v, (lo, hi) in zip(q, arm.limits))


def test_grasp_workspace_for_the_standoff(arm):
    # standoff 0.85 m: grasp at the object, pre-grasp 0.08 m back, lift +0.10, carry, place
    for x, z in [(0.85, 0.55), (0.77, 0.55), (0.85, 0.65), (0.45, 0.66), (0.85, 0.56), (0.92, 0.55)]:
        assert arm.ik(x, z, math.pi / 2), (x, z)


def test_unreachable_is_empty(arm):
    assert arm.ik(1.5, 0.5, math.pi / 2) == []


def test_straight_line_is_continuous(arm):
    q0 = arm.ik(0.77, 0.55, math.pi / 2)[0]
    path = arm.line((0.77, 0.55), (0.85, 0.55), math.pi / 2, q0)
    assert path and max(np.abs(np.diff(np.array(path), axis=0)).max(axis=0)) < 0.25
    p, _ = arm.tcp(path[-1])
    assert p[0] == pytest.approx(0.85, abs=2e-3)
