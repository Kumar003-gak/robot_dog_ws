"""IK checks. Run: python3 -m pytest test/test_cpg_ik.py with ROS and the
workspace install sourced (cpg_walk imports rclpy; robot.gazebo is
$(find)-included). Values mirror config/robot_geometry.yaml."""
import itertools
import math
import os
import sys

import numpy as np
import xacro
from urdf_parser_py.urdf import URDF

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(PKG, 'scripts'))
from cpg_walk import LEGS, SpotMicroIK  # noqa: E402

IK = SpotMicroIK(0.052, 0.120, 0.115)
HOME = {'front': (-0.8418, 1.5128), 'rear': (-0.8418, 1.5128)}
MAX_VX, STRIDE_GAIN, LIFT = 0.15, 0.6, 0.045


def test_gait_envelope_round_trips():
    for leg in LEGS:
        nx, ny, nz = IK.fk([0.0, *HOME[leg.split('_')[0]]], leg)
        for i in range(64):
            th = 2 * math.pi * i / 64
            p = (nx + MAX_VX * STRIDE_GAIN / 2 * math.cos(th), ny, nz + LIFT * max(0.0, math.sin(th)))
            q = IK.solve(*p, leg)
            assert q is not None, (leg, th)
            assert math.dist(IK.fk(q, leg), p) < 1e-6, (leg, th)


def test_out_of_reach_returns_none():
    assert IK.solve(0.0, 0.052, -0.30, 'front_left') is None   # beyond l_upper + l_lower
    assert IK.solve(0.0, 0.03, -0.03, 'front_left') is None    # inside the shoulder offset


def _urdf_joints():
    # Read the SOURCE urdf/ (not the installed copy $(find) points to), so the
    # test can't pass against a stale build.
    with open(os.path.join(PKG, 'urdf', 'robot.xacro')) as f:
        text = f.read().replace('$(find robot_description)/urdf', os.path.join(PKG, 'urdf'))
    doc = xacro.parse(text)
    xacro.process_doc(doc)
    return {j.name: j for j in URDF.from_xml_string(doc.toxml()).joints}


def _rot(axis, q):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]], float)
    return np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k


def _urdf_toe(joints, leg, q):
    """Toe position from the URDF chain, in the IK's leg frame: origin at the
    shoulder joint, body_link axes, y mirrored for left legs."""
    r, p = _rot(joints[f'{leg}_shoulder'].axis, q[0]), np.zeros(3)
    for name, qi in ((f'{leg}_leg', q[1]), (f'{leg}_foot', q[2])):
        p, r = p + r @ joints[name].origin.xyz, r @ _rot(joints[name].axis, qi)
    p = p + r @ joints[f'{leg}_toe'].origin.xyz
    return p * [1, -1, 1] if 'left' in leg else p


def test_ik_matches_urdf():
    """The IK/FK must describe the same legs the sim simulates."""
    joints = _urdf_joints()
    grid = itertools.product(np.linspace(-0.5, 0.5, 5), np.linspace(-1.2, 0.4, 5), np.linspace(0.3, 2.2, 5))
    for q, leg in itertools.product(list(grid), LEGS):
        p = _urdf_toe(joints, leg, q)
        assert np.linalg.norm(p - IK.fk(q, leg)) < 1e-4, (leg, q, 'FK != URDF')
        if p[2] < -0.05:  # IK only covers feet below the shoulder (it uses |z|)
            assert np.allclose(IK.solve(*p, leg), q, atol=1e-4), (leg, q, 'IK != URDF')
