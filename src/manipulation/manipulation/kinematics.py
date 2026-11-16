"""Kinematics for the 4-DOF planar arm (pure, no ROS).

All four arm joints rotate about the link y axis, so the arm moves in the x-z plane of
`arm_base_link` (which sits at y = 0 of the robot). The tool can therefore only set (x, z, pitch).
- `UrdfChain`: generic forward kinematics parsed from the URDF (used to validate the IK and for
  link positions); nothing is hand-copied from the URDF.
- `PlanarArm`: closed-form IK. The chain is shoulder->upper (L1), upper->forearm (L2),
  forearm->wrist (L3), wrist->TCP (L4) with fixed pitch offsets between joints. For a TCP target
  (x, z) and tool pitch, the wrist point follows; the 3-link (L1, L2, L3) problem is redundant by one
  DOF, so the shoulder angle is searched and the remaining two are solved analytically (both elbow
  branches). Every candidate is checked against the URDF limits and verified with `UrdfChain` FK.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

ARM_JOINTS = ['arm_shoulder_joint', 'arm_upper_joint', 'arm_forearm_joint', 'arm_wrist_joint']


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_rot(axis, q):
    a = np.asarray(axis, float)
    a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


class UrdfChain:
    def __init__(self, urdf_xml):
        root = ET.fromstring(urdf_xml)
        self.joints = {}          # child link -> joint info
        self.limits = {}
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz = [float(v) for v in ((o.get('xyz') if o is not None else None) or '0 0 0').split()]
            rpy = [float(v) for v in ((o.get('rpy') if o is not None else None) or '0 0 0').split()]
            ax = j.find('axis')
            axis = [float(v) for v in ax.get('xyz').split()] if ax is not None else [1, 0, 0]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
            self.joints[j.find('child').get('link')] = {
                'name': j.get('name'), 'type': j.get('type'), 'parent': j.find('parent').get('link'),
                'T': T, 'axis': axis}
            lim = j.find('limit')
            if lim is not None and j.get('type') in ('revolute', 'prismatic'):
                self.limits[j.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))

    def fk(self, link, q, base='base_footprint'):
        """4x4 pose of `link` in `base` for joint positions dict q (missing joints = 0)."""
        chain = []
        while link != base:
            j = self.joints[link]
            chain.append(j)
            link = j['parent']
        T = np.eye(4)
        for j in reversed(chain):
            T = T @ j['T']
            if j['type'] in ('revolute', 'continuous'):
                R = np.eye(4)
                R[:3, :3] = _axis_rot(j['axis'], q.get(j['name'], 0.0))
                T = T @ R
            elif j['type'] == 'prismatic':
                P = np.eye(4)
                P[:3, 3] = np.asarray(j['axis']) * q.get(j['name'], 0.0)
                T = T @ P
        return T


class PlanarArm:
    """Closed-form IK in base_footprint coordinates for the TCP (centre between the finger pads)."""

    def __init__(self, urdf_xml, tcp_offset=0.126, limit_margin=0.02):
        self.chain = UrdfChain(urdf_xml)
        self.tcp_offset = tcp_offset          # along gripper_base_link z to the grasp point
        self.margin = limit_margin
        self.limits = [self.chain.limits[j] for j in ARM_JOINTS]
        J = {self.chain.joints[k]['name']: self.chain.joints[k] for k in self.chain.joints}
        pitch = lambda name: math.atan2(J[name]['T'][0, 2], J[name]['T'][2, 2])
        # geometry along the chain (all offsets are along local z with a pitch rotation)
        self.base = self.chain.fk('arm_base_link', {})[:3, 3]
        self.h0 = J['arm_shoulder_joint']['T'][2, 3]
        self.L1 = J['arm_upper_joint']['T'][2, 3]
        self.L2 = J['arm_forearm_joint']['T'][2, 3]
        self.L3 = J['arm_wrist_joint']['T'][2, 3]
        self.L4 = J['gripper_mount_joint']['T'][2, 3] + tcp_offset
        self.o2, self.o3, self.o4 = (pitch('arm_upper_joint'), pitch('arm_forearm_joint'),
                                     pitch('arm_wrist_joint'))

    def tcp(self, q):
        """TCP position (x, y, z) in base_footprint and tool pitch (angle of the tool z axis from
        vertical towards +x) for joint list q."""
        T = self.chain.fk('gripper_base_link', dict(zip(ARM_JOINTS, q)))
        p = T[:3, 3] + T[:3, 2] * self.tcp_offset
        return p, math.atan2(T[0, 2], T[2, 2])

    def within_limits(self, q):
        return all(lo + self.margin <= v <= hi - self.margin for v, (lo, hi) in zip(q, self.limits))

    def ik(self, x, z, pitch=math.pi / 2, q_ref=None, n_shoulder=241):
        """All valid solutions (list of 4-joint lists) for TCP at (x, z) in base_footprint (y is
        fixed at the arm plane), sorted by distance to q_ref (or by smallest joint motion)."""
        # wrist point = TCP minus the last segment along the tool direction
        wx = x - self.L4 * math.sin(pitch) - self.base[0]
        wz = z - self.L4 * math.cos(pitch) - (self.base[2] + self.h0)
        sols = []
        lo1, hi1 = self.limits[0]
        for q1 in np.linspace(lo1 + self.margin, hi1 - self.margin, n_shoulder):
            # upper joint position after L1 (rotation q1 about y: z-axis -> (sin, cos))
            ux, uz = self.L1 * math.sin(q1), self.L1 * math.cos(q1)
            dx, dz = wx - ux, wz - uz
            d2 = dx * dx + dz * dz
            c = (d2 - self.L2 ** 2 - self.L3 ** 2) / (2 * self.L2 * self.L3)
            if abs(c) > 1.0:
                continue
            for s in (1.0, -1.0):
                beta = s * math.acos(c)                      # relative angle forearm vs upper arm
                # absolute pitch of the upper arm phi2 so that L2 + L3 reach (dx, dz)
                phi2 = math.atan2(dx, dz) - math.atan2(self.L3 * math.sin(beta),
                                                      self.L2 + self.L3 * math.cos(beta))
                phi3 = phi2 + beta
                q2 = phi2 - q1 - self.o2
                q3 = phi3 - phi2 - self.o3
                q4 = pitch - phi3 - self.o4
                q = [q1, q2, q3, q4]
                q = [math.atan2(math.sin(v), math.cos(v)) for v in q]
                if self.within_limits(q):
                    sols.append(q)
        ref = np.zeros(4) if q_ref is None else np.asarray(q_ref)
        sols.sort(key=lambda q: float(np.abs(np.asarray(q) - ref).sum()))
        # verify with the URDF FK (guards against any convention error)
        good = []
        for q in sols:
            p, ph = self.tcp(q)
            if math.hypot(p[0] - x, p[2] - z) < 2e-3 and abs(math.atan2(
                    math.sin(ph - pitch), math.cos(ph - pitch))) < 2e-3:
                good.append(q)
        return good

    def line(self, start_xz, end_xz, pitch, q_start, step=0.01):
        """IK waypoints along a straight TCP line, continuous with q_start; None if any point fails
        or the joint path jumps (> 0.25 rad between waypoints)."""
        (x0, z0), (x1, z1) = start_xz, end_xz
        n = max(2, int(math.hypot(x1 - x0, z1 - z0) / step) + 1)
        path, q = [], list(q_start)
        for t in np.linspace(0.0, 1.0, n):
            sols = self.ik(x0 + t * (x1 - x0), z0 + t * (z1 - z0), pitch, q_ref=q, n_shoulder=121)
            if not sols or np.abs(np.asarray(sols[0]) - q).max() > 0.25:
                return None
            q = sols[0]
            path.append(q)
        return path
