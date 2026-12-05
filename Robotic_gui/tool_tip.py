"""Helpers for the tool_tip frame and axis drawing in PyBullet."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from typing import Optional

TOOL_TIP_NAMES = ("tool_tip", "tooltip", "tcp", "tool")
AXIS_LENGTH_M = 0.08


def _parse_xyz(elem) -> tuple[float, float, float]:
    if elem is None:
        return (0.0, 0.0, 0.0)
    raw = (elem.get("xyz") or "0 0 0").split()
    return tuple(float(v) for v in raw)  # type: ignore[return-value]


def _parse_rpy(elem) -> tuple[float, float, float]:
    if elem is None:
        return (0.0, 0.0, 0.0)
    raw = (elem.get("rpy") or "0 0 0").split()
    return tuple(float(v) for v in raw)  # type: ignore[return-value]


def _rpy_to_matrix(rpy: tuple[float, float, float]):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    # ZYX intrinsic = R = Rz(y)*Ry(p)*Rx(r)  (URDF convention)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _matmul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _matvec(m, v):
    return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))


def _compose(pos_a, rot_a, pos_b, rot_b):
    """T = Ta * Tb (apply b then a)."""
    rot = _matmul(rot_a, rot_b)
    pos = tuple(pos_a[i] + _matvec(rot_a, pos_b)[i] for i in range(3))
    return pos, rot


def find_tool_tip_link(urdf_path: str) -> Optional[str]:
    root = ET.parse(urdf_path).getroot()
    names = {link.get("name") for link in root.findall("link")}
    for candidate in TOOL_TIP_NAMES:
        if candidate in names:
            return candidate
    # Soft match: any link containing tip/tcp
    for name in names:
        if name and ("tip" in name.lower() or name.lower() == "tcp"):
            return name
    return None


def tip_offset_from_anchor(
    urdf_path: str,
    tip_link: str,
    anchor_link: str,
) -> Optional[tuple[tuple[float, float, float], tuple]]:
    """Constant tip pose in the anchor link frame (after MERGE_FIXED_LINKS).

    Walks parentward from tip_link collecting joint origins until anchor_link.
    Returns (xyz, rotation_matrix 3x3) of tip in anchor coordinates, or None.
    """
    root = ET.parse(urdf_path).getroot()
    child_to_joint: dict[str, ET.Element] = {}
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link"):
            child_to_joint[child.get("link")] = joint

    # Collect transforms tip <- ... <- anchor as list of (xyz,rpy) from parent->child
    chain_parent_to_child: list[tuple[tuple[float, float, float],
                                      tuple[float, float, float]]] = []
    cur = tip_link
    guard = 0
    while cur != anchor_link and guard < 200:
        guard += 1
        joint = child_to_joint.get(cur)
        if joint is None:
            return None
        origin = joint.find("origin")
        chain_parent_to_child.append((_parse_xyz(origin), _parse_rpy(origin)))
        parent = joint.find("parent")
        if parent is None or not parent.get("link"):
            return None
        cur = parent.get("link")

    if cur != anchor_link:
        return None

    # chain was tip's parents first... last entry is closest to tip.
    # T_anchor_to_tip = T0 * T1 * ... * Tn
    chain_parent_to_child.reverse()
    pos = (0.0, 0.0, 0.0)
    rot = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    for xyz, rpy in chain_parent_to_child:
        pos, rot = _compose(pos, rot, xyz, _rpy_to_matrix(rpy))
    return pos, rot


def resolve_tip_anchor(urdf_path: str, tip_link: str,
                       preferred_anchors: tuple[str, ...]
                       ) -> Optional[tuple[str, tuple, tuple]]:
    """Find which preferred anchor the tip is under; return offset."""
    for anchor in preferred_anchors:
        offset = tip_offset_from_anchor(urdf_path, tip_link, anchor)
        if offset is not None:
            return anchor, offset[0], offset[1]
    return None


def world_pose_from_anchor(anchor_pos, anchor_orn_xyzw, local_pos, local_rot):
    """Compose PyBullet link pose with local tip offset -> (pos, orn_xyzw)."""
    # PyBullet quaternion is x,y,z,w
    import pybullet as p

    am = p.getMatrixFromQuaternion(anchor_orn_xyzw)
    a_rot = (
        (am[0], am[1], am[2]),
        (am[3], am[4], am[5]),
        (am[6], am[7], am[8]),
    )
    tip_pos = tuple(anchor_pos[i] + _matvec(a_rot, local_pos)[i] for i in range(3))
    tip_rot = _matmul(a_rot, local_rot)
    # Convert rot matrix to quaternion
    # row-major flat for getQuaternionFrom?
    flat = [
        tip_rot[0][0], tip_rot[0][1], tip_rot[0][2],
        tip_rot[1][0], tip_rot[1][1], tip_rot[1][2],
        tip_rot[2][0], tip_rot[2][1], tip_rot[2][2],
    ]
    # pybullet has getQuaternionFromEuler but not from matrix directly in all versions.
    # Build quat from matrix.
    tip_orn = _matrix_to_quaternion(tip_rot)
    return tip_pos, tip_orn


def _matrix_to_quaternion(m):
    """Rotation matrix (row vectors) -> (x,y,z,w)."""
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2][1] - m[1][2]) / s
        y = (m[0][2] - m[2][0]) / s
        z = (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        w = (m[2][1] - m[1][2]) / s
        x = 0.25 * s
        y = (m[0][1] + m[1][0]) / s
        z = (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        w = (m[0][2] - m[2][0]) / s
        x = (m[0][1] + m[1][0]) / s
        y = 0.25 * s
        z = (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        w = (m[1][0] - m[0][1]) / s
        x = (m[0][2] + m[2][0]) / s
        y = (m[1][2] + m[2][1]) / s
        z = 0.25 * s
    return (x, y, z, w)


class ToolAxesDrawer:
    """RGB axes at the tool tip that update every frame."""

    def __init__(self, length: float = AXIS_LENGTH_M):
        self.length = length
        self._ids = [None, None, None]  # X=red, Y=green, Z=blue
        self._label_id = None

    def draw(self, p, pos, orn_xyzw) -> None:
        rot = p.getMatrixFromQuaternion(orn_xyzw)
        axes = (
            ([rot[0], rot[3], rot[6]], [1, 0, 0]),  # X red
            ([rot[1], rot[4], rot[7]], [0, 1, 0]),  # Y green
            ([rot[2], rot[5], rot[8]], [0, 0, 1]),  # Z blue
        )
        for i, (axis, color) in enumerate(axes):
            end = [
                pos[0] + axis[0] * self.length,
                pos[1] + axis[1] * self.length,
                pos[2] + axis[2] * self.length,
            ]
            kwargs = {
                "lineFromXYZ": pos,
                "lineToXYZ": end,
                "lineColorRGB": color,
                "lineWidth": 3,
                "lifeTime": 0,
            }
            if self._ids[i] is None:
                self._ids[i] = p.addUserDebugLine(**kwargs)
            else:
                self._ids[i] = p.addUserDebugLine(
                    **kwargs, replaceItemUniqueId=self._ids[i])

        label_kwargs = {
            "text": "tool_tip",
            "textPosition": [
                pos[0], pos[1], pos[2] + self.length * 0.3,
            ],
            "textColorRGB": [1, 1, 0],
            "textSize": 1.2,
            "lifeTime": 0,
        }
        if self._label_id is None:
            self._label_id = p.addUserDebugText(**label_kwargs)
        else:
            self._label_id = p.addUserDebugText(
                **label_kwargs, replaceItemUniqueId=self._label_id)
