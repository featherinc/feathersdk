"""
teleop_ik_planner.py
--------------------
Arm-only IK planner for continuous teleoperation, built on Pinocchio.

Key properties vs the existing EasyIKPlanner / Kinematic_dynamic_planner:
  - Uses a 7-DOF arm-only Jacobian (v_mask) so non-arm joints never drift.
  - Separate 1 mm position and 0.57° rotation convergence checks.
  - No Ruckig dependency — trajectory generation stays in the caller.
  - Optional per-call collision check with the filtered 87-pair set.

Quickstart
----------
    from feathersdk.robot.controls.teleop_ik_planner import TeleopIKPlanner
    import numpy as np

    planner = TeleopIKPlanner.from_urdf("/path/to/robot.urdf")

    # current_q: full joint config as a (nq,) numpy array
    result = planner.solve(
        left_pose  = np.array([0.54, +0.21, 1.04, 0, 0, 0, 1]),
        right_pose = np.array([0.53, -0.21, 1.04, 0, 0, 0, 1]),
        current_q  = current_q,
    )
    # result["left"]  → {"SpL": ..., "SrL": ..., ..., "WrL": ...}
    # result["right"] → {"SpR": ..., "SrR": ..., ..., "WrR": ...}
    # result["colliding"] → bool (always False if check_collision=False)
"""

from __future__ import annotations

import copy
import pinocchio as pin
import numpy as np
from typing import Optional

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

LEFT_ARM_JOINTS  = ["SpL", "SrL", "SwL", "EpL", "WwL", "WpL", "WrL"]
RIGHT_ARM_JOINTS = ["SpR", "SrR", "SwR", "EpR", "WwR", "WpR", "WrR"]

# Torso geometry that can collide with distal arm links
_LEFT_TORSO_CHECK  = {"EpL", "WwL", "WpL", "WrL"}
_RIGHT_TORSO_CHECK = {"EpR", "WwR", "WpR", "WrR"}
_TORSO_NAMES       = {"torso_link_1_0"}
_BASE_PREFIXES     = ("base_link", "drive_bracket", "drive_wheel")
_NECK_PREFIXES     = ("neck_",)

# IK solver parameters (tuned for 30 Hz teleoperation)
_IK_POS_EPS = 1e-3   # 1 mm
_IK_ROT_EPS = 1e-2   # ~0.57°
_IK_ITMAX   = 50
_IK_DT      = 0.5
_IK_DAMP    = 1e-6   # regularisation; 1e-12 too weak near singularities


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

def _quat_to_rot(q: np.ndarray) -> np.ndarray:
    """[x, y, z, w] → 3×3 rotation matrix."""
    x, y, z, w = q
    return np.array([
        [1 - 2*y**2 - 2*z**2,  2*x*y - 2*w*z,       2*x*z + 2*w*y      ],
        [2*x*y + 2*w*z,        1 - 2*x**2 - 2*z**2,  2*y*z - 2*w*x      ],
        [2*x*z - 2*w*y,        2*y*z + 2*w*x,        1 - 2*x**2 - 2*y**2],
    ])


def _build_arm_meta(model: pin.Model) -> dict:
    """Pre-compute per-arm lookup tables used inside the IK loop."""
    meta = {}
    for side, joints, tip in [
        ("left",  LEFT_ARM_JOINTS,  "WrL"),
        ("right", RIGHT_ARM_JOINTS, "WrR"),
    ]:
        tip_id = model.getJointId(tip)
        idx_q  = {name: model.joints[model.getJointId(name)].idx_q for name in joints}
        v_mask = np.zeros(model.nv, dtype=bool)
        for name in joints:
            v_mask[model.joints[model.getJointId(name)].idx_v] = True
        meta[side] = {"tip_id": tip_id, "joints": joints, "idx_q": idx_q, "v_mask": v_mask}
    return meta


def _build_filtered_collision_pairs(model: pin.Model, geom_model: pin.GeometryModel, skip_joints: int = 1):
    """
    Replace all collision pairs with only physically meaningful ones.

    Removes:
      - base / drive-wheels vs anything (robot base can't reach arm workspace)
      - neck vs arms

    Keeps:
      - torso vs distal arm links (EpL/R onward)
      - left arm vs right arm (all 49 cross pairs)
      - intra-arm self-collision, skipping links within `skip_joints` of each other
    """
    def _ancestors(jid):
        path = []
        while jid > 0:
            path.append(jid)
            jid = model.parents[jid]
        path.append(0)
        return path

    def _joint_dist(a, b):
        ap, bp = _ancestors(a), _ancestors(b)
        bs = set(bp)
        lca = next(j for j in ap if j in bs)
        return ap.index(lca) + bp.index(lca)

    # Group geometry indices
    groups: dict[str, list[int]] = {"base": [], "neck": [], "torso": [], "left": [], "right": [], "other": []}
    for i, g in enumerate(geom_model.geometryObjects):
        pj = model.names[g.parentJoint]
        if any(g.name.startswith(p) for p in _BASE_PREFIXES):
            groups["base"].append(i)
        elif any(g.name.startswith(p) for p in _NECK_PREFIXES):
            groups["neck"].append(i)
        elif g.name in _TORSO_NAMES:
            groups["torso"].append(i)
        elif pj in LEFT_ARM_JOINTS:
            groups["left"].append(i)
        elif pj in RIGHT_ARM_JOINTS:
            groups["right"].append(i)
        else:
            groups["other"].append(i)

    # Clear existing pairs
    while geom_model.collisionPairs:
        geom_model.removeCollisionPair(geom_model.collisionPairs[0])

    def _add(i, j):
        if i > j:
            i, j = j, i
        p = pin.CollisionPair(i, j)
        if not geom_model.existCollisionPair(p):
            geom_model.addCollisionPair(p)

    torso_check = _LEFT_TORSO_CHECK | _RIGHT_TORSO_CHECK
    for ti in groups["torso"]:
        for arm in ("left", "right"):
            for ai in groups[arm]:
                if model.names[geom_model.geometryObjects[ai].parentJoint] in torso_check:
                    _add(ti, ai)

    for li in groups["left"]:
        for ri in groups["right"]:
            _add(li, ri)

    for arm in ("left", "right"):
        idxs = groups[arm]
        for ii in range(len(idxs)):
            for jj in range(ii + 1, len(idxs)):
                gi, gj = idxs[ii], idxs[jj]
                ja = geom_model.geometryObjects[gi].parentJoint
                jb = geom_model.geometryObjects[gj].parentJoint
                if _joint_dist(ja, jb) > skip_joints:
                    _add(gi, gj)


# ---------------------------------------------------------------------------
# Main class
# ---------------------------------------------------------------------------

class TeleopIKPlanner:
    """
    Arm-only IK planner for continuous teleoperation.

    Construct via ``TeleopIKPlanner.from_urdf(path)`` or pass a pre-built
    ``pin.Model`` directly to ``TeleopIKPlanner(model)``.
    """

    def __init__(
        self,
        model: pin.Model,
        geom_model: Optional[pin.GeometryModel] = None,
        enable_collision: bool = False,
    ):
        """
        Parameters
        ----------
        model            : Pinocchio kinematic model.
        geom_model       : Collision geometry model (required if enable_collision=True).
        enable_collision : If True, ``solve()`` will also run a collision check and
                           return ``colliding=True`` when any pair is in contact.
        """
        self.model           = model
        self._data           = model.createData()
        self._arm_meta       = _build_arm_meta(model)
        self._enable_col     = enable_collision
        self._geom_model     = None
        self._geom_data      = None

        if enable_collision:
            if geom_model is None:
                raise ValueError("geom_model must be provided when enable_collision=True")
            self._geom_model = copy.deepcopy(geom_model)
            _build_filtered_collision_pairs(model, self._geom_model)
            self._geom_data  = pin.GeometryData(self._geom_model)

    # ------------------------------------------------------------------
    # Constructors
    # ------------------------------------------------------------------

    @classmethod
    def from_urdf(
        cls,
        urdf_path: str,
        enable_collision: bool = False,
        package_dirs: Optional[list] = None,
    ) -> "TeleopIKPlanner":
        """
        Build a planner directly from a URDF file.

        Parameters
        ----------
        urdf_path        : Absolute path to the URDF.
        enable_collision : Load collision geometry and enable per-call checking.
        package_dirs     : Directories to search for mesh package:// paths.
                           If None, the parent directory of the URDF is used.
        """
        from pathlib import Path
        model = pin.buildModelFromUrdf(urdf_path)
        geom_model = None
        if enable_collision:
            if package_dirs is None:
                # URDF is at <root>/simple_URDF_description/meshes/robot.urdf;
                # package:// paths resolve relative to <root>.
                package_dirs = [str(Path(urdf_path).parent.parent.parent)]
            geom_model = pin.buildGeomFromUrdf(
                model, urdf_path, pin.GeometryType.COLLISION, None, package_dirs
            )
            geom_model.addAllCollisionPairs()
        return cls(model, geom_model=geom_model, enable_collision=enable_collision)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def solve(
        self,
        left_pose:  Optional[np.ndarray],
        right_pose: Optional[np.ndarray],
        current_q:  np.ndarray,
        check_collision: Optional[bool] = None,
    ) -> dict:
        """
        Solve IK for one or both arms simultaneously.

        Parameters
        ----------
        left_pose  : [x, y, z, qx, qy, qz, qw] for the left end-effector,
                     or None to leave the left arm unchanged.
        right_pose : [x, y, z, qx, qy, qz, qw] for the right end-effector,
                     or None to leave the right arm unchanged.
        current_q  : Full robot joint config (nq,) — warm start for IK.
        check_collision : Override instance-level enable_collision for this call.
                          Defaults to the value set at construction time.

        Returns
        -------
        dict with keys:
          "left"      : {joint_name: angle} for the 7 left-arm joints (or {} if skipped)
          "right"     : {joint_name: angle} for the 7 right-arm joints (or {} if skipped)
          "colliding" : bool — True if any collision pair is active after IK
        """
        q = current_q.copy()

        left_result  = {}
        right_result = {}

        if left_pose is not None:
            left_result = self._solve_arm_inplace(np.asarray(left_pose, dtype=float), q, side="left")
            for name, val in left_result.items():
                q[self._arm_meta["left"]["idx_q"][name]] = val

        if right_pose is not None:
            right_result = self._solve_arm_inplace(np.asarray(right_pose, dtype=float), q, side="right")
            for name, val in right_result.items():
                q[self._arm_meta["right"]["idx_q"][name]] = val

        do_col = self._enable_col if check_collision is None else check_collision
        colliding = False
        if do_col and self._geom_model is not None:
            colliding = bool(pin.computeCollisions(
                self.model, self._data, self._geom_model, self._geom_data, q, True
            ))

        return {"left": left_result, "right": right_result, "colliding": colliding}

    def solve_arm(
        self,
        pose:      np.ndarray,
        current_q: np.ndarray,
        is_right:  bool = True,
    ) -> dict:
        """
        Solve IK for a single arm.

        Parameters
        ----------
        pose      : [x, y, z, qx, qy, qz, qw]
        current_q : Full robot joint config (nq,) — warm start.
        is_right  : True → right arm (WrR), False → left arm (WrL).

        Returns
        -------
        {joint_name: angle} for the 7 arm joints.
        """
        side = "right" if is_right else "left"
        return self._solve_arm_inplace(np.asarray(pose, dtype=float), current_q.copy(), side)

    def collision_pair_count(self) -> int:
        """Number of active collision pairs (0 if collision not enabled)."""
        if self._geom_model is None:
            return 0
        return len(self._geom_model.collisionPairs)

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _solve_arm_inplace(self, pose: np.ndarray, q: np.ndarray, side: str) -> dict:
        meta   = self._arm_meta[side]
        tip_id = meta["tip_id"]
        v_mask = meta["v_mask"]

        oMdes = pin.SE3(_quat_to_rot(pose[3:]), pose[:3])

        for _ in range(_IK_ITMAX):
            pin.forwardKinematics(self.model, self._data, q)
            err = pin.log(oMdes.actInv(self._data.oMi[tip_id])).vector

            if np.linalg.norm(err[:3]) < _IK_POS_EPS and np.linalg.norm(err[3:]) < _IK_ROT_EPS:
                break

            J_full = pin.computeJointJacobian(self.model, self._data, q, tip_id)
            J_arm  = J_full[:, v_mask]
            v_arm  = -J_arm.T @ np.linalg.solve(J_arm @ J_arm.T + _IK_DAMP * np.eye(6), err)
            v           = np.zeros(self.model.nv)
            v[v_mask]   = v_arm
            q = pin.integrate(self.model, q, v * _IK_DT)
            q = np.clip(q, self.model.lowerPositionLimit, self.model.upperPositionLimit)

        return {name: float(q[idx]) for name, idx in meta["idx_q"].items()}