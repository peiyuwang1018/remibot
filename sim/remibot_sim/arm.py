"""The six-axis arm in MuJoCo as the tasks use it: model loading, joint table, collision checks.

    from remibot_sim.arm import SimArm
    arm = SimArm()                      # scene.xml with the drives' gravity feed-forward
    arm.set_joints(arm.data, q); arm.self_collision(q)

The generated model (remibot.xml) has plain PD position actuators, so a joint held against
gravity settles a little below its target (J3 about 0.02 rad at the prep pose). The drives on
the arm do not sag like that: their position loop has integral action. `gravity_feedforward`
stands in for it by routing MuJoCo's gravity compensation through the actuators (body gravcomp
with joint actgravcomp), so it still counts against each actuator's force limit.

Arm links have contype 2 and do not collide with each other in the physics (only with the table,
the mount and objects). `collisions(q)` checks all contacts, link-link included, on a separate copy
of the model where links do collide, and names them: "table", "mount", "self".
"""

from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from . import SCENE_XML

ARM_JOINTS = tuple(f"joint{i}" for i in range(1, 7))
GRIPPER_JOINT = "finger_left"
ARM_BODIES = ("base_link", "link1", "link2", "link3", "link4", "link5",
              "gripper_base", "finger_left", "finger_right")
TABLE_GEOM = "table"
MOUNT_GEOM = "mount"          # the 55 mm adapter under the base
TCP_SITE = "tcp"


def _compile(gravity_feedforward: bool, self_contacts: bool) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(SCENE_XML))
    if gravity_feedforward:
        for body in spec.bodies:
            if body.name in ARM_BODIES:
                body.gravcomp = 1.0
        for joint in spec.joints:
            if joint.name in ARM_JOINTS:
                joint.actgravcomp = True
    model = spec.compile()
    if self_contacts:
        # Arm collision geoms (contype 2) also accept contype 2, so links touch each other.
        for g in range(model.ngeom):
            if model.geom_contype[g] == 2:
                model.geom_conaffinity[g] |= 2
    return model


@dataclass
class SimArm:
    gravity_feedforward: bool = True
    model: mujoco.MjModel = field(init=False)
    data: mujoco.MjData = field(init=False)

    def __post_init__(self) -> None:
        self.model = _compile(self.gravity_feedforward, self_contacts=False)
        self.data = mujoco.MjData(self.model)
        self._checker = _compile(False, self_contacts=True)
        self._checker_data = mujoco.MjData(self._checker)
        m = self.model
        self.qpos_index = np.array([m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]
                                    for j in ARM_JOINTS])
        self.qvel_index = np.array([m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]
                                    for j in ARM_JOINTS])
        self.ctrl_index = np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{j}")
                                    for j in ARM_JOINTS])
        self.gripper_qpos = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]
                             for j in (GRIPPER_JOINT, "finger_right")]
        self.gripper_ctrl = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{GRIPPER_JOINT}")
        self.limits = np.array([m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]
                                for j in ARM_JOINTS])
        self.table_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, TABLE_GEOM)
        self.mount_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, MOUNT_GEOM)
        self.tcp_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, TCP_SITE)
        self.dt = m.opt.timestep

    # --- state ------------------------------------------------------------------

    def set_joints(self, q, gripper: float, qvel=None) -> None:
        """Put the arm at q (rad) at rest with the actuators holding it there, then forward."""
        d = self.data
        mujoco.mj_resetData(self.model, d)
        d.qpos[self.qpos_index] = q
        d.qpos[self.gripper_qpos] = gripper
        if qvel is not None:
            d.qvel[self.qvel_index] = qvel
        d.ctrl[self.ctrl_index] = q
        d.ctrl[self.gripper_ctrl] = gripper
        mujoco.mj_forward(self.model, d)

    def q(self) -> np.ndarray:
        return self.data.qpos[self.qpos_index].copy()

    def qdot(self) -> np.ndarray:
        return self.data.qvel[self.qvel_index].copy()

    def tcp(self) -> np.ndarray:
        return self.data.site_xpos[self.tcp_site].copy()

    # --- contacts ---------------------------------------------------------------

    def _name(self, geom1: int, geom2: int) -> str:
        if self.table_geom in (geom1, geom2):
            return "table"
        if self.mount_geom in (geom1, geom2):
            return "mount"
        return "self"

    def contacts(self) -> set:
        """Kinds of contact in the current physics state ("table", "mount")."""
        d = self.data
        return {self._name(d.contact[i].geom1, d.contact[i].geom2) for i in range(d.ncon)}

    def collisions(self, q, gripper: float = 0.0141) -> set:
        """Kinds of contact the arm would have at q, link-link ("self") included."""
        m, d = self._checker, self._checker_data
        d.qpos[:] = 0.0
        d.qpos[self.qpos_index] = q
        d.qpos[self.gripper_qpos] = gripper
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        return {self._name(d.contact[i].geom1, d.contact[i].geom2) for i in range(d.ncon)}

    def tcp_at(self, q, gripper: float = 0.0141) -> np.ndarray:
        m, d = self._checker, self._checker_data
        d.qpos[:] = 0.0
        d.qpos[self.qpos_index] = q
        d.qpos[self.gripper_qpos] = gripper
        mujoco.mj_kinematics(m, d)
        return d.site_xpos[self.tcp_site].copy()
