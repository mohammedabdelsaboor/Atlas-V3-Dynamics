"""Simulation engines behind one interface, so the controllers run unchanged on both.

An engine simulates Atlas and exchanges the robot state in MuJoCo's layout:

    qpos (35) = base position, base quaternion [w, x, y, z], joint angles at atlas.qadr
    qvel (34) = base linear velocity of the body origin in world axes,
                base angular velocity in body axes, joint rates at atlas.vadr

That layout is what control/atlas_control expects in atlas.mj_data. The state is
copied into a MuJoCo "mirror" (an MjData that is never stepped, see Mirror), and
the balance, jump and walking controllers read it from there exactly as they do
in the MuJoCo experiments. Only the physics changes.

    MujocoEngine   MuJoCo 1 kHz, the reference (runs anywhere)
    IsaacEngine    Isaac Sim 5.x / PhysX (needs an NVIDIA RTX GPU)

Running a task with MujocoEngine through this code path reproduces the numbers of
the original experiments; that is how this layer is tested on machines without
an NVIDIA GPU (see isaac/README.md).
"""
import numpy as np

from atlas_control.model import SOLE_HALF, quat_to_rot


class Mirror:
    """Copies an engine state into atlas.mj_data and runs MuJoCo's kinematics on it."""

    def __init__(self, atlas):
        self.a = atlas

    def sync(self, qpos, qvel, t=0.0):
        a = self.a
        a.mj_data.time = t
        a.mj_data.qpos[:] = qpos
        a.mj_data.qvel[:] = qvel
        a.mujoco.mj_forward(a.mj_model, a.mj_data)
        a.mujoco.mj_subtreeVel(a.mj_model, a.mj_data)


class Engine:
    """Interface. Joint vectors are in Pinocchio order (atlas.joint_names)."""
    name = "engine"
    dt = 0.001

    def reset(self, qpos):
        """Place the robot at qpos (MuJoCo layout) at rest."""
        raise NotImplementedError

    def state(self):
        """(qpos, qvel) in MuJoCo layout, for the current instant."""
        raise NotImplementedError

    def sole_contacts(self):
        """{'l'|'r': (force on the sole from the ground, world [3], CoP world [2] or None, n)}."""
        raise NotImplementedError

    def apply(self, tau, push=None):
        """Joint torques for the next step; push = (force world [3], point world [3]) or None."""
        raise NotImplementedError

    def step(self):
        raise NotImplementedError

    def save(self):
        raise NotImplementedError

    def restore(self, snap):
        raise NotImplementedError

    def set_position_mode(self, kp, kd):
        """Switch to joint position drives (stiffness kp, damping kd per joint)."""
        raise NotImplementedError

    def set_torque_mode(self):
        """Back to direct joint torques (the default)."""
        raise NotImplementedError

    def set_position_targets(self, q):
        raise NotImplementedError

    def close(self):
        pass


# --------------------------------------------------------------------------- MuJoCo
class MujocoEngine(Engine):
    """MuJoCo with its own model and data (separate from the controllers' mirror)."""
    name = "mujoco"

    def __init__(self, dt=0.001):
        from atlas_control import AtlasModel
        self.p = AtlasModel(timestep=dt)
        self.dt = dt
        self.mj, self.m, self.d = self.p.mujoco, self.p.mj_model, self.p.mj_data
        self.pelvis = self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, "pelvis")
        self.pd = None

    @property
    def time(self):
        return float(self.d.time)

    def reset(self, qpos):
        self.mj.mj_resetData(self.m, self.d)
        self.d.qpos[:] = qpos
        self.mj.mj_forward(self.m, self.d)

    def state(self):
        self.mj.mj_forward(self.m, self.d)
        return self.d.qpos.copy(), self.d.qvel.copy()

    def sole_contacts(self):
        from atlas_control import contacts
        return contacts.mujoco_sole_contacts(self.p)

    def apply(self, tau, push=None):
        p, d = self.p, self.d
        if self.pd is not None:
            kp, kd, q_ref = self.pd
            tau = kp * (q_ref - d.qpos[p.qadr]) - kd * d.qvel[p.vadr]
        d.ctrl[p.aid] = np.clip(tau, p.ctrl_lo, p.ctrl_hi)
        d.xfrc_applied[self.pelvis] = 0.0
        if push is not None:
            F, point = push
            d.xfrc_applied[self.pelvis, :3] = F
            d.xfrc_applied[self.pelvis, 3:] = np.cross(point - d.xipos[self.pelvis], F)

    def step(self):
        self.mj.mj_step(self.m, self.d)

    def save(self):
        snap = self.mj.MjData(self.m)
        self.mj.mj_copyData(snap, self.m, self.d)
        return snap

    def restore(self, snap):
        self.mj.mj_copyData(self.d, self.m, snap)

    def set_position_mode(self, kp, kd):
        self.pd = (np.asarray(kp, float), np.asarray(kd, float), self.d.qpos[self.p.qadr].copy())

    def set_position_targets(self, q):
        self.pd = (self.pd[0], self.pd[1], np.asarray(q, float).copy())

    def set_torque_mode(self):
        self.pd = None


# ---------------------------------------------------------------------------- Isaac
class IsaacEngine(Engine):
    """Isaac Sim 5.x (PhysX articulation, TGS solver, 1 kHz), torque control by default.

    The SimulationApp must exist before this class is constructed (isaac/run.py
    creates it first, as Isaac Sim requires). The asset comes from
    isaac/convert_urdf.py. Settings that make the PhysX model match the MuJoCo
    model of control/models/make_mjcf.py:

      * contact only between the two box soles and the ground, friction 0.8,
        restitution 0 (the default Isaac ground plane has restitution 0.8);
      * joint armature 0.1 kg m^2 and viscous damping 1.0 N m s/rad (the drive
        damping with zero stiffness is a viscous joint damper);
      * drive force limits = URDF effort limits (PhysX clamps joint efforts to them,
        and the controllers clip at the same values);
      * joint velocity limits raised to 1000 rad/s (MuJoCo does not enforce the
        URDF's 12 rad/s);
      * no self-collision, no sleeping.

    Conventions handled here: Isaac returns quaternions as [w, x, y, z] (as MuJoCo)
    and the root linear velocity of the root link's centre of mass in world axes
    (omni.physics.tensors get_root_velocities), so the velocity of the pelvis
    origin is v_com - w x (R c), with c the pelvis CoM in the pelvis frame.
    """
    name = "isaac"

    def __init__(self, atlas, usd_path, dt=0.001, render_hz=0.0, device="cpu",
                 ground_friction=0.8, position_iterations=16, velocity_iterations=4,
                 scene=None):
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.api.materials import PhysicsMaterial
        from isaacsim.core.api.objects import GroundPlane
        from isaacsim.core.prims import RigidPrim, SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage
        from pxr import Usd, UsdPhysics, UsdShade

        self.a, self.dt = atlas, dt
        # render_hz > 0: refresh the viewport that often (GUI); physics always steps at dt
        self.render_every = int(round(1.0 / (render_hz * dt))) if render_hz > 0 else 0
        self.world = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=dt,
                           backend="numpy", device=device)
        pc = self.world.get_physics_context()
        pc.set_solver_type("TGS")
        pc.set_broadphase_type("MBP" if device == "cpu" else "GPU")
        pc.enable_gpu_dynamics(device != "cpu")
        pc.enable_ccd(False)

        mat = PhysicsMaterial(prim_path="/World/Physics_Materials/ground", static_friction=ground_friction,
                              dynamic_friction=ground_friction, restitution=0.0)
        GroundPlane(prim_path="/World/ground", size=100.0, z_position=0.0, physics_material=mat,
                    color=np.array([0.92, 0.92, 0.9]))
        if scene is not None:
            scene(omni.usd.get_context().get_stage())
        add_reference_to_stage(usd_path=usd_path, prim_path="/World/atlas")
        stage = omni.usd.get_context().get_stage()

        root, bodies = None, {}
        for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/atlas")):
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                root = str(prim.GetPath())
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                bodies[prim.GetName()] = str(prim.GetPath())
        if root is None:
            raise RuntimeError("no articulation root under /World/atlas; rebuild the asset with isaac/convert_urdf.py")
        ground_col = next(str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath("/World/ground"))
                          if p.HasAPI(UsdPhysics.CollisionAPI))
        # soles: the ground material too (bound on the foot body, inherited by its
        # sole collider, which sits inside an instanced prim and cannot be edited)
        material = UsdShade.Material(stage.GetPrimAtPath(mat.prim_path))
        for side in ("l_foot", "r_foot"):
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(bodies[side])).Bind(
                material, UsdShade.Tokens.weakerThanDescendants, "physics")

        self.paths = dict(root=root, bodies=bodies, ground=ground_col)
        self.art = self.world.scene.add(SingleArticulation(prim_path=root, name="atlas"))
        self.feet = self.world.scene.add(RigidPrim(
            [bodies["l_foot"], bodies["r_foot"]], name="soles", track_contact_forces=True,
            contact_filter_prim_paths_expr=[ground_col], max_contact_count=64))
        self.pelvis = self.world.scene.add(RigidPrim(bodies["pelvis"], name="pelvis_body"))
        self.world.reset()

        art = self.art
        art.set_enabled_self_collisions(False)
        art.set_solver_position_iteration_count(position_iterations)
        art.set_solver_velocity_iteration_count(velocity_iterations)
        art.set_sleep_threshold(0.0)
        art.set_stabilization_threshold(0.0)
        names = list(art.dof_names)
        missing = [n for n in atlas.joint_names if n not in names]
        if missing:
            raise RuntimeError(f"joints missing from the Isaac articulation: {missing}")
        self.perm = np.array([names.index(n) for n in atlas.joint_names])   # Isaac index per joint
        self.n = len(names)
        view = art._articulation_view
        self._full = lambda x, fill=0.0: self._to_isaac(np.asarray(x, float), fill)
        view.set_max_efforts(self._full(atlas.effort)[None, :])
        view.set_armatures(self._full(atlas.armature)[None, :])
        view.set_friction_coefficients(np.zeros((1, self.n)))
        view.set_max_joint_velocities(np.full((1, self.n), 1000.0))
        self.set_torque_mode()
        self.c_pelvis = np.array(atlas.model.inertias[1].lever)   # pelvis CoM in the pelvis frame
        self.time, self.k = 0.0, 0

    # ---------------------------------------------------------------- helpers
    def _to_isaac(self, x_pin, fill=0.0):
        out = np.full(self.n, fill)
        out[self.perm] = x_pin
        return out

    def set_torque_mode(self):
        self.art._articulation_view.set_gains(kps=np.zeros((1, self.n)),
                                              kds=self._full(self.a.damping)[None, :])
        self.mode = "torque"

    def set_position_mode(self, kp, kd):
        self.art._articulation_view.set_gains(kps=self._full(kp)[None, :],
                                              kds=self._full(np.asarray(kd) + self.a.damping)[None, :])
        self.mode = "position"

    def set_position_targets(self, q):
        from isaacsim.core.utils.types import ArticulationAction
        self.art.apply_action(ArticulationAction(joint_positions=self._full(q)))

    # ---------------------------------------------------------------- interface
    def reset(self, qpos):
        a = self.a
        self.art.set_world_pose(position=qpos[0:3], orientation=qpos[3:7])
        self.art.set_joint_positions(self._full(qpos[a.qadr]))
        self.art.set_joint_velocities(np.zeros(self.n))
        self.art.set_linear_velocity(np.zeros(3))
        self.art.set_angular_velocity(np.zeros(3))
        if self.mode == "position":
            self.set_position_targets(qpos[a.qadr])
        self.time, self.k = 0.0, 0

    def state(self):
        a = self.a
        pos, quat = self.art.get_world_pose()
        v_com = np.asarray(self.art.get_linear_velocity(), float)
        w = np.asarray(self.art.get_angular_velocity(), float)
        R = quat_to_rot(quat)
        v_org = v_com - np.cross(w, R @ self.c_pelvis)
        qpos = np.zeros(a.mj_model.nq)
        qvel = np.zeros(a.mj_model.nv)
        qpos[0:3], qpos[3:7] = pos, quat
        qpos[a.qadr] = np.asarray(self.art.get_joint_positions(), float)[self.perm]
        qvel[0:3], qvel[3:6] = v_org, R.T @ w
        qvel[a.vadr] = np.asarray(self.art.get_joint_velocities(), float)[self.perm]
        return qpos, qvel

    def sole_contacts(self):
        F = np.asarray(self.feet.get_net_contact_forces(dt=self.dt), float).reshape(2, 3)
        out = {"l": [F[0], None, 0], "r": [F[1], None, 0]}
        try:
            fn, pts, _, _, count, start = (np.asarray(x) for x in self.feet.get_contact_force_data(dt=self.dt))
            for k, side in enumerate("lr"):
                c, s = int(count.reshape(2, -1)[k, 0]), int(start.reshape(2, -1)[k, 0])
                if c > 0:
                    wgt = np.abs(fn.reshape(-1)[s:s + c])
                    if wgt.sum() > 1e-6:
                        out[side][1] = (wgt[:, None] * pts.reshape(-1, 3)[s:s + c, :2]).sum(0) / wgt.sum()
                    out[side][2] = c
        except Exception:                    # contact points are optional (CoP only)
            pass
        return {k: tuple(v) for k, v in out.items()}

    def apply(self, tau, push=None):
        if self.mode == "torque":
            tau = np.clip(tau, self.a.ctrl_lo, self.a.ctrl_hi)
            self.art.set_joint_efforts(self._full(tau))
        if push is not None:
            F, point = push
            self.pelvis.apply_forces_and_torques_at_pos(forces=np.asarray(F, float)[None, :],
                                                        positions=np.asarray(point, float)[None, :],
                                                        is_global=True)

    def step(self):
        # one physics step of dt; step(render=True) would advance a whole rendering
        # interval, so the viewport is refreshed separately
        self.world.step(render=False)
        self.time += self.dt
        self.k += 1
        if self.render_every and self.k % self.render_every == 0:
            self.world.render()

    def save(self):
        return self.state()

    def restore(self, snap):
        """Restore pose and velocities (PhysX contact caches are not restored)."""
        a = self.a
        qpos, qvel = snap
        R = quat_to_rot(qpos[3:7])
        w = R @ qvel[3:6]
        self.art.set_world_pose(position=qpos[0:3], orientation=qpos[3:7])
        self.art.set_joint_positions(self._full(qpos[a.qadr]))
        self.art.set_joint_velocities(self._full(qvel[a.vadr]))
        self.art.set_linear_velocity(qvel[0:3] + np.cross(w, R @ self.c_pelvis))
        self.art.set_angular_velocity(w)

    def close(self):
        self.world.stop()


def sole_box_corners():
    """Bottom corners of a sole box in the foot frame (for diagnostics)."""
    from atlas_control.model import SOLE_CENTER
    return np.array([SOLE_CENTER + np.array([sx * SOLE_HALF[0], sy * SOLE_HALF[1], -SOLE_HALF[2]])
                     for sx in (-1, 1) for sy in (-1, 1)])
