# 9. Isaac Sim: asset, engine layer and PhysX settings

Code: [`isaac/`](../../isaac/README.md) (`convert_urdf.py`, `check_usd_model.py`,
`atlas_isaac/engines.py`, `atlas_isaac/tasks.py`, `run.py`, `ros2_bridge.py`).
Data: `results/data/isaac_model_check.json`, `engine_mujoco_*.json`, and
`engine_isaac_*.json` once the Isaac Sim runs are done.

This note covers the parts of the Isaac Sim work that have been carried out:
the asset check and the validation of the experiment runner. It also states
the conventions the runner depends on. **The experiments have not been run in
Isaac Sim yet.** The project machine has an AMD GPU, and Isaac Sim's physics
and renderer need CUDA. Section 9.4 is the table to fill from an NVIDIA run.

## 9.1 Asset

The URDF is imported with the Isaac Sim 5.1 URDF importer after the two changes
that `make_mjcf.py` makes for MuJoCo. Mesh paths become absolute. All collision
geometry is replaced by one box per foot, half-size
$(0.125, 0.06, 0.012)$ m, centred at $(0.048, 0, -0.068)$ m in the foot frame.
Both engines therefore have contact only between the two soles and the ground.
Fixed joints are kept (38 bodies), so the sensor frames `head_lidar_link` and
`head_camera_link` exist in the USD.

The asset is read back and compared with the URDF for the 32 bodies with mass and
the 28 revolute joints. The inertia is compared as the full tensor
$R\,\mathrm{diag}(I)\,R^\top$, because the importer stores principal moments and
a principal-axis rotation:

| Quantity | Largest difference |
|---|---|
| Total mass | 150.305 kg in both |
| Link mass | 3.7 × 10⁻⁷ kg |
| Link CoM | 1.2 × 10⁻⁸ m |
| Link inertia, relative | 1.3 × 10⁻⁷ |
| Joint origin | 1.3 × 10⁻⁸ m |
| Joint axis | 3.5 × 10⁻⁷ |
| Joint limits | 2.0 × 10⁻⁷ rad |
| Effort limits | 2.3 × 10⁻⁶ N·m |

All are at the level of single-precision round-off ($2^{-24} \approx 6 \times 10^{-8}$
relative), which is how USD stores these values. No joint axis is flipped. The
importer writes no axis token for the shoulder `shy` joints and puts the axis
in the joint frame rotation instead. The check reads a missing token as the
USD default, $x$.

## 9.2 Engine layer

The controllers of `control/atlas_control` read the robot state from a MuJoCo
`MjData`. To run them on another engine, the state of that engine is copied
every millisecond into a MuJoCo model that is never stepped, and `mj_forward`
and `mj_subtreeVel` are called on it. The controllers find the CoM, its
velocity, the centroidal momentum and the frame placements there as before.
The contact forces are taken from the engine, and the torques go back to it.

The state uses MuJoCo's layout: base position, quaternion $(w, x, y, z)$, joint
angles, then the linear velocity of the pelvis origin in world axes, the
angular velocity in pelvis axes, and the joint rates. Isaac Sim (PhysX
tensors, `get_root_velocities`) reports the linear velocity of the root link's
centre of mass in world axes. With $c$ the pelvis CoM in the pelvis frame and
$R$ the pelvis orientation,

```math
v_O = v_C - \omega \times (R\,c), \qquad \omega_b = R^\top \omega .
```

For the pelvis $c = (0.0111, 0, 0.0271)$ m ($\lVert c \rVert$ = 29 mm). At 1 rad/s,
a pitch rate reached at landing, skipping the conversion would put an error of
about 0.03 m/s into the base velocity the controllers use. That is comparable
to the CoM velocity errors the jump controller corrects.

A push is applied as a force at the whole-body CoM. In MuJoCo it is a pelvis
force plus the couple $(c - x_{\text{pelvis}}) \times F$. In Isaac Sim it is a
force applied at the CoM position directly. Both change the linear momentum
by the impulse and leave the centroidal angular momentum unchanged.

## 9.3 Validation on the MuJoCo engine

With `MujocoEngine` the loop of section 9.2 replaces the loops of the original
experiments. If the mirror, the state convention and the task code are right,
the results must be identical, not just close. They are:

| Task | Quantity | Runner | Published | Difference |
|---|---|---|---|---|
| push | critical impulse forward / backward | 57.23 / 57.15 N·s | 57.23 / 57.15 N·s | 0 |
| jump | lift-off speed | 0.8835 m/s | 0.8835 m/s | 0 |
| jump | apex CoM height | 1.1092 m | 1.1092 m | 0 |
| jump | flight time | 0.182 s | 0.182 s | 0 |
| jump | push impulse | 132.48 N·s | 132.48 N·s | 0 |
| jump | landing peak force / $mg$ | 1.663 | 1.663 | 0 |
| walk | touchdowns | 9 | 9 | 0 |
| walk | CoM error max ($x$, $y$, $z$) | 0.083, 0.090, 0.233 mm | the same | 0 |
| walk | ZMP against plan multibody ZMP, RMS | 2.50 mm | 2.50 mm | 0 |
| walk | final CoM $x$ | 1.6377 m | 1.6377 m | 0 |

The `pose` task has no published counterpart. Position drives alone (four times
the controllers' joint stiffness, critical damping) hold the stand posture.
After 3 s the soles carry 736.9 N and 737.5 N against $mg/2$ = 737.2 N, and the
total is $0.99994\,mg$.

## 9.4 PhysX against MuJoCo (pending)

The settings that make the PhysX model match the MuJoCo model are listed in
[`isaac/README.md`](../../isaac/README.md): friction 0.8, restitution 0,
armature 0.1 kg m², viscous joint damping 1.0 N·m·s/rad, effort limits from the
URDF, velocity limits raised, TGS at 1 kHz. The contact models still differ.
MuJoCo uses soft constraints, PhysX rigid contacts with a contact offset. The
expected outcome is close agreement in the slow quantities (CoM motion,
critical impulse, lift-off speed and apex) and differences in the short force
peaks at touchdown.

| Task | Quantity | MuJoCo | Isaac Sim |
|---|---|---|---|
| pose | sole force left / right | 736.9 / 737.5 N | not run |
| push | critical impulse forward / backward | 57.2 / 57.1 N·s | not run |
| jump | lift-off speed | 0.884 m/s | not run |
| jump | apex CoM height | 1.109 m | not run |
| jump | flight time | 0.182 s | not run |
| jump | landing peak force / $mg$ | 1.66 | not run |
| walk | completed, touchdowns | yes, 9 | not run |
| walk | ZMP against plan multibody ZMP, RMS | 2.5 mm | not run |

`isaac/run.py --engine isaac --task all` prints this comparison and writes it
to `results/data/engine_isaac_<task>.json`.
