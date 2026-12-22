# Experiments

One script per study. Each writes its raw numbers to `results/data`, its
figures to `results/graphs`, a replay for the 3D viewer to `viewer/replays`
where there is one, and a video to `demos` when run with `--video`. The
equations and the discussion of the results are in
[`docs/calculations`](../docs/calculations).

Run from the repository root with the control environment
(see [`control/README.md`](../control/README.md)):

```bash
~/atlas-venv/bin/python experiments/model_verification.py    # ~5 s
~/atlas-venv/bin/python experiments/balance_push.py          # ~80 s
~/atlas-venv/bin/python experiments/gait_preview.py          # ~20 s
~/atlas-venv/bin/python experiments/jump_experiment.py       # ~25 s
~/atlas-venv/bin/python experiments/walk_mujoco.py           # ~4 min with the push test
~/atlas-venv/bin/python experiments/sensor_validation.py     # ~5 s, needs the capture below
```

Add `--video` to `balance_push.py`, `gait_preview.py`, `jump_experiment.py` and `walk_mujoco.py`
to render the videos (MuJoCo off-screen rendering, `MUJOCO_GL=egl`, and
`ffmpeg`).

| Script | Question | Note |
|---|---|---|
| `model_verification.py` | Do Pinocchio and MuJoCo describe the same robot? Mass properties, quiet-stance torques | [01](../docs/calculations/01_model.md), [03](../docs/calculations/03_dynamics.md) |
| `balance_push.py` | Critical push impulse and capture condition against the ankle-pendulum model | [04](../docs/calculations/04_balance_zmp.md) |
| `gait_preview.py` | ZMP preview walking plan against the multibody ZMP; joint loads; CoM height | [05](../docs/calculations/05_gait.md) |
| `jump_experiment.py` | Torque-limited vertical jump against its plan; ballistic flight; integration step | [06](../docs/calculations/06_jump.md) |
| `walk_mujoco.py` | Closed-loop walking with the whole-body QP against the plan; push tolerance | [08](../docs/calculations/08_walking.md) |
| `sensor_capture.py` | Records the head lidar and depth camera in Gazebo | [07](../docs/calculations/07_sensors.md) |
| `sensor_validation.py` | Compares them with ray casting through the room geometry | [07](../docs/calculations/07_sensors.md) |

`sensor_capture.py` needs Gazebo and the gz-transport Python bindings, so it
runs with the system Python of a sourced ROS 2 shell:

```bash
source /opt/ros/jazzy/setup.bash
python3 experiments/sensor_capture.py          # writes results/data/sensor_capture.npz
```

Shared modules: `common.py` (paths, CSV/JSON writers), `figstyle.py` (figure
style), `replay.py` (viewer replay files), `video.py` (video and GIF output).

The MuJoCo simulations are deterministic: running a script again gives the same
numbers.
