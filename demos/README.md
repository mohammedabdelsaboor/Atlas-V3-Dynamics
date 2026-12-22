# Demos

| File | What it shows | Source |
|---|---|---|
| `jump.mp4`, `jump.gif` | Vertical jump in MuJoCo at 1 kHz torque control: real time, then the jump at quarter speed | `experiments/jump_experiment.py --video` |
| `balance_push.mp4`, `balance_push.gif` | Pushes of 90 % of the critical impulse, forward and backward, with the heel-to-toe gauge of CoM, DCM and CoP limits | `experiments/balance_push.py --video` |
| `walk_mujoco.mp4`, `walk_mujoco.gif` | Closed-loop walk in MuJoCo: the whole-body QP controller at 1 kHz executing the walking plan | `experiments/walk_mujoco.py --video` |
| `gait_plan.mp4`, `gait_plan.gif` | Kinematic playback of the walking plan with a top view of ZMP reference, multibody ZMP and CoM (not a dynamic simulation) | `experiments/gait_preview.py --video` |
| `sensor_lidar_scan.png` | One head lidar scan of the sensor room | `experiments/sensor_validation.py` |
| `sensor_camera_rgb.png` | Colour image of the head camera | `experiments/sensor_validation.py` |

The jump, push recovery, MuJoCo walk and walking plan can be replayed in the browser viewer, from any angle,
under *Recorded runs*: <https://mohammedabdelsaboor.github.io/Atlas-V3-Dynamics/>.
