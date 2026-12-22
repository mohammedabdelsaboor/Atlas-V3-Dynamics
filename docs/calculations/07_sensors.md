# 7. Head lidar and depth camera

Model: [`src/atlas_description/sdf/atlas_v3/model.sdf`](../../src/atlas_description/sdf/atlas_v3/model.sdf),
world: [`sdf/worlds/atlas_world_sensors.sdf`](../../src/atlas_description/sdf/worlds/atlas_world_sensors.sdf).
Scripts: [`experiments/sensor_capture.py`](../../experiments/sensor_capture.py) (Gazebo, ROS Python),
[`experiments/sensor_validation.py`](../../experiments/sensor_validation.py) (comparison).
Data: `results/data/sensor_capture.npz`, `sensor_lidar_samples.csv`, `sensor_summary.json`.

## 7.1 Sensors

Both sensors are attached to the head link in Gazebo Harmonic.

| | Lidar (`gpu_lidar`) | Depth camera (`rgbd_camera`) |
|---|---|---|
| Pose in the head frame | (−0.06, 0, 0.30) m | (0.06, 0, 0.03) m |
| Resolution | 900 × 16 rays (360° × ±15°) | 640 × 480 px, HFOV 60° |
| Range | 0.3 to 30 m | 0.1 to 10 m |
| Rate | 10 Hz | 15 Hz |
| Noise (Gaussian) | σ = 10 mm | σ = 5 mm |

The URDF has matching fixed frames (`head_lidar_link`, `head_camera_link` and
`head_camera_optical_frame`, z forward), and the ROS bridge publishes
`/head_lidar/points`, `/head_camera/image`, `/head_camera/depth_image`,
`/head_camera/points` and `/head_camera/camera_info`. Start them with

```bash
ros2 launch atlas_description atlas_bringup.launch.py world:=sensors
```

## 7.2 Predictions

The test room is made of the ground plane, boxes (four walls, a box target)
and a vertical cylinder whose positions are read from the world file. The sensor poses come
from the project's forward kinematics (note 2) with the joint angles Gazebo
reports and the pelvis on the harness at $z = 0.93$ m, so the comparison tests
the kinematic model and the sensor model together.

Lidar. A ray with azimuth $\vartheta$ and elevation $\varphi$ leaves the sensor
along

```math
d_s = (\cos\varphi\cos\vartheta,\ \cos\varphi\sin\vartheta,\ \sin\varphi), \qquad d_w = R_{ws}\, d_s ,
```

and the predicted range is the smallest $t > 0$ with $o + t\,d_w$ on a surface
(boxes, cylinder and ground plane are intersected analytically).

Depth camera. With the intrinsics

```math
f_x = f_y = \frac{W/2}{\tan(\mathrm{HFOV}/2)} = \frac{320}{\tan 30^\circ} = 554.25\ \mathrm{px}, \qquad c_x = 320,\ c_y = 240,
```

pixel $(u, v)$ looks along $d_c = \big((u + \tfrac12 - c_x)/f_x,\ (v + \tfrac12 - c_y)/f_y,\ 1\big)$
in the optical frame (through the pixel centre; the script also tests the ray
through the pixel corner, and the centre fits better). Casting the unnormalised ray gives $t$ equal to the depth (the
$z$ coordinate), which is what the depth image stores. The `camera_info` that
Gazebo publishes has exactly these values.

## 7.3 Results

### Lidar (20 scans, 280 360 valid rays)

| | Value |
|---|---|
| Mean error | −0.40 mm |
| Standard deviation | 10.68 mm (configured 10 mm) |
| 99th percentile of the absolute error | 27.7 mm |
| Valid rays | 97.3 % |

Rays that graze an object's silhouette (7640, where the prediction and the
measurement can hit different surfaces) are excluded. Per surface, the walls
have means between −0.9 and −0.5 mm; the box and the cylinder +1.8 and
+2.5 mm. The lidar pose that Gazebo reports with every scan agrees with the
URDF joint to 0.0 mm.

![Lidar against prediction](../../results/graphs/sensor_lidar.png)

### Depth camera (mean of 10 frames)

| | Value |
|---|---|
| Mean error | +0.17 mm |
| Standard deviation | 1.64 mm |
| Expected from the noise model, $\sigma / \sqrt{10}$ | 1.58 mm |
| Frame-to-frame standard deviation (median pixel) | 4.58 mm (configured 5 mm) |
| Relative RMS error | 0.07 % |

Edge pixels (4755) are excluded for the same reason as the lidar silhouettes.
The cylinder shows a mean of +1.0 mm, against +0.07 mm for the wall and
−0.03 mm for the box: Gazebo renders the cylinder as a mesh of flat facets,
which lie slightly inside the true circle, and the measured surface is
therefore a little further away.

![Depth error map](../../results/graphs/sensor_depth.png)

![Depth error histogram](../../results/graphs/sensor_depth_error_hist.png)

Both sensors agree with the geometry to within their configured noise, with
no measurable bias in range or in the intrinsics, and the head pose from the
project's kinematics is correct to well below the noise level.

## 7.4 Live check in ROS 2

With `world:=sensors` the topics above are present; the lidar publishes at
about 10.3 Hz, the depth image at about 3 Hz when Gazebo renders headless
(15 Hz configured; the rate is limited by off-screen rendering on the test
machine). The frame ids are `head_lidar_link` and `head_camera_link`, and the
RViz configuration `rviz/atlas_sensors.rviz` shows the point clouds and both
images.
