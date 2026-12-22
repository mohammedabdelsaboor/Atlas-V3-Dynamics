#!/usr/bin/env python3
"""Compare the Gazebo head lidar and depth camera with ray-casting predictions.

    python experiments/sensor_validation.py        # control venv; reads the capture

Input: results/data/sensor_capture.npz from experiments/sensor_capture.py.
The room geometry is read from src/atlas_description/sdf/worlds/atlas_world_sensors.sdf.

Lidar. A ray with azimuth theta and elevation phi leaves the sensor along
    d_s = (cos phi cos theta, cos phi sin theta, sin phi),   d_w = R_ws d_s
and the predicted range is the smallest t > 0 with o + t d_w on a surface.

Depth camera. With intrinsics f_x = (W/2) / tan(HFOV/2), c_x, c_y, the pixel
(u, v) looks along d_c = ((u - c_x)/f_x, (v - c_y)/f_y, 1) in the optical frame;
casting the unnormalised ray gives t equal to the depth (the z coordinate).

Sensor poses come from the project's own forward kinematics (Pinocchio, URDF,
joint angles measured in Gazebo, pelvis on the harness at z = 0.93 m), so the
comparison tests the kinematic model and the sensor models together. The pose
of the lidar relative to the head that Gazebo reports with every scan is
checked against the URDF joint. Derivation: docs/calculations/07_sensors.md.
"""
import os
import xml.etree.ElementTree as ET

import numpy as np

from common import DEMOS, DATA, REPO, ensure_dirs, rel, write_csv, write_json
import figstyle as fs
from atlas_control import AtlasModel, kinematics

WORLD = os.path.join(REPO, "src", "atlas_description", "sdf", "worlds", "atlas_world_sensors.sdf")
LIDAR_IN_HEAD = np.array([-0.06, 0.0, 0.30])        # model.sdf / URDF head_lidar_joint
CAMERA_IN_HEAD = np.array([0.06, 0.0, 0.03])        # head_camera_joint
HFOV = 1.0472
LIDAR_SIGMA, DEPTH_SIGMA = 0.01, 0.005              # noise set in model.sdf
R_LINK_OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float).T   # columns: optical axes in link


# ------------------------------------------------------------------- geometry
def load_scene(path=WORLD):
    """Axis-aligned boxes and vertical cylinders of the static models."""
    boxes, cylinders = {}, {}
    for model in ET.parse(path).getroot().iter("model"):
        name = model.get("name")
        pose = model.find("pose")
        if pose is None:
            continue
        x, y, z, *_ = map(float, pose.text.split())
        geom = model.find("link/collision/geometry")
        if geom.find("box") is not None:
            size = np.array(list(map(float, geom.find("box/size").text.split())))
            c = np.array([x, y, z])
            boxes[name] = (c - size / 2, c + size / 2)
        elif geom.find("cylinder") is not None:
            r = float(geom.find("cylinder/radius").text)
            h = float(geom.find("cylinder/length").text)
            cylinders[name] = (np.array([x, y]), r, z - h / 2, z + h / 2)
    return boxes, cylinders


def ray_box(o, d, lo, hi):
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (lo - o) / d, (hi - o) / d
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 0)
    return np.where(hit, tmin, np.inf)


def ray_cylinder(o, d, c, r, z0, z1):
    ox, oy = o[0] - c[0], o[1] - c[1]
    a = d[:, 0] ** 2 + d[:, 1] ** 2
    b = 2 * (ox * d[:, 0] + oy * d[:, 1])
    cc = ox * ox + oy * oy - r * r
    disc = b * b - 4 * a * cc
    with np.errstate(divide="ignore", invalid="ignore"):
        t_side = (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a)
        z_side = o[2] + t_side * d[:, 2]
        side = (disc >= 0) & (a > 0) & (t_side > 0) & (z_side >= z0) & (z_side <= z1)
        out = np.where(side, t_side, np.inf)
        for zc in (z0, z1):
            t_cap = (zc - o[2]) / d[:, 2]
            px, py = ox + t_cap * d[:, 0], oy + t_cap * d[:, 1]
            cap = (t_cap > 0) & (px * px + py * py <= r * r)
            out = np.minimum(out, np.where(cap, t_cap, np.inf))
    return out


def ray_cast(o, d, scene):
    """Smallest positive t (in units of |d|) and the index of the surface hit."""
    boxes, cylinders = scene
    names = list(boxes) + list(cylinders) + ["ground"]
    ts = [ray_box(o, d, *boxes[n]) for n in boxes]
    ts += [ray_cylinder(o, d, *cylinders[n]) for n in cylinders]
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = -o[2] / d[:, 2]
    ts.append(np.where((d[:, 2] < 0) & (tg > 0), tg, np.inf))
    T = np.vstack(ts)
    k = np.argmin(T, axis=0)
    return T[k, np.arange(T.shape[1])], k, names


def quat_wxyz_to_R(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lidar_directions(h, v):
    a0, _, da, nh = h
    b0, _, db, nv = v
    th = a0 + da * np.arange(int(nh))
    ph = b0 + db * np.arange(int(nv))
    PH, TH = np.meshgrid(ph, th, indexing="ij")          # [vertical, horizontal]
    return np.stack([np.cos(PH) * np.cos(TH), np.cos(PH) * np.sin(TH), np.sin(PH)], -1), TH, PH


def fk_poses(C):
    """World placements of the sensor frames from Pinocchio forward kinematics
    with the measured joint angles and the pelvis on the harness at (0, 0, 0.93)."""
    atlas = AtlasModel(with_mujoco=False)
    q = atlas.pin.neutral(atlas.model)
    q[:3] = [0.0, 0.0, 0.93]
    meas = dict(zip(C["joint_names"], C["joint_positions"]))
    for k, n in enumerate(atlas.joint_names):
        q[7 + k] = meas.get(n, 0.0)
    return {f: kinematics.frame_placement(atlas, q, f)
            for f in ("head_lidar_link", "head_camera_optical_frame")}


# --------------------------------------------------------------------- lidar
def lidar(C, scene, fk):
    h, v = C["scan_h"], C["scan_v"]
    rmin, rmax = C["scan_range_limits"]
    D, TH, PH = lidar_directions(h, v)
    nv, nh = D.shape[:2]
    errs, rows, first, n_edge = [], [], None, 0
    for s in range(len(C["scan_t"])):
        o, R = fk["head_lidar_link"].translation, fk["head_lidar_link"].rotation
        dw = D.reshape(-1, 3) @ R.T
        t_pred, k, names = ray_cast(o, dw, scene)
        meas = C["scan_ranges"][s].astype(float)
        valid = np.isfinite(meas) & (meas > rmin) & (meas < rmax) & (t_pred < rmax)
        # silhouette rays: a neighbour (same ring or same column) hits another
        # surface or a point more than 0.1 m away; the GPU lidar samples a
        # rendered depth buffer, so these rays mix the two surfaces
        K_, T_ = k.reshape(nv, nh), t_pred.reshape(nv, nh)
        edge = np.zeros((nv, nh), bool)
        for ax_, sh in ((1, 1), (1, -1), (0, 1), (0, -1)):
            Kn, Tn = np.roll(K_, sh, axis=ax_), np.roll(T_, sh, axis=ax_)
            if ax_ == 0:                                   # no wrap between top and bottom ring
                if sh == 1:
                    Kn[0], Tn[0] = K_[0], T_[0]
                else:
                    Kn[-1], Tn[-1] = K_[-1], T_[-1]
            edge |= (Kn != K_) | (np.abs(Tn - T_) > 0.1)
        edge = edge.ravel()
        ok = valid & ~edge
        e = meas - t_pred
        errs.append(e[ok])
        n_edge += int((valid & edge).sum())
        if first is None:
            first = dict(o=o, R=R, dw=dw, meas=meas, pred=t_pred, ok=ok, k=k, names=names,
                         edge=valid & edge)
        rows += [[s, int(i // nh), int(i % nh), TH.ravel()[i], PH.ravel()[i], meas[i], t_pred[i],
                  names[k[i]]] for i in np.flatnonzero(ok)[::50]]
    e = np.concatenate(errs)
    by = {}
    for name in first["names"]:
        sel = first["ok"] & (np.array(first["names"])[first["k"]] == name)
        if sel.sum() > 20:
            ee = (first["meas"] - first["pred"])[sel]
            by[name] = {"rays": int(sel.sum()), "mean_mm": 1000 * float(ee.mean()),
                        "std_mm": 1000 * float(ee.std())}
    ee = first["meas"][first["edge"]] - first["pred"][first["edge"]]
    stats = {"scans": int(len(C["scan_t"])), "rays_per_scan": int(nv * nh),
             "valid_rays": int(e.size), "valid_fraction": float(e.size / (nv * nh * len(C["scan_t"]))),
             "silhouette_rays_excluded": n_edge,
             "silhouette_error_abs_median_mm_first_scan": 1000 * float(np.median(np.abs(ee))),
             "mean_mm": 1000 * float(e.mean()), "std_mm": 1000 * float(e.std()),
             "rms_mm": 1000 * float(np.sqrt(np.mean(e ** 2))),
             "p99_abs_mm": 1000 * float(np.percentile(np.abs(e), 99)),
             "max_abs_mm": 1000 * float(np.max(np.abs(e))),
             "configured_sigma_mm": 1000 * LIDAR_SIGMA, "per_surface_first_scan": by}
    write_csv("sensor_lidar_samples.csv",
              ["scan", "ring", "column", "azimuth_rad", "elevation_rad", "measured_m",
               "predicted_m", "surface"], rows)
    return stats, e, first


# -------------------------------------------------------------------- camera
def camera(C, scene, fk):
    W, H = (int(x) for x in C["image_size"])
    K = C["K"]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    fx_formula = (W / 2) / np.tan(HFOV / 2)
    M = fk["head_camera_optical_frame"]        # world <- optical, forward kinematics
    o, R = M.translation, M.rotation
    u, v = np.meshgrid(np.arange(W), np.arange(H))

    def predict(off):
        d = np.stack([(u + off - cx) / fx, (v + off - cy) / fy, np.ones_like(u, float)], -1)
        t, k, names = ray_cast(o, d.reshape(-1, 3) @ R.T, scene)
        return t.reshape(H, W), k.reshape(H, W), names

    meas = C["depth_mean"].astype(float)
    best = None
    for off in (0.0, 0.5):                     # pixel-centre convention: u or u + 1/2
        pred, k, names = predict(off)
        gy, gx = np.gradient(pred)
        smooth = (np.abs(gx) < 0.02) & (np.abs(gy) < 0.02)
        edge = ~smooth
        ok = np.isfinite(meas) & np.isfinite(pred)
        mism = float(np.mean(np.abs(meas - pred)[edge & ok] > 0.05))
        if best is None or mism < best[0]:
            best = (mism, off, pred, k, names, smooth, ok)
    mism, off, pred, k, names, smooth, ok = best
    err = meas - pred
    sel = ok & smooth
    e = err[sel]
    std_px = C["depth_std"][sel]
    stats = {"image": [W, H], "fx": float(fx), "fy": float(fy), "cx": float(cx), "cy": float(cy),
             "fx_formula": float(fx_formula), "pixel_centre_offset": off,
             "mean_mm": 1000 * float(e.mean()), "std_mm": 1000 * float(e.std()),
             "rms_mm": 1000 * float(np.sqrt(np.mean(e ** 2))),
             "p99_abs_mm": 1000 * float(np.percentile(np.abs(e), 99)),
             "pixels_compared": int(sel.sum()), "edge_pixels_excluded": int((ok & ~smooth).sum()),
             "edge_pixels_off_by_5cm_fraction": mism,
             "frames": int(len(C["depth_t"])),
             "temporal_std_mm_median": 1000 * float(np.median(std_px)),
             "configured_sigma_mm": 1000 * DEPTH_SIGMA}
    per = {}
    for i, n in enumerate(names):
        m = sel & (k == i)
        if m.sum() > 100:
            per[n] = {"pixels": int(m.sum()), "mean_mm": 1000 * float(err[m].mean()),
                      "std_mm": 1000 * float(err[m].std())}
    stats["per_surface"] = per
    rel_e = e / pred[sel]
    stats["relative_error_rms"] = float(np.sqrt(np.mean(rel_e ** 2)))
    cam_pose = {"o": o, "R": R}
    return stats, dict(meas=meas, pred=pred, err=err, smooth=smooth, ok=ok, k=k, names=names,
                       cam=cam_pose)


# --------------------------------------------------------------------- plots
def plot_lidar(scene, e, first, stats):
    boxes, cylinders = scene
    fig = fs.plt.figure(figsize=(7.4, 7.4))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.35, 1], hspace=0.32, wspace=0.28)
    ax = fig.add_subplot(gs[0, :])
    for name, (lo, hi) in boxes.items():
        if name == "ground_plane":
            continue
        ax.add_patch(fs.plt.Rectangle(lo[:2], *(hi - lo)[:2], fc=fs.NEUTRAL, ec=fs.INK2, lw=0.8))
    for name, (c, r, *_ ) in cylinders.items():
        ax.add_patch(fs.plt.Circle(c, r, fc=fs.NEUTRAL, ec=fs.INK2, lw=0.8))
    o, dw, meas, ok = first["o"], first["dw"], first["meas"], first["ok"]
    P = o + dw[ok] * meas[ok, None]
    ax.scatter(P[:, 0], P[:, 1], s=1.2, color=fs.BLUE, lw=0)
    ax.plot(o[0], o[1], marker="o", ms=7, color=fs.ORANGE, mec="white", mew=1.5, ls="none")
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], marker="o", ms=4, color=fs.BLUE, ls="none",
                      label="lidar returns, one scan (16 rings)"),
               Line2D([], [], marker="o", ms=7, color=fs.ORANGE, mec="white", mew=1.5, ls="none",
                      label="sensor (head lidar)"),
               fs.plt.Rectangle((0, 0), 1, 1, fc=fs.NEUTRAL, ec=fs.INK2, lw=0.8,
                                label="walls and targets (world file)")]
    ax.set_aspect("equal")
    ax.set_xlim(-4.3, 4.3)
    ax.set_ylim(-3.8, 3.8)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(handles=handles, loc="lower left", bbox_to_anchor=(0.05, 0.06), fontsize=8)
    fs.panel_label(ax, "(a) Top view of the sensor room and one lidar scan")
    a2 = fig.add_subplot(gs[1, 0])
    mm = 1000 * e
    bins = np.linspace(-50, 50, 81)
    a2.hist(mm, bins=bins, density=True, color=fs.BLUE, alpha=0.85, lw=0)
    xs = np.linspace(-50, 50, 400)
    s = 1000 * LIDAR_SIGMA
    a2.plot(xs, np.exp(-xs ** 2 / (2 * s * s)) / (s * np.sqrt(2 * np.pi)), color=fs.ORANGE, ls="--",
            label=f"N(0, {s:.0f} mm)")
    a2.set_xlabel("range error [mm]")
    a2.set_ylabel("density")
    a2.legend(loc="upper right", fontsize=8)
    fs.panel_label(a2, f"(b) Error, {stats['valid_rays']} rays")
    a3 = fig.add_subplot(gs[1, 1])
    pred = first["pred"][ok]
    a3.scatter(pred, 1000 * (meas[ok] - pred), s=1, color=fs.BLUE, lw=0, alpha=0.5)
    for k_ in (-2, 2):
        fs.limit_line(a3, 1000 * k_ * LIDAR_SIGMA, f"{k_:+d} sigma", xpos=0.99,
                      va="bottom" if k_ > 0 else "top")
    a3.set_ylim(-60, 60)
    a3.set_xlabel("predicted range [m]")
    a3.set_ylabel("range error [mm]")
    fs.panel_label(a3, "(c) Error against range")
    return fs.save(fig, "sensor_lidar.png")


def plot_depth(C, cam, stats):
    meas, pred, err, smooth, ok = cam["meas"], cam["pred"], cam["err"], cam["smooth"], cam["ok"]
    fig, ax = fs.plt.subplots(2, 2, figsize=(8.0, 6.2))
    fig.subplots_adjust(hspace=0.28, wspace=0.30)
    from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm
    seq = LinearSegmentedColormap.from_list("blue", fs.BLUE_RAMP[::-1])
    div = LinearSegmentedColormap.from_list("div", [fs.BLUE, fs.NEUTRAL, fs.RED])
    ax[0, 0].imshow(C["rgb"])
    fs.panel_label(ax[0, 0], "(a) Colour image")
    vmax = float(np.nanpercentile(pred, 99))
    im = ax[0, 1].imshow(meas, cmap=seq, vmin=0, vmax=vmax)
    fs.panel_label(ax[0, 1], "(b) Depth, measured (10-frame mean)")
    fig.colorbar(im, ax=ax[0, 1], fraction=0.035, pad=0.02, label="depth [m]")
    im = ax[1, 0].imshow(pred, cmap=seq, vmin=0, vmax=vmax)
    fs.panel_label(ax[1, 0], "(c) Depth, predicted by ray casting")
    fig.colorbar(im, ax=ax[1, 0], fraction=0.035, pad=0.02, label="depth [m]")
    show = np.where(ok, 1000 * err, np.nan)
    im = ax[1, 1].imshow(show, cmap=div, norm=TwoSlopeNorm(0, -10, 10))
    fs.panel_label(ax[1, 1], "(d) Measured minus predicted")
    fig.colorbar(im, ax=ax[1, 1], fraction=0.035, pad=0.02, label="error [mm]", extend="both")
    for a in ax.ravel():
        a.set_xticks([])
        a.set_yticks([])
        a.grid(False)
        for sp in a.spines.values():
            sp.set_visible(False)
    return fs.save(fig, "sensor_depth.png")


def plot_depth_hist(cam, stats):
    e = 1000 * cam["err"][cam["ok"] & cam["smooth"]]
    fig, ax = fs.plt.subplots(figsize=(6.0, 3.0))
    ax.hist(e, bins=np.linspace(-6, 6, 121), density=True, color=fs.BLUE, alpha=0.85, lw=0)
    ax.set_xlabel("depth error, 10-frame mean [mm]")
    ax.set_ylabel("density")
    fs.panel_label(ax, f"Depth camera: {stats['pixels_compared']} pixels, edges excluded")
    return fs.save(fig, "sensor_depth_error_hist.png")


def demo_pointcloud(first, C):
    """3-D view of one lidar scan for the README."""
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
    o, dw, meas, ok = first["o"], first["dw"], first["meas"], first["ok"]
    P = o + dw[ok] * meas[ok, None]
    fig = fs.plt.figure(figsize=(7.2, 4.6))
    ax = fig.add_subplot(111, projection="3d")
    from matplotlib.colors import LinearSegmentedColormap
    seq = LinearSegmentedColormap.from_list("blue", fs.BLUE_RAMP)
    ax.scatter(P[:, 0], P[:, 1], P[:, 2], c=P[:, 2], cmap=seq, s=0.6, lw=0)
    ax.scatter(*o, color=fs.ORANGE, s=30)
    ax.set_box_aspect((8.6, 7.6, 3.0))
    ax.view_init(elev=28, azim=-128)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_title("Head lidar, one scan (16 rings x 900 columns)", loc="left")
    path = os.path.join(DEMOS, "sensor_lidar_scan.png")
    fig.savefig(path)
    fs.plt.close(fig)
    from PIL import Image
    Image.fromarray(C["rgb"]).save(os.path.join(DEMOS, "sensor_camera_rgb.png"))
    return path


def main():
    ensure_dirs()
    fs.apply()
    path = os.path.join(DATA, "sensor_capture.npz")
    if not os.path.exists(path):
        raise SystemExit("run experiments/sensor_capture.py first (needs Gazebo)")
    C = dict(np.load(path))
    scene = load_scene()
    fk = fk_poses(C)
    lid_stats, e, first = lidar(C, scene, fk)
    rel_pose = C["scan_pose"][0]                # lidar pose in the head frame, from Gazebo
    lid_stats["gazebo_pose_in_head"] = rel_pose.tolist()
    lid_stats["urdf_offset_minus_gazebo_mm"] = 1000 * float(np.linalg.norm(rel_pose[:3] - LIDAR_IN_HEAD))
    lid_stats["sensor_pose_fk"] = {"position_m": first["o"].tolist(),
                                   "pitch_deg": float(np.degrees(np.arcsin(-first["R"][2, 0])))}
    cam_stats, cam = camera(C, scene, fk)
    summary = {"lidar": lid_stats, "depth_camera": cam_stats,
               "sensor_height_m": float(first["o"][2]), "camera_height_m": float(cam["cam"]["o"][2])}
    write_json("sensor_summary.json", summary)
    figs = [plot_lidar(scene, e, first, lid_stats), plot_depth(C, cam, cam_stats),
            plot_depth_hist(cam, cam_stats), demo_pointcloud(first, C)]
    L, D = lid_stats, cam_stats
    print(f"lidar  {L['valid_rays']} rays: mean {L['mean_mm']:+.2f} mm, std {L['std_mm']:.2f} mm "
          f"(set {L['configured_sigma_mm']:.0f}), p99 |e| {L['p99_abs_mm']:.1f} mm; "
          f"URDF vs Gazebo mount {L['urdf_offset_minus_gazebo_mm']:.3f} mm; FK sensor pose "
          f"{np.round(L['sensor_pose_fk']['position_m'], 4)}")
    for n, s in L["per_surface_first_scan"].items():
        print(f"       {n:16s} {s['rays']:5d} rays  mean {s['mean_mm']:+6.2f}  std {s['std_mm']:5.2f} mm")
    print(f"camera fx {D['fx']:.2f} (formula {D['fx_formula']:.2f}), cx {D['cx']:.1f}, cy {D['cy']:.1f}, "
          f"pixel offset {D['pixel_centre_offset']}")
    print(f"depth  {D['pixels_compared']} px: mean {D['mean_mm']:+.3f} mm, std {D['std_mm']:.3f} mm, "
          f"p99 {D['p99_abs_mm']:.2f} mm; temporal std {D['temporal_std_mm_median']:.2f} mm; "
          f"edges excluded {D['edge_pixels_excluded']} (off by >5 cm: {100 * D['edge_pixels_off_by_5cm_fraction']:.1f} %)")
    for f in figs:
        print("figure ", rel(f))


if __name__ == "__main__":
    main()
