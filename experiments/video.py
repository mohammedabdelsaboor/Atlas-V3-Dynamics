"""Offscreen MuJoCo rendering to MP4 (and a short GIF) with text overlays."""
import os
import subprocess

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")


class Video:
    """Pipe RGB frames into ffmpeg (H.264, yuv420p, 60 fps by default)."""

    def __init__(self, path, width=1280, height=720, fps=60):
        self.w, self.h, self.fps = width, height, fps
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{width}x{height}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
             "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart", path],
            stdin=subprocess.PIPE)

    def write(self, img):
        self.proc.stdin.write(img.tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()


def fonts(size_big=26, size_small=20):
    from PIL import ImageFont
    try:
        return (ImageFont.truetype("DejaVuSans.ttf", size_big),
                ImageFont.truetype("DejaVuSans.ttf", size_small))
    except OSError:
        f = ImageFont.load_default()
        return f, f


def write_gif(frames, path, fps=20):
    """Palette GIF from a list of PIL images."""
    tmp = path + ".frames"
    os.makedirs(tmp, exist_ok=True)
    for k, im in enumerate(frames):
        im.save(os.path.join(tmp, f"{k:04d}.png"))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i",
                    os.path.join(tmp, "%04d.png"), "-vf",
                    "split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4",
                    path], check=True)
    for f in os.listdir(tmp):
        os.remove(os.path.join(tmp, f))
    os.rmdir(tmp)


def add_disc(mj, scene, pos, radius, rgba):
    """Flat disc on the floor (drawn on top of the scene)."""
    if scene.ngeom >= scene.maxgeom:
        return
    g = scene.geoms[scene.ngeom]
    mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_CYLINDER, np.array([radius, 0.002, 0.0]),
                    np.asarray(pos, float), np.eye(3).ravel(), np.asarray(rgba, np.float32))
    scene.ngeom += 1


def add_arrow(mj, scene, start, end, width, rgba):
    if scene.ngeom >= scene.maxgeom:
        return
    g = scene.geoms[scene.ngeom]
    mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                    np.asarray(rgba, np.float32))
    mj.mjv_connector(g, mj.mjtGeom.mjGEOM_ARROW, width, np.asarray(start, float),
                     np.asarray(end, float))
    scene.ngeom += 1
