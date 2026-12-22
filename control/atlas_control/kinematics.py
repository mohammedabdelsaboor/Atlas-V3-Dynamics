"""Forward kinematics, frame Jacobians and the centre of mass (Pinocchio).

Jacobians are expressed LOCAL_WORLD_ALIGNED: the twist of the frame origin in
world axes, so a 6 x nv Jacobian J gives [v; w] = J v for the generalized
velocity v of the floating-base model.
"""
import numpy as np

from .model import SOLE_HALF, SOLES


def frame_placement(atlas, q, frame):
    """World placement (pin.SE3) of a frame at configuration q."""
    pin = atlas.pin
    pin.forwardKinematics(atlas.model, atlas.data, q)
    return pin.updateFramePlacement(atlas.model, atlas.data,
                                    atlas.model.getFrameId(frame)).copy()


def frame_jacobian(atlas, q, frame):
    """6 x nv frame Jacobian, LOCAL_WORLD_ALIGNED."""
    pin = atlas.pin
    return pin.computeFrameJacobian(atlas.model, atlas.data, q, atlas.model.getFrameId(frame),
                                    pin.ReferenceFrame.LOCAL_WORLD_ALIGNED).copy()


def com(atlas, q, v=None):
    """Centre of mass position, or (position, velocity) when v is given."""
    pin = atlas.pin
    if v is None:
        return pin.centerOfMass(atlas.model, atlas.data, q).copy()
    pin.centerOfMass(atlas.model, atlas.data, q, v)
    return atlas.data.com[0].copy(), atlas.data.vcom[0].copy()


def com_jacobian(atlas, q):
    """3 x nv Jacobian of the centre of mass."""
    return atlas.pin.jacobianCenterOfMass(atlas.model, atlas.data, q).copy()


def sole_corners(atlas, q, soles=SOLES):
    """World xy of the four corners of each sole: the support-polygon vertices."""
    pin = atlas.pin
    pin.forwardKinematics(atlas.model, atlas.data, q)
    pin.updateFramePlacements(atlas.model, atlas.data)
    pts = []
    for s in soles:
        M = atlas.data.oMf[atlas.model.getFrameId(s)]
        for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
            pts.append(M.act(np.array([sx * SOLE_HALF[0], sy * SOLE_HALF[1], 0.0]))[:2])
    return np.array(pts)
