"""atlas_control — model-based & learned control for Atlas v3.

Build order follows docs/CONTROL_ROADMAP.md:
  Phase 1  kinematics.py  dynamics.py  ik.py  contacts.py
  Phase 2  lipm.py        dynamics.centroidal_momentum
  Phase 3  mpc.py         wbc.py
  Phase 4+ rl/            (added later)
"""
from .model import AtlasModel  # noqa: F401
