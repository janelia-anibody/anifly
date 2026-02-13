"""Transform a standard MuJoCo fruitfly spec into an MJX-compatible one.

Applies the changes documented in mjx/README.md:
1. Disable all collisions (contype=0, conaffinity=0) except labrum and
   tarsal claw geoms, and set condim=3 (MJX doesn't support condim=1).
2. Disable elliptical fluid model on wing geoms (MJX uses inertial model).
3. Remove all adhesion actuators (unsupported in MJX).
"""

from mujoco import MjSpec


def to_mjx(spec: MjSpec) -> MjSpec:
    _spec = spec.copy()

    # 1. Collision handling: disable globally, keep labrum & claws.
    for geom in _spec.geoms:
        if geom.contype == 0:
            continue
        is_adhesion = "labrum" in geom.name or "tarsal_claw" in geom.name
        if is_adhesion:
            # Keep collisions, just fix condim for MJX compatibility.
            geom.condim = 3
        else:
            geom.contype = 0
            geom.conaffinity = 0
            geom.condim = 3

    # 2. Disable elliptical fluid model (MJX doesn't support it).
    for geom in _spec.geoms:
        if "fluid" in geom.name:
            geom.fluid_ellipsoid = 0.0

    # 3. Remove all adhesion actuators.
    for actuator in list(_spec.actuators):
        if actuator.name.startswith("adhere_"):
            _spec.delete(actuator)

    return _spec
