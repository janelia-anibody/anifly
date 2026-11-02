"""pytests for fruitfly."""

import os
import numpy as np
import pytest

import mujoco
from dm_control import mjcf


# Empirical masses, milligrams.
_MASS = {
    'head': 0.15,
    'thorax': 0.34,
    'abdomen': 0.38,
    'leg': 0.0162,
    'wing': 0.008
}

root_dir = os.path.dirname(os.path.dirname(__file__))
XML_PATHS = [
    os.path.join(root_dir, 'fruitfly/assets/fruitfly.xml'),
    os.path.join(root_dir, 'fruitfly/assets/fruitfly-muscles.xml'),
    os.path.join(root_dir, 'fruitfly/assets/fruitfly-muscles-no-includes.xml'),
]


def is_rel_close(a, b, rel_tol):
    return bool(abs((a - b)) <= rel_tol * max(abs(a), abs(b)))


@pytest.mark.parametrize('xml_path', XML_PATHS, ids=os.path.basename)
def test_compiles_and_steps(xml_path):
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    for _ in range(100):
        mujoco.mj_step(model, data)
        data.ctrl[:] = np.random.uniform(-0.1, 0.1, model.nu)


@pytest.mark.parametrize('xml_path', XML_PATHS, ids=os.path.basename)
def test_masses_close_to_real(xml_path):
    """Check model body part masses are within 2% of empirical fly masses."""

    physics = mjcf.Physics.from_xml_path(xml_path)

    model_mass = {}
    model_mass['thorax'] = physics.named.model.body_mass['thorax']
    model_mass['head'] = physics.named.model.body_subtreemass['head']
    model_mass['abdomen'] = physics.named.model.body_subtreemass['abdomen']
    model_mass['wing'] = 0
    for wing in ['wing_left', 'wing_right']:
        model_mass['wing'] += physics.named.model.body_subtreemass[wing] / 2
    model_mass['leg'] = 0
    for leg in [f'coxa_T{n}_{s}' for n in [1, 2, 3] for s in ['left', 'right']]:
        model_mass['leg'] += physics.named.model.body_subtreemass[leg] / 6

    for k in _MASS.keys():
        assert is_rel_close(_MASS[k] * 1e-3, model_mass[k], rel_tol=0.02)


@pytest.mark.parametrize('xml_path', XML_PATHS, ids=os.path.basename)
def test_no_same_body_tendons(xml_path):
    """Check no spatial tendon has all its waypoints on a single body.

    Such a tendon can never change length (none of its sites can move
    relative to each other), which produces a degenerate lengthrange and
    crashes stricter compile pipelines that force full lengthrange
    computation for every actuator.
    """
    model = mujoco.MjModel.from_xml_path(str(xml_path))

    flagged = []
    for tendon_id in range(model.ntendon):
        adr = model.tendon_adr[tendon_id]
        num = model.tendon_num[tendon_id]
        wrap_types = model.wrap_type[adr:adr + num]
        if num < 2 or not all(wt == mujoco.mjtWrap.mjWRAP_SITE for wt in wrap_types):
            continue  # Not a plain site-to-site spatial tendon.
        site_ids = model.wrap_objid[adr:adr + num]
        body_ids = {model.site_bodyid[sid] for sid in site_ids}
        if len(body_ids) == 1:
            body_name = model.body(next(iter(body_ids))).name
            flagged.append((tendon_id, model.tendon(tendon_id).name, body_name))

    assert not flagged, (
        f'{len(flagged)} tendon(s) have all waypoints on a single body: '
        + ', '.join(f'"{name}" (body "{body}")' for _, name, body in flagged)
    )


def test_joint_range_matches_ctrlrange():
    """Check position actuators' ctrlrange matches their joint's range.

    Only position actuators (biastype=affine, ctrl is a target angle) are
    checked. Torque actuators (biastype=none, e.g. wings) use ctrl in force
    units, not angle, so their ctrlrange isn't comparable to jnt_range.
    Tendon- and body-driven (adhesion) actuators are skipped too.
    """
    xml_path = os.path.join(root_dir, 'fruitfly/assets/fruitfly.xml')
    model = mujoco.MjModel.from_xml_path(str(xml_path))

    mismatches = []
    for i in range(model.nu):
        if model.actuator_trntype[i] != mujoco.mjtTrn.mjTRN_JOINT:
            continue
        if model.actuator_biastype[i] != mujoco.mjtBias.mjBIAS_AFFINE:
            continue
        if not model.actuator_ctrllimited[i]:
            continue
        joint_id = model.actuator_trnid[i][0]
        if not model.jnt_limited[joint_id]:
            continue
        ctrlrange = model.actuator_ctrlrange[i]
        jnt_range = model.jnt_range[joint_id]
        if not np.allclose(ctrlrange, jnt_range):
            mismatches.append((model.actuator(i).name, model.joint(joint_id).name,
                                tuple(ctrlrange), tuple(jnt_range)))

    assert not mismatches, (
        f'{len(mismatches)} actuator(s) with ctrlrange != joint range: '
        + ', '.join(
            f'"{a}" (joint "{j}"): ctrlrange={c} vs range={r}'
            for a, j, c, r in mismatches
        )
    )

