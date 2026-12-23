"""
Tests for the MuJoCo models.
"""

import os
from functools import cache
from xml.etree import ElementTree

import mujoco as mj
import numpy as np
import pytest
from mujoco import MjData, MjModel  # type: ignore

# Empirical masses, milligrams.
_MASS = {"head": 0.15, "thorax": 0.34, "abdomen": 0.38, "leg": 0.0162, "wing": 0.008}

root_dir = os.path.dirname(os.path.dirname(__file__))
BASE_XML_PATH = os.path.join(root_dir, "assets/female-simple.xml")
XML_PATHS = [
    os.path.join(root_dir, "assets/female-simple.xml"),
    os.path.join(root_dir, "assets/female-full.xml"),
]
MUSCLE_XML_PATHS = [
    os.path.join(root_dir, "assets/female-full.xml"),
]
WORLD_XML_PATHS = [
    os.path.join(root_dir, "assets/world-with-female-simple.xml"),
    os.path.join(root_dir, "assets/world-with-female-full.xml"),
]
INCLUDE_DIR = os.path.join(root_dir, "assets/include")


def is_rel_close(a, b, rel_tol):
    return bool(abs(a - b) <= rel_tol * max(abs(a), abs(b)))


@pytest.mark.parametrize("xml_path", WORLD_XML_PATHS, ids=os.path.basename)
def test_compiles_and_steps(xml_path):
    model = MjModel.from_xml_path(str(xml_path))
    data = MjData(model)
    for _ in range(100):
        mj.mj_step(model, data)  # type: ignore
        data.ctrl[:] = np.random.uniform(-0.1, 0.1, model.nu)


@pytest.mark.parametrize("xml_path", XML_PATHS, ids=os.path.basename)
def test_masses_close_to_real(xml_path):
    """
    Check model body part masses are within 2% of empirical fly masses.
    """
    model = MjModel.from_xml_path(str(xml_path))

    model_mass = {}
    model_mass["thorax"] = model.body("thorax").mass[0]
    model_mass["head"] = model.body("head").subtreemass[0]
    model_mass["abdomen"] = model.body("abdomen").subtreemass[0]
    model_mass["wing"] = 0
    for wing in ["wing_left", "wing_right"]:
        model_mass["wing"] += model.body(wing).subtreemass[0] / 2
    model_mass["leg"] = 0
    for leg in [f"coxa_T{n}_{s}" for n in [1, 2, 3] for s in ["left", "right"]]:
        model_mass["leg"] += model.body(leg).subtreemass[0] / 6

    for k, m in _MASS.items():
        assert is_rel_close(m * 1e-3, model_mass[k], rel_tol=0.02)


@pytest.mark.parametrize("xml_path", XML_PATHS, ids=os.path.basename)
def test_no_same_body_tendons(xml_path):
    """
    Check no spatial tendon has all its waypoints on a single body.

    Such a tendon can never change length (none of its sites can move
    relative to each other), which produces a degenerate lengthrange and
    crashes stricter compile pipelines that force full lengthrange
    computation for every actuator.
    """
    model = MjModel.from_xml_path(str(xml_path))

    flagged = []
    for tendon_id in range(model.ntendon):
        adr = model.tendon_adr[tendon_id]
        num = model.tendon_num[tendon_id]
        wrap_types = model.wrap_type[adr : adr + num]
        if num < 2 or not all(wt == mj.mjtWrap.mjWRAP_SITE for wt in wrap_types):  # type: ignore
            continue  # Not a plain site-to-site spatial tendon.
        site_ids = model.wrap_objid[adr : adr + num]
        body_ids = {model.site_bodyid[sid] for sid in site_ids}
        if len(body_ids) == 1:
            body_name = model.body(next(iter(body_ids))).name
            flagged.append((tendon_id, model.tendon(tendon_id).name, body_name))

    assert not flagged, (
        f"{len(flagged)} tendon(s) have all waypoints on a single body: "
        + ", ".join(f'"{name}" (body "{body}")' for _, name, body in flagged)
    )


@pytest.mark.parametrize("xml_path", XML_PATHS, ids=os.path.basename)
def test_joint_range_matches_ctrlrange(xml_path):
    """
    Check position actuators' ctrlrange matches their joint's range.

    Only position actuators (biastype=affine, ctrl is a target angle) are
    checked. Torque actuators (biastype=none, e.g. wings) use ctrl in force
    units, not angle, so their ctrlrange isn't comparable to jnt_range.
    Tendon- and body-driven (adhesion) actuators are skipped too.
    """
    model = MjModel.from_xml_path(str(xml_path))

    mismatches = []
    for i in range(model.nu):
        if model.actuator_trntype[i] != mj.mjtTrn.mjTRN_JOINT:  # type: ignore
            continue
        if model.actuator_biastype[i] != mj.mjtBias.mjBIAS_AFFINE:  # type: ignore
            continue
        if not model.actuator_ctrllimited[i]:
            continue
        joint_id = model.actuator_trnid[i][0]
        if not model.jnt_limited[joint_id]:
            continue
        ctrlrange = model.actuator_ctrlrange[i]
        jnt_range = model.jnt_range[joint_id]
        if not np.allclose(ctrlrange, jnt_range):
            mismatches.append((
                model.actuator(i).name,
                model.joint(joint_id).name,
                tuple(ctrlrange),
                tuple(jnt_range),
            ))

    assert not mismatches, (
        f"{len(mismatches)} actuator(s) with ctrlrange != joint range: "
        + ", ".join(
            f'"{a}" (joint "{j}"): ctrlrange={c} vs range={r}'
            for a, j, c, r in mismatches
        )
    )


@pytest.mark.parametrize("xml_path", XML_PATHS, ids=os.path.basename)
def test_joint_pairs_are_symmetrized(xml_path):
    """
    Check each left/right joint pair moves its body part the same way.

    The model's left and right sides are mirror images of each other. In a
    correctly symmetrized model, nudging a joint and its contralateral
    counterpart by the same signed amount should move the body part they
    control in anatomically equivalent directions: e.g. if increasing a
    left tibia joint moves the leg backward, increasing the corresponding
    right tibia joint by the same amount should also move it backward, not
    forward. This perturbs each joint from qpos0 and compares the resulting
    displacement of the farthest downstream body in its kinematic subtree,
    reflected across the midline (y axis), to the same perturbation applied
    to its mirror-image joint.
    """
    model = MjModel.from_xml_path(str(xml_path))
    data = MjData(model)

    children = {b: [] for b in range(model.nbody)}
    for b in range(1, model.nbody):
        children[model.body_parentid[b]].append(b)

    def farthest_body(body_id):
        while children[body_id]:
            body_id = children[body_id][0]
        return body_id

    def com_positions(qpos):
        data.qpos[:] = qpos
        mj.mj_kinematics(model, data)  # type: ignore
        return data.xipos.copy()

    base_qpos = model.qpos0.copy()
    base_com = com_positions(base_qpos)

    eps = 1e-3
    reflect_y = np.array([1.0, -1.0, 1.0])
    names = [model.joint(i).name for i in range(model.njnt)]
    pairs = [
        (n, n[: -len("_left")] + "_right")
        for n in names
        if n.endswith("_left") and n[: -len("_left")] + "_right" in names
    ]

    mismatches = []
    for left_name, right_name in pairs:
        left_id = model.joint(left_name).id
        right_id = model.joint(right_name).id
        left_leaf = farthest_body(model.jnt_bodyid[left_id])
        right_leaf = farthest_body(model.jnt_bodyid[right_id])

        qpos = base_qpos.copy()
        qpos[model.jnt_qposadr[left_id]] += eps
        d_left = com_positions(qpos)[left_leaf] - base_com[left_leaf]

        qpos = base_qpos.copy()
        qpos[model.jnt_qposadr[right_id]] += eps
        d_right = com_positions(qpos)[right_leaf] - base_com[right_leaf]

        d_left_reflected = d_left * reflect_y
        norms = np.linalg.norm(d_left_reflected) * np.linalg.norm(d_right)
        if norms < 1e-12:
            continue  # Joint doesn't move its leaf body; nothing to check.
        cos_sim = np.dot(d_left_reflected, d_right) / norms
        if cos_sim < 0.99:
            mismatches.append((left_name, right_name, cos_sim))

    assert not mismatches, (
        f"{len(mismatches)} joint pair(s) not symmetrized (perturbing them "
        "does not move their body part in mirrored directions): "
        + ", ".join(f'"{l}"/"{r}" (cos={c:.3f})' for l, r, c in mismatches)
    )


@pytest.mark.parametrize("xml_path", XML_PATHS, ids=os.path.basename)
def test_joint_anchors_are_symmetrized(xml_path):
    """
    Check each left/right joint pair's anchor position is mirrored.

    Complements test_joint_pairs_are_symmetrized (which checks the net
    motion effect of a joint on downstream geometry) by directly checking
    the joint's own world-frame anchor position: in a correctly built
    model, this should be (approximately) a mirror image of its
    counterpart's across the midline (y axis). Rotation axes aren't
    checked here since mirrored axes don't guarantee mirrored motion (that
    also depends on the body's own mass/geometry distribution); motion is
    exactly what test_joint_pairs_are_symmetrized checks instead.
    """
    model = MjModel.from_xml_path(str(xml_path))
    data = MjData(model)
    mj.mj_kinematics(model, data)  # type: ignore

    reflect_y = np.array([1.0, -1.0, 1.0])
    names = [model.joint(i).name for i in range(model.njnt)]
    pairs = [
        (n, n[: -len("_left")] + "_right")
        for n in names
        if n.endswith("_left") and n[: -len("_left")] + "_right" in names
    ]

    mismatches = []
    for left_name, right_name in pairs:
        left_id = model.joint(left_name).id
        right_id = model.joint(right_name).id

        pos_err = np.linalg.norm(
            reflect_y * data.xanchor[left_id] - data.xanchor[right_id]
        )

        if pos_err > 1e-3:
            mismatches.append((left_name, right_name, pos_err))

    assert not mismatches, (
        f"{len(mismatches)} joint pair(s) with unsymmetrized anchors: "
        + ", ".join(f'"{l}"/"{r}" (anchor_err={p:.4f})' for l, r, p in mismatches)
    )


@pytest.mark.parametrize("xml_path", MUSCLE_XML_PATHS, ids=os.path.basename)
def test_muscle_sites_are_symmetrized(xml_path):
    """
    Check each left/right muscle marker site pair is a mirror image.

    Muscle marker sites are named `mu_<muscle>^<kind>^<body>`, with
    'left'/'right' appearing somewhere in the name. In a correctly built
    model, a site's world position should be a mirror image of its
    opposite-side counterpart's across the midline (y axis).
    """
    model = MjModel.from_xml_path(str(xml_path))
    data = MjData(model)
    mj.mj_kinematics(model, data)  # type: ignore

    reflect_y = np.array([1.0, -1.0, 1.0])
    mu_sites = [
        model.site(i).name
        for i in range(model.nsite)
        if model.site(i).name.startswith("mu_")
    ]
    site_set = set(mu_sites)

    mismatches = []
    for name in mu_sites:
        if "left" not in name:
            continue
        counterpart = name.replace("left", "right")
        if counterpart not in site_set:
            continue  # Missing counterpart is caught by the pairing test.
        left_pos = data.site_xpos[model.site(name).id]
        right_pos = data.site_xpos[model.site(counterpart).id]
        pos_err = np.linalg.norm(reflect_y * left_pos - right_pos)
        if pos_err > 1e-3:
            mismatches.append((name, counterpart, pos_err))

    assert not mismatches, (
        f"{len(mismatches)} muscle site pair(s) with unsymmetrized "
        "positions: "
        + ", ".join(f'"{l}"/"{r}" (pos_err={p:.4f})' for l, r, p in mismatches)
    )


@pytest.mark.parametrize("xml_path", MUSCLE_XML_PATHS, ids=os.path.basename)
def test_muscle_tendons_and_actuators_are_symmetrized(xml_path):
    """
    Check every left/right muscle tendon and actuator pair both exist.

    A muscle marker site's name encodes its side ('left'/'right'); in a
    correctly built model, every muscle should have produced both a
    tendon and an actuator for each side, not just one (e.g. a muscle
    skipped as degenerate on one side only would otherwise go unnoticed).
    """
    model = MjModel.from_xml_path(str(xml_path))
    tendon_names = {
        model.tendon(i).name
        for i in range(model.ntendon)
        if model.tendon(i).name.startswith("mu_")
    }
    actuator_names = {
        model.actuator(i).name
        for i in range(model.nu)
        if model.actuator(i).name.startswith("mu_")
    }

    mismatches = []
    for name in sorted(n for n in tendon_names | actuator_names if "left" in n):
        counterpart = name.replace("left", "right")
        for kind, names in (("tendon", tendon_names), ("actuator", actuator_names)):
            if (name in names) != (counterpart in names):
                present, missing = (
                    (name, counterpart) if name in names else (counterpart, name)
                )
                mismatches.append((kind, present, missing))

    assert not mismatches, (
        f"{len(mismatches)} unmirrored muscle element(s): "
        + ", ".join(
            f'{kind} "{present}" has no counterpart "{missing}"'
            for kind, present, missing in mismatches
        )
    )


# Per-site model fields compared by test_sites_match_base_model.
_SITE_FIELDS = (
    "site_pos",
    "site_quat",
    "site_size",
    "site_type",
    "site_group",
    "site_rgba",
)


@cache
def _load_sites(xml_path):
    """
    Returns the ordered site names and per-site properties of a model.
    """
    model = MjModel.from_xml_path(str(xml_path))
    names = [model.site(i).name for i in range(model.nsite)]
    assert len(set(names)) == len(names), (
        f"{os.path.basename(xml_path)}: site names are not unique."
    )
    props = {}
    for i, name in enumerate(names):
        props[name] = {field: getattr(model, field)[i].copy() for field in _SITE_FIELDS}
        props[name]["body"] = model.body(model.site_bodyid[i]).name
    return names, props


def _preview(names, limit=10):
    """
    Returns a short, sorted, comma-separated preview of `names`.
    """
    names = sorted(names)
    preview = ", ".join(f'"{name}"' for name in names[:limit])
    if len(names) > limit:
        preview += f", ... ({len(names) - limit} more)"
    return preview


@pytest.mark.parametrize("xml_path", MUSCLE_XML_PATHS, ids=os.path.basename)
def test_sites_match_base_model(xml_path):
    """
    Check that the full model has the sites of the simple model plus muscle sites.

    The full model differs from the simple model only by the muscle marker
    ("mu_") sites, tendons and actuators. So the simple model should have no
    "mu_" sites, and the other sites of the full model should be exactly those
    of the simple model: the same names in the same order, on the same bodies,
    with the same position, orientation, size, type, group and colour. This
    catches e.g. a kind of site that one build script writes to the shared
    "include" files and the other one keeps inline.
    """
    base_name = os.path.basename(BASE_XML_PATH)
    base_names, base_props = _load_sites(BASE_XML_PATH)
    names, props = _load_sites(xml_path)

    base_mu_sites = [n for n in base_names if n.startswith("mu_")]
    assert not base_mu_sites, (
        f"{base_name} has {len(base_mu_sites)} muscle site(s): "
        f"{_preview(base_mu_sites)}."
    )

    # Set the muscle sites aside: only the full model has them.
    names = [n for n in names if not n.startswith("mu_")]

    missing = set(base_names) - set(names)
    extra = set(names) - set(base_names)
    assert not missing and not extra, (
        f"Non-muscle sites differ from {base_name}: "
        f"{len(missing)} missing ({_preview(missing)}), "
        f"{len(extra)} extra ({_preview(extra)})."
    )

    reordered = [n for n, b in zip(names, base_names) if n != b]
    assert not reordered, (
        f"Same non-muscle sites as {base_name} but in a different order, "
        f"{len(reordered)} position(s) differ, first at site "
        f'"{reordered[0]}".'
    )

    mismatches = []
    for name in base_names:
        fields = [
            field
            for field, value in base_props[name].items()
            if not np.array_equal(value, props[name][field])
        ]
        if fields:
            mismatches.append(f'"{name}" ({", ".join(fields)})')
    assert not mismatches, (
        f"{len(mismatches)} site(s) differ from {base_name}: "
        + ", ".join(mismatches[:10])
        + (", ..." if len(mismatches) > 10 else "")
    )


def test_no_stray_include_files():
    """
    Check every "include" XML file is referenced by a model.

    A file in the "include" directory that no model `<include>`s is left over
    from an earlier build, e.g. for a body that no longer has any sites kept in
    "include" files.
    """
    referenced = set()
    for xml_path in XML_PATHS:
        model_dir = os.path.dirname(xml_path)
        for include in ElementTree.parse(xml_path).iter("include"):
            referenced.add(
                os.path.normpath(os.path.join(model_dir, include.attrib["file"]))
            )

    on_disk = {
        os.path.normpath(os.path.join(INCLUDE_DIR, fname))
        for fname in os.listdir(INCLUDE_DIR)
        if fname.endswith(".xml")
    }
    stray = {os.path.basename(path) for path in on_disk - referenced}
    assert not stray, (
        f'{len(stray)} stray "include" file(s), not referenced by any model: '
        f"{_preview(stray)}."
    )
