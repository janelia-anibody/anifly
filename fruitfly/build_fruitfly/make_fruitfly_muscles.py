"""Step 3: Add muscle tendons and actuators to the model built by
`make_fruitfly.py`, producing the muscle-driven model variants."""

import copy
import os
from typing import Sequence

from absl import app
from absl import flags

from dm_control import mjcf
from lxml import etree
import numpy as np


BASE_DIR = os.path.dirname(os.path.dirname(__file__))
ASSET_DIR = os.path.join(BASE_DIR, 'assets')
INPUT_MODEL = os.path.join(ASSET_DIR, 'fruitfly.xml')  # Built by make_fruitfly.
FINAL_INCLUDE_PATH = os.path.join(ASSET_DIR, 'include')

# Output models, selected with --variants:
#   muscles: sites kept in "include" XML files (same layout as fruitfly.xml).
#   muscles-no-includes: same model, with all sites inline.
_VARIANTS = {
    'muscles': 'fruitfly-muscles.xml',
    'muscles-no-includes': 'fruitfly-muscles-no-includes.xml',
}
_VARIANTS_FLAG = flags.DEFINE_list(
    'variants', list(_VARIANTS),
    f'Models to write, any of: {", ".join(_VARIANTS)}.')


def resolve_includes(xml_path):
    """Returns an lxml root with `<include>` tags replaced by file contents."""
    root = etree.parse(xml_path).getroot()
    base_dir = os.path.dirname(xml_path)
    for include in root.findall('.//include'):
        included_root = etree.parse(
            os.path.join(base_dir, include.get('file'))).getroot()
        parent = include.getparent()
        index = list(parent).index(include)
        parent.remove(include)
        for i, child in enumerate(included_root):
            parent.insert(index + i, child)
    return root


def body_chain(body):
    """Returns `body` and its ancestor bodies, closest first."""
    chain = []
    while body.tag == 'body':
        chain.append(body)
        body = body.parent
    return chain


def muscle_region_dclass(muscle, side):
    """Returns the muscle region default class for a muscle name and side.

    `muscle` has no `mu_` prefix. The region classes (defined in
    make_fruitfly.py, nested under `muscle`) carry the tendon/actuator
    group for that region.
    """
    if muscle.startswith(('T1_', 'T2_', 'T3_')):
        return f'muscles_legs_{side}'
    if 'antenna' in muscle:
        return 'muscles_antenna'
    if 'proboscis' in muscle:
        return 'muscles_proboscis'
    return 'muscles_neck'


def clear_springref(element):
    """Recursively clears `springref` on every joint under `element`."""
    if element.tag == 'joint':
        element.springref = None
    for child in element.all_children():
        clear_springref(child)


def main(argv: Sequence[str]):

    if len(argv) > 1:
        raise app.UsageError('Too many command-line arguments.')

    variants = _VARIANTS_FLAG.value
    unknown = [v for v in variants if v not in _VARIANTS]
    if unknown:
        raise app.UsageError(
            f'Unknown variants {unknown}, choose from {list(_VARIANTS)}.')

    print('Load fly model, resolve "include"s.')
    xml_string = etree.tostring(resolve_includes(INPUT_MODEL))
    model = mjcf.from_xml_string(xml_string, model_dir=ASSET_DIR)

    print('Parse muscle marker ("mu_") sites into muscle paths.')
    # Each `mu_` site name is `<muscle_name(s)>^<kind>^<body>`; a muscle's full
    # path is its sites across all bodies, ordered org, p0..pN, ins. A site
    # shared by several muscles (comma-separated names) is used by each of
    # them. Muscles that share an "ins" site form a "bundle", coloured as one.
    muscle_paths = {}
    ins_bundles = []
    for site in model.find_all('site'):
        if not site.name.startswith('mu_'):
            continue
        muscles, kind, _ = site.name.split('^')
        side = 'left' if 'left' in site.name else 'right'
        if kind == 'org':
            order = -1
        elif kind == 'ins':
            order = 10**6
        else:
            order = int(kind[1:])
        tendon_names = []
        for muscle in muscles.split(','):
            # Names like `mu_proboscis_muscle_1_right` already carry the side.
            tendon_name = muscle if side in muscle else f'{muscle}_{side}'
            tendon_names.append(tendon_name)
            muscle_paths.setdefault(tendon_name, []).append((order, site))
        if kind == 'ins':
            ins_bundles.append(tuple(tendon_names))

    print('Assign one shared colour per bundle of co-inserting muscles.')
    # A bundle's tendon names carry a side suffix, so the left and right
    # copies of the same anatomical bundle are different tuples here; key
    # on the side-stripped names so both sides share one colour.
    rng = np.random.default_rng(12)
    canonical_rgba = {}
    bundle_rgba = {}
    # Sort by size, then by name: a set's own order changes between runs,
    # which would hand the same random colours to different bundles.
    for bundle in sorted(set(ins_bundles), key=lambda b: (-len(b), b)):
        canonical_key = tuple(sorted(
            name.replace('_left', '').replace('_right', '')
            for name in bundle))
        rgba = canonical_rgba.setdefault(canonical_key, (*rng.random(3), 1))
        for tendon_name in bundle:
            bundle_rgba.setdefault(tendon_name, rgba)

    print('Build muscle tendons and actuators.')
    # A muscle whose path lies entirely on one body has nothing to actuate;
    # skip it with a warning instead of building a degenerate zero-span tendon.
    built_tendons = []
    num_degenerate = 0
    for tendon_name in sorted(muscle_paths):
        path = sorted(muscle_paths[tendon_name], key=lambda item: item[0])
        orders = [order for order, _ in path]
        assert orders.count(-1) == 1 and orders.count(10**6) == 1, (
            f'{tendon_name}: expected exactly one org and one ins, '
            f'got {orders}.')
        assert len(set(orders)) == len(orders), (
            f'{tendon_name}: duplicate pulley order in {orders}.')
        segments = {s for _, site in path for s in ('T1', 'T2', 'T3')
                    if s in site.parent.name}
        assert len(segments) <= 1, (
            f'{tendon_name}: spans multiple leg segments {segments}.')
        bodies = {site.parent.name for _, site in path}
        if len(bodies) == 1:
            print(f'  WARNING: degenerate muscle, all sites on body '
                  f'"{next(iter(bodies))}": {tendon_name}. Skipping this muscle.')
            num_degenerate += 1
            continue
        side = 'left' if tendon_name.endswith('left') else 'right'
        dclass_name = muscle_region_dclass(tendon_name[len('mu_'):], side)
        tendon = model.tendon.add('spatial', name=tendon_name, dclass=dclass_name,
                                  rgba=bundle_rgba[tendon_name])
        for _, site in path:
            tendon.add('site', site=site)
        model.actuator.add('general', name=tendon_name, dclass=dclass_name,
                           tendon=tendon)
        built_tendons.append(tendon)
    print(f'  {len(built_tendons)} muscle tendons and actuators '
          f'({num_degenerate} degenerate, skipped).')

    print('Remove joint actuators replaced by muscles.')
    # A muscle spans the joints between the bodies of its sites, i.e. the
    # joints of all bodies below the sites' common ancestor.
    muscle_joints = set()
    for tendon in built_tendons:
        chains = [body_chain(ref.site.parent)
                  for ref in tendon.get_children('site')]
        common = set(chains[0]).intersection(*chains[1:])
        for chain in chains:
            for body in chain:
                if body in common:
                    break
                muscle_joints.update(body.get_children('joint'))

    def is_replaced(actuator):
        if actuator.tag != 'general' or actuator.name.startswith('mu_'):
            return False
        if actuator.joint is not None:
            return actuator.joint in muscle_joints
        if actuator.tendon is not None and actuator.tendon.tag == 'fixed':
            # E.g. the tarsus2 tendons, which couple tarsus2/3/4 and the claw.
            tendon_joints = [j.joint
                             for j in actuator.tendon.get_children('joint')]
            return all(j in muscle_joints for j in tendon_joints)
        return False

    replaced_actuators = [a for a in model.find_all('actuator')
                          if is_replaced(a)]
    # A fixed tendon left behind with no actuator (and no sensor) is inert, so
    # remove it along with the actuator it only existed to drive.
    replaced_tendons = [a.tendon for a in replaced_actuators
                        if a.tendon is not None and a.tendon.tag == 'fixed']
    for actuator in replaced_actuators:
        actuator.remove()
    for tendon in replaced_tendons:
        tendon.remove()
    print(f'  {len(replaced_actuators)} joint actuators removed '
          f'({len(replaced_tendons)} fixed tendons removed with them).')

    print('Retune leg joints for muscle actuation.')
    # Muscles (unlike the joint actuators they replace) don't bias the legs
    # into the resting "flight pose", so the springrefs that created that bias
    # are cleared. Stiffness/damping/group and the joint visual scale are
    # tuned for a muscle-driven leg rather than a joint-actuator-driven one.
    leg_default = model.find('default', 'leg')
    leg_default.joint.stiffness = 0.08
    leg_default.joint.damping = 0.01
    leg_default.joint.group = 1
    clear_springref(leg_default)
    model.visual.scale.jointlength = 1.0
    model.visual.scale.jointwidth = 0.02

    print('Recompile, verify no degenerate muscle actuators remain.')
    physics = mjcf.Physics.from_mjcf_model(model)
    for i, trntype in enumerate(physics.model.actuator_trntype):
        if trntype != 3:  # Tendon transmission.
            continue
        tendon_id = physics.model.actuator_trnid[i][0]
        tendon_name = physics.model.id2name(tendon_id, 'tendon')
        if not tendon_name.startswith('mu_'):
            continue
        adr = physics.model.tendon_adr[tendon_id]
        num = physics.model.tendon_num[tendon_id]
        wrap_types = physics.model.wrap_type[adr:adr + num]
        wrap_objids = physics.model.wrap_objid[adr:adr + num]
        if not all(wt == 3 for wt in wrap_types):  # Site waypoints only.
            continue
        body_ids = {physics.model.site_bodyid[sid] for sid in wrap_objids}
        assert len(body_ids) > 1, (
            f'Degenerate muscle tendon (all sites on one body): {tendon_name}')

    print('\nXML cleanup.')
    print('  Remove class="/" using lxml.')
    xml_string = model.to_xml_string(
        'float',
        precision=5,
        zero_threshold=1e-7,
        filename_with_hash=False,
    )
    root = etree.XML(xml_string, etree.XMLParser(remove_blank_text=True))
    default_elem = root.find('default')
    root.insert(3, default_elem[0])
    root.remove(default_elem)

    print('  Set compiler meshdir.')
    #  dm_control drops it on export so let's set it manually.
    root.find('compiler').set('meshdir', 'meshes')

    saved = []
    for variant in variants:
        print(f'\nWrite variant "{variant}".')
        vroot = copy.deepcopy(root)

        if variant != 'muscles-no-includes':

            print('  Move sites to separate "include" XML files.')

            # Collect sites for each body, then delete them from the model
            # tree and replace them with `include`s.
            bodies = {}
            for site in vroot.iter(tag='site'):
                parent = site.getparent()
                if parent.tag != 'body':
                    continue
                parent_name = parent.attrib.get('name')
                site_name = site.attrib['name']
                if ('mu_' not in site_name and
                    'br_' not in site_name and
                    'cs_' not in site_name and
                    'hp_' not in site_name and
                    not site_name.startswith(
                        ('chs_', 'jo_', 'ocellus_', 'eq_'))):
                    continue
                if parent_name not in bodies:
                    bodies[parent_name] = []
                    include = etree.Element(
                        'include',
                        attrib={'file': f'include/{parent_name}.xml'})
                    parent.insert(0, include)
                assert site_name not in bodies[parent_name]
                bodies[parent_name].append(site)
            for sites in bodies.values():
                for site in sites:
                    site.getparent().remove(site)

            # Write XML files to be included (identical for both variants).
            os.makedirs(FINAL_INCLUDE_PATH, exist_ok=True)
            for body_name, sites in bodies.items():
                _root = etree.Element('mujoco')
                for site in sites:
                    _root.append(site)
                include_path = os.path.join(
                    FINAL_INCLUDE_PATH, f'{body_name}.xml')
                with open(include_path, 'wb') as f:
                    f.write(etree.tostring(_root, pretty_print=True))

        print('  Get string from lxml.')
        xml_string = etree.tostring(vroot, pretty_print=True)
        xml_string = xml_string.replace(b' class="/"', b'')

        print('  Replace .msh with .obj.')
        xml_string = xml_string.replace(b'.msh', b'.obj')

        print('  Insert spaces between top level elements.')
        lines = xml_string.splitlines()
        newlines = []
        for line in lines:
            newlines.append(line)
            if line.startswith(b'  <'):
                if line.startswith(b'  </') or line.endswith(b'/>'):
                    newlines.append(b'')
        newlines.append(b'')
        xml_string = b'\n'.join(newlines)

        print(f'  Save {_VARIANTS[variant]} to file.')
        final_output_path = os.path.join(ASSET_DIR, _VARIANTS[variant])
        with open(final_output_path, 'wb') as f:
            f.write(xml_string)
        saved.append(final_output_path)

    print('\nSaved models:')
    for path in saved:
        print(f'  {path}')
    print('\nDone:)')


if __name__ == '__main__':
    app.run(main)
