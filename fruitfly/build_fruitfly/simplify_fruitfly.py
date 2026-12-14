"""Strip include-based site clutter and hairplate geoms from an advanced
fruitfly model.

First-pass simplification towards the v1 model:
  1. Removes every <include file="..."/> element (bristle, hairplate,
     camp_sens, and muscle-attachment sites, all declared as per-body
     include files) from the input MuJoCo XML.
  2. Removes every hairplate collision geom (name starting with "hp_") and
     its matching <contact><pair> entry.
  3. Removes every hairplate-patch highlight geom (material CHP3, CHP4,
     CHP8, TrHP5, TrHP6, TrHP7, or TbHP).
  4. Removes every hairplate collider geom (name starting with "hpcol_"),
     the geom2 target of the pairs removed in step 2.
  5. Removes the neck mechanism geoms (class "neck": cervical sclerite,
     BRIDGE, lateral/medial struts; decorative, not in v1).
  6. Removes any <mesh> or <material> asset left unreferenced as a result
     of the above.
  7. Removes any <default> class left unused (directly or via descendants)
     as a result of the above.
The skeletal structure -- bodies, joints, remaining geoms, actuators,
tendons, sensors -- lives directly in the input file and is left untouched.

Usage:
    python simplify_fruitfly.py <input_xml_path> [--overwrite]

The result is saved as fruitfly-simple.xml next to the input file.
"""

import os
from typing import Sequence

from absl import app
from absl import flags
from lxml import etree


FLAGS = flags.FLAGS
flags.DEFINE_bool('overwrite', False,
                  'Overwrite an existing output file, if present.')


def main(argv: Sequence[str]):
    if len(argv) < 2:
        raise app.UsageError('Missing argument: path to input fruitfly.xml.')
    if len(argv) > 2:
        raise app.UsageError('Too many command-line arguments.')

    input_path = argv[1]
    output_path = os.path.join(os.path.dirname(input_path), 'fruitfly-simple.xml')

    assert not os.path.exists(output_path) or FLAGS.overwrite, (
        f'{output_path} already exists. Pass --overwrite to force overwrite.')

    print('Load fly model.')
    parser = etree.XMLParser(remove_blank_text=True)
    tree = etree.parse(input_path, parser)
    root = tree.getroot()

    print('Remove <include> elements.')
    includes = root.findall('.//include')
    for include in includes:
        include.getparent().remove(include)

    print('Remove hairplate ("hp_") geoms.')
    hp_geoms = [g for g in root.findall('.//geom')
                if (g.get('name') or '').startswith('hp_')]
    hp_names = {g.get('name') for g in hp_geoms}
    for geom in hp_geoms:
        geom.getparent().remove(geom)

    print('Remove matching <contact><pair> entries.')
    hp_pairs = [p for p in root.findall('.//pair')
                if p.get('geom1') in hp_names or p.get('geom2') in hp_names]
    for pair in hp_pairs:
        pair.getparent().remove(pair)

    print('Remove hairplate-patch highlight geoms.')
    patch_materials = {'CHP3', 'CHP4', 'CHP8', 'TrHP5', 'TrHP6', 'TrHP7', 'TbHP'}
    patch_geoms = [g for g in root.findall('.//geom')
                   if g.get('material') in patch_materials]
    for geom in patch_geoms:
        geom.getparent().remove(geom)

    print('Remove hairplate collider ("hpcol_") geoms.')
    hpcol_geoms = [g for g in root.findall('.//geom')
                   if (g.get('name') or '').startswith('hpcol_')]
    for geom in hpcol_geoms:
        geom.getparent().remove(geom)

    print('Remove neck mechanism geoms.')
    neck_geoms = [g for g in root.findall('.//geom') if g.get('class') == 'neck']
    for geom in neck_geoms:
        geom.getparent().remove(geom)

    print('Remove now-unreferenced <mesh> asset entries.')
    used_meshes = {g.get('mesh') for g in root.findall('.//geom') if g.get('mesh')}
    unused_meshes = [m for m in root.findall('.//asset/mesh')
                     if m.get('name') not in used_meshes]
    for mesh in unused_meshes:
        mesh.getparent().remove(mesh)

    print('Remove now-unreferenced <material> asset entries.')
    # Materials are often applied via class inheritance (e.g. a <default>
    # class sets material="blue" and instances never set it directly), so
    # "used" must be checked across every element, not just geom/site
    # instances, unlike the mesh check above.
    used_materials = {el.get('material') for el in root.iter() if el.get('material')}
    unused_materials = [m for m in root.findall('.//asset/material')
                         if m.get('name') not in used_materials]
    for material in unused_materials:
        material.getparent().remove(material)

    print('Remove dead <default> classes.')
    # A default class is "live" if some non-default element directly uses it
    # (class=/childclass=), or if any of its nested child classes is live
    # (nested defaults inherit from their parent, so a live child keeps its
    # whole ancestor chain alive). Dead classes are pruned top-down: a class
    # found dead can never have a live descendant, by that same definition,
    # so removing its <default> element is safe and takes its subtree with
    # it.
    referenced_classes = {
        el.get(attr) for el in root.iter() if el.tag != 'default'
        for attr in ('class', 'childclass') if el.get(attr)
    }

    def is_live(default_el):
        return (default_el.get('class') in referenced_classes
                or any(is_live(child) for child in default_el.findall('default')))

    def prune_dead_defaults(default_el):
        for child in list(default_el.findall('default')):
            if is_live(child):
                prune_dead_defaults(child)
            else:
                default_el.remove(child)

    prune_dead_defaults(root.find('default'))

    print('Insert spaces between top level elements.')
    xml_string = etree.tostring(tree, pretty_print=True)
    lines = xml_string.splitlines()
    newlines = []
    for line in lines:
        newlines.append(line)
        if line.startswith(b'  <'):
            if line.startswith(b'  </') or line.endswith(b'/>'):
                newlines.append(b'')
    newlines.append(b'')
    xml_string = b'\n'.join(newlines)

    print('Save simplified model.')
    with open(output_path, 'wb') as f:
        f.write(xml_string)

    print(f'Done:)\nSimplified model saved to:\n{output_path}')


if __name__ == '__main__':
    app.run(main)
