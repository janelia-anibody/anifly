"""Step 1: Fuse fruitfly model after exporting it from Blender.

Usage:
    python fuse_fruitfly.py <fly_model.xml> [--overwrite]  # relative to assets/

Example:
    python fuse_fruitfly.py fruitfly_v2_4_rev4_hpcol_v12_sensors.xml --overwrite

<fly_model.xml> is the filename (relative to assets/) of the raw Blender-exported
fly model to fuse, e.g. fruitfly_v2_4_rev4_hpcol_v12_sensors.xml.
"""

import os
from datetime import datetime
from typing import Sequence

from absl import app
from absl import flags

from dm_control import mujoco
from lxml import etree


BASE_DIR = os.path.dirname(os.path.dirname(__file__))


ASSET_RELPATH = 'assets'
ASSET_DIR = os.path.join(BASE_DIR, 'build_fruitfly', ASSET_RELPATH)
FUSED_MODEL = os.path.join(ASSET_DIR, 'fruitfly_blender_fused.xml')


FLAGS = flags.FLAGS
flags.DEFINE_bool('overwrite', False,
                   'Overwrite an existing fused model, if present.')


def main(argv: Sequence[str]):
    if len(argv) < 2:
        raise app.UsageError(
            'Missing argument: filename (relative to assets/) of the raw '
            'Blender-exported fly model to fuse, e.g. '
            'fruitfly_v2_4_rev4_hpcol_v12_sensors.xml.')
    if len(argv) > 2:
        raise app.UsageError('Too many command-line arguments.')

    assert not os.path.exists(FUSED_MODEL) or FLAGS.overwrite, (
        f'{FUSED_MODEL} already exists. Pass --overwrite to force overwrite.')

    xml_fname = argv[1]
    fname = os.path.join(ASSET_DIR, xml_fname)
    timestamp = os.path.getmtime(fname)
    readable_time = datetime.fromtimestamp(timestamp).strftime('%Y-%m-%d %H:%M:%S')
    print('\nFusing fly model:')
    print(f'{fname}\n{xml_fname}   {readable_time}\n')

    print('Load base model.')
    with open(fname, 'r') as f:
        tree = etree.XML(f.read(), etree.XMLParser(remove_blank_text=True))

    print('Remove lights.')
    lights = tree.xpath('.//light')
    for light in lights:
        light.getparent().remove(light)

    print('Set fusestatic option, add meshdir.')
    compiler = tree.find('compiler')
    compiler.attrib['fusestatic'] = 'true'
    compiler.attrib['meshdir'] = ASSET_RELPATH
    del compiler.attrib['boundmass']
    del compiler.attrib['boundinertia']

    print('Add freejoint.')
    root = tree.find('worldbody').find('body')
    root.getchildren()[0].addprevious(etree.Element('freejoint'))

    print('Load physics, fuse.')
    physics = mujoco.Physics.from_xml_string(etree.tostring(tree, pretty_print=True))

    print('Save fused model.')
    mujoco.mj_saveLastXML(FUSED_MODEL, physics.model.ptr)

    print(f'\nSaved fused model as:\n{FUSED_MODEL}')
    print('Done:)')

if __name__ == '__main__':
    app.run(main)
