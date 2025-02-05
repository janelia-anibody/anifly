"""Step 1 after exporing model from Blender: Fuse fruitfly model."""

import os
from typing import Sequence

from absl import app

from dm_control import mujoco
from lxml import etree


ASSET_RELPATH = 'assets'
ASSET_DIR = os.path.join(os.path.dirname(__file__), ASSET_RELPATH)
FLY_MODEL = 'fruitfly_blender_raw'  # Raw model as exported from Blender.
FUSED_MODEL = os.path.join(ASSET_DIR, 'fruitfly_blender_fused.xml')


def main(argv: Sequence[str]):
    if len(argv) > 1:
        raise app.UsageError('Too many command-line arguments.')

    print('Load base model.')
    with open(os.path.join(ASSET_DIR, FLY_MODEL), 'r') as f:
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
    physics = mujoco.Physics.from_xml_string(
        etree.tostring(tree, pretty_print=True))

    print('Save fused model.')
    mujoco.mj_saveLastXML(FUSED_MODEL, physics.model.ptr)

    print('Done:)')

if __name__ == '__main__':
    app.run(main)
