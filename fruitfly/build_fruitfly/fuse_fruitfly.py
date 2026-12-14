"""Step 1: Fuse fruitfly model after exporting it from Blender.

Usage:
    python fuse_fruitfly.py <fly_model.xml> [--overwrite]

Example:
    python fuse_fruitfly.py assets/fruitfly_v2_4_rev4_hpcol_v12_sensors.xml \
        --overwrite

<fly_model.xml> is the path to the raw Blender-exported fly model to fuse,
e.g. assets/fruitfly_v2_4_rev4_hpcol_v12_sensors.xml.
"""

import importlib.metadata
import os
from datetime import datetime
from typing import Sequence

from absl import app
from absl import flags

from dm_control import mujoco
from lxml import etree
import numpy as np


BASE_DIR = os.path.dirname(os.path.dirname(__file__))


ASSET_RELPATH = 'assets'
ASSET_DIR = os.path.join(BASE_DIR, 'build_fruitfly', ASSET_RELPATH)
FUSED_MODEL = os.path.join(ASSET_DIR, 'fruitfly_blender_fused.xml')

# Required for models with spatial (muscle) tendons: before MuJoCo 3.16,
# fusestatic leaves spatial tendons pointing at the wrong sites.
MIN_MUJOCO_TENDONS = (3, 17)
MIN_DM_CONTROL_TENDONS = (1, 0, 50)


FLAGS = flags.FLAGS
flags.DEFINE_bool('overwrite', False,
                  'Overwrite an existing fused model, if present.')


def version_tuple(package):
    """Returns the installed version of package as a tuple of ints."""
    version = importlib.metadata.version(package)
    return tuple(int(part) for part in version.split('.') if part.isdigit())


# Utility functions (quaternions are (w, x, y, z)):
def mul_quat(quat_a, quat_b):
    """Returns quat_a * quat_b."""
    wa, xa, ya, za = quat_a
    wb, xb, yb, zb = quat_b
    return np.array((wa*wb - xa*xb - ya*yb - za*zb,
                     wa*xb + xa*wb + ya*zb - za*yb,
                     wa*yb - xa*zb + ya*wb + za*xb,
                     wa*zb + xa*yb - ya*xb + za*wb))


def rot_vec_quat(vec, quat):
    """Rotates vec by quat."""
    quat = quat / np.linalg.norm(quat)
    vec_quat = np.concatenate(([0.], vec))
    conj = quat * np.array((1., -1, -1, -1))
    return mul_quat(mul_quat(quat, vec_quat), conj)[1:]


def get_vec(element, attr, default):
    if attr not in element.attrib:
        return np.array(default, dtype=float)
    return np.array([float(v) for v in element.attrib[attr].split()])


def set_vec(element, attr, vec):
    element.attrib[attr] = ' '.join(f'{v:.9g}' for v in vec)


def flatten_frames(tree):
    """Removes <frame> elements, folding their transform into their children.

    Since MuJoCo 3.16, fusestatic turns each fused body into a <frame> in its
    parent, which dm_control's mjcf parser cannot read. Older versions write no
    frames, so this does nothing there.
    """
    # Reverse document order: nested frames are flattened before their parents.
    for frame in reversed(tree.xpath('//frame')):
        assert set(frame.attrib) <= {'pos', 'quat'}, frame.attrib
        frame_pos = get_vec(frame, 'pos', (0, 0, 0))
        frame_quat = get_vec(frame, 'quat', (1, 0, 0, 0))
        parent = frame.getparent()
        index = parent.index(frame)
        for child in list(frame):
            if child.tag is etree.Comment:
                continue
            assert not ({'euler', 'axisangle', 'xyaxes', 'zaxis', 'fromto'}
                        & set(child.attrib)), (child.tag, child.attrib)
            pos = get_vec(child, 'pos', (0, 0, 0))
            set_vec(child, 'pos', frame_pos + rot_vec_quat(pos, frame_quat))
            quat = get_vec(child, 'quat', (1, 0, 0, 0))
            set_vec(child, 'quat', mul_quat(frame_quat, quat))
            parent.insert(index, child)
            index += 1
        parent.remove(frame)
    return tree


def main(argv: Sequence[str]):
    if len(argv) < 2:
        raise app.UsageError(
            'Missing argument: path to the raw Blender-exported fly model '
            'to fuse, e.g. assets/fruitfly_v2_4_rev4_hpcol_v12_sensors.xml.')
    if len(argv) > 2:
        raise app.UsageError('Too many command-line arguments.')

    assert not os.path.exists(FUSED_MODEL) or FLAGS.overwrite, (
        f'{FUSED_MODEL} already exists. Pass --overwrite to force overwrite.')

    fname = argv[1]
    timestamp = os.path.getmtime(fname)
    readable_time = datetime.fromtimestamp(timestamp).strftime(
        '%Y-%m-%d %H:%M:%S')
    print('\nFusing fly model:')
    print(f'{fname}   {readable_time}\n')

    print('Load base model.')
    with open(fname, 'r') as f:
        tree = etree.XML(f.read(), etree.XMLParser(remove_blank_text=True))

    num_spatial = len(tree.xpath('//tendon/spatial'))
    if num_spatial:
        mujoco_version = version_tuple('mujoco')
        dm_control_version = version_tuple('dm_control')
        if (mujoco_version < MIN_MUJOCO_TENDONS or
                dm_control_version < MIN_DM_CONTROL_TENDONS):
            raise RuntimeError(
                f'The model has {num_spatial} spatial (muscle) tendons. Fusing '
                f'them requires MuJoCo >= '
                f'{".".join(map(str, MIN_MUJOCO_TENDONS))} with dm_control >= '
                f'{".".join(map(str, MIN_DM_CONTROL_TENDONS))} (found MuJoCo '
                f'{importlib.metadata.version("mujoco")}, dm_control '
                f'{importlib.metadata.version("dm_control")}): older MuJoCo '
                f'versions leave spatial tendons pointing at the wrong sites '
                f'after fusestatic.')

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

    print('Flatten <frame> elements.')
    with open(FUSED_MODEL, 'r') as f:
        fused_tree = etree.XML(f.read(), etree.XMLParser(remove_blank_text=True))
    num_frames = len(fused_tree.xpath('//frame'))
    flatten_frames(fused_tree)
    with open(FUSED_MODEL, 'wb') as f:
        f.write(etree.tostring(fused_tree, pretty_print=True))
    print(f'  {num_frames} frames flattened.')

    print(f'\nSaved fused model as:\n{FUSED_MODEL}')
    print('Done:)')

if __name__ == '__main__':
    app.run(main)
