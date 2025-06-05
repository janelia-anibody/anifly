"""Script to add foreleg muscles to the fruitfly model."""

import numpy as np
from dm_control import mjcf

from mujoco_utils.mjcf_utils import mjcf2xml
from mujoco_utils.physics_utils import site_pos_in_body_frame
from mujoco_utils import quaternions


# Assume fixed directory structure for now.
fly_model_path = '../../fruitfly_v2/assets/fruitfly.xml'
blender_export_path = 'blender-exports/markers-T1/FLy2forelimbrig2_decimated2.xml'

output_filename = 'fruitfly-muscles-T1.xml'

tendon_pseudocolor = True
tendon_pseudocolor_symmetric = True
translucent_fly = False

main_separator = '^'
shared_marker_separator = ','


def transform_pos(pos, scale=0.1, pos_shift=None, rot_angle=-np.pi/2):
    """Map `pos` from blender model to mujoco model."""
    if pos_shift is None:
        # Default from matching alignment markers below (circular for now).
        pos_shift = (-1.44665403e-02, -3.69311915e-08, -1.34355601e-01)
    quat = np.array((np.cos(rot_angle/2), 0., 0, np.sin(rot_angle/2)))
    pos = quaternions.rotate_vec_with_quat(pos, quat)
    return pos * scale + pos_shift


# Remove these unnecessary blender suffix from body names.
blender_material_muscles = '_org_ins_pulleys'
blender_material_alignment = '_alignment_markers'

blender_to_mujoco_body_map = {
    'thorax': 'thorax',
    'coxa_T1_right': 'coxa_T1_right',
    'trochanter_T1_right': 'trochanter_T1_right',
    'femur_T1_right': 'femur_T1_right',
    'tibia_T1_right': 'tibia_T1_right',
    'tarsus_T1_1_right': 'tarsus1_T1_right',
    'tarsus_T1_2_right': 'tarsus2_T1_right',
    'tarsus_T1_3_right': 'tarsus3_T1_right',
    'tarsus_T1_4_right': 'tarsus4_T1_right',
    'tarsal_claw_T1_5_right': 'tarsal_claw_T1_right',
    'coxa_T1_left': 'coxa_T1_left',
    'trochanter_T1_left': 'trochanter_T1_left',
    'femur_T1_left': 'femur_T1_left',
    'tibia_T1_left': 'tibia_T1_left',
    'tarsus_T1_1_left': 'tarsus1_T1_left',
    'tarsus_T1_2_left': 'tarsus2_T1_left',
    'tarsus_T1_3_left': 'tarsus3_T1_left',
    'tarsus_T1_4_left': 'tarsus4_T1_left',
    'tarsal_claw_T1_5_left': 'tarsal_claw_T1_left',
}


print('Parse blender markers. Mirror right-side markers to left side.')

mjcf_markers = mjcf.from_path(blender_export_path)
parsed = {}
bundles = []
for geom in mjcf_markers.find_all('geom'):
    name = geom.name
    if 'alignment' in name:
        continue
    
    muscles, kind, body = name.split(main_separator)
    muscles = muscles.split(shared_marker_separator)
    if kind == 'ins':
        bundles.append([m + '_right' for m in muscles])  # Will also add '_left' below.
    
    assert body.endswith(blender_material_muscles)
    body = body[:-len(blender_material_muscles)]
    
    for muscle in muscles:
        muscle = muscle + '_right'
        if muscle not in parsed:
            parsed[muscle] = {}
        assert kind not in parsed[muscle]
        # Original (right side) marker.
        pos = geom.pos.copy()
        parsed[muscle][kind] = {'pos': pos, 'body': body}
        # Mirrored (left side) marker.
        muscle = muscle.replace('right', 'left')
        if muscle not in parsed:
            parsed[muscle] = {}
        pos = pos.copy()
        pos[0] *= -1  # After rotation this will be y-mirroring.
        parsed[muscle][kind] = {'pos': pos, 'body': body.replace('right', 'left')}

# Clean up tendon bundles.
shared = [bundle for bundle in bundles if len(bundle) > 1]
not_shared = []
collapsed = sum(shared, start=[])
for i in range(len(bundles)-1, -1, -1):
    if len(bundles[i]) > 1:
        continue
    if bundles[i][0] in collapsed:
        continue
    not_shared.append(bundles[i])
bundles = shared + not_shared
bundles = bundles + [[muscle.replace('right', 'left')
                      for muscle in muscles] for muscles in bundles]

alignment_markers = {}
for geom in mjcf_markers.find_all('geom'):
    name = geom.name
    if 'alignment' not in name:
        continue
    assert name not in alignment_markers
    alignment_markers[name] = geom.pos.copy()


print('Load fly model.')

mjcf_model = mjcf.from_path(fly_model_path)
physics = mjcf.Physics.from_mjcf_model(mjcf_model)


print('Align markers with fly body model.')

# Alignment targets from fly model.
# The order will be: T1L, T1R, T2L, T2R, T3L, T3R.
alignment_targets = []
for name in [f'tarsus1_T{i}_{side}' for i in [1, 2, 3] for side in ['left', 'right']]:
    alignment_targets.append(physics.named.data.site_xpos[name].copy())
alignment_targets = np.array(alignment_targets)

# Alignment targets from blender.
alignment_markers_blender = np.zeros((6, 3))
for marker in alignment_markers.keys():
    name = geom.name
    if 'tarsus' not in marker:
        continue
    if 'T1' in marker:
        i = 0
    elif 'T2' in marker:
        i = 2
    else:
        i = 4
    if 'right' in marker:
        i += 1
    alignment_markers_blender[i, :] = transform_pos(
        alignment_markers[marker], pos_shift=(0, 0, 0))  # Rotate only.

pos_shift = np.mean(alignment_targets-alignment_markers_blender, axis=0)
assert np.all(np.abs((alignment_targets - alignment_markers_blender) - pos_shift) < 2e-4)

assert len(parsed) == 48


print('Make muscle defaults.')

# Create muscle class defaults.
dclass = mjcf_model.default.add('default', dclass='muscle')
dclass.site.size = (0.0007,)
dclass.site.rgba = (0, 1, 0, 1)
dclass.site.group = 1
dclass.tendon.width = 0.00027
dclass.tendon.rgba = (1, 1, 1, 1)
# dclass.tendon.some_param = ... # TODO: figure out the other tendon params.
dclass.general.ctrlrange = (0, 1)  # Only positive ctrl now.
dclass.general.gainprm = (-70,)  # Minus sign. Positive ctrl means muscle contraction.
# dclass.general.some_param = ... # TODO: figure out the other actuator params.

# Create alignment class defaults.
dclass = dclass.add('default', dclass='alignment')
dclass.site.size = (0.003,)
dclass.site.rgba = (1, 0, 0, 0.3)
dclass.site.group = 4

# Update leg joint defaults.
dclass = mjcf_model.default.find('default', 'leg')
dclass.joint.stiffness = 0.08  # Originally was: 0.01
dclass.joint.damping = 0.01  # Originally was: 0.01
dclass.joint.group = 1

# Improve visual.
mjcf_model.visual.scale.jointlength = 1.0
mjcf_model.visual.scale.jointwidth = 0.02


print('Clear leg springrefs (and lose the flight pose).')

# Clear leg springrefs (and lose the flight pose).
def clear_springref(mjcf_element):
    """Traverse tree recursively and clear `springref`."""
    if not mjcf_element:
        return
    if mjcf_element.tag == 'joint':
        mjcf_element.springref = None
    for child in mjcf_element.all_children():
        clear_springref(child)

dclass = mjcf_model.default.find('default', 'leg')
clear_springref(dclass)


print('Remove the original T1 actuators and T1 fixed tendons.')

# Remove T1 actuators and fixed tendons.
for actuator in mjcf_model.find_all('actuator'):
    if 'T1' in actuator.name:
        actuator.remove()
for tendon in mjcf_model.find_all('tendon'):
    if 'tarsus2_T1' in tendon.name:
        tendon.remove()


print('Add tendon path sites to fly body.')

# Prepare optional pseudocolors for tendons and tendon sites.
pseudocolors = {}
for bundle in bundles:
    rgba = np.random.uniform(0, 1, size=4)
    rgba[3] = 1
    for muscle in bundle:
        if tendon_pseudocolor_symmetric:
            if 'right' in muscle:
                pseudocolors[muscle] = rgba
            else:  # Make left-side color same as right.
                pseudocolors[muscle] = pseudocolors[muscle.replace('left', 'right')]
        else:
            pseudocolors[muscle] = rgba

for muscle in parsed.keys():
    rgba = pseudocolors[muscle] if tendon_pseudocolor else None
    for kind in parsed[muscle].keys():
        pos = transform_pos(parsed[muscle][kind]['pos'], pos_shift=pos_shift)
        body_name = blender_to_mujoco_body_map[parsed[muscle][kind]['body']]
        local_pos = site_pos_in_body_frame(physics,
                                           body_name=body_name,
                                           site_xpos=pos)
        site_name = f'{muscle}_{kind}'
        body = mjcf_model.find('body', body_name)
        body.add('site',
                 name=site_name,
                 dclass='muscle',
                 pos=local_pos,
                 rgba=rgba)


print('Add alignment sites to fly body.')

# Add alignment markers.
for marker, pos in alignment_markers.items():
    assert marker.endswith(blender_material_alignment)
    marker = marker[:-len(blender_material_alignment)]
    pos = transform_pos(pos, pos_shift=pos_shift)
    mjcf_model.worldbody.add('site', name=marker, pos=pos, dclass='alignment')


print('Add spatial tendons and actuators.')
# Add spatial tendons.
for muscle in parsed.keys():

    rgba = pseudocolors[muscle] if tendon_pseudocolor else None
    tendon = mjcf_model.tendon.add('spatial',
                                   name=muscle,
                                   dclass='muscle',
                                   rgba=rgba)
    site_name = f'{muscle}_org'
    tendon.add('site', site=site_name)
    for i in range(len(parsed[muscle]) - 2):  # Loops only if there are pulleys.
        site_name = f'{muscle}_p{i}'
        tendon.add('site', site=site_name)
    site_name = f'{muscle}_ins'
    tendon.add('site', site=site_name)

    # Also try adding actuators while we're here.
    actuator = mjcf_model.actuator.add('general',
                                       name='_'+muscle,  # Add underscore for now.
                                       group=1 if 'right' in muscle else 2,  # For now.
                                       tendon=muscle,
                                       dclass='muscle')


if translucent_fly:
    print('Make fly model translucent.') 
    for geom in mjcf_model.find_all('geom'):
        if 'wing' in geom.name and 'inertial' in geom.name:
            continue
        geom.rgba = (1, 1, 1, 0.05)
    output_filename = output_filename.replace('.xml', '-translucent.xml')

print(f'\nSave new model XML file: {output_filename}\n')
mjcf2xml(mjcf_model, output_filename)

print('Done:)')
