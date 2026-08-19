# Changelog
All notable changes to this project will be documented here.

<a id="v2.1"></a>
## v2.1
- Pre-process `include`s (only relevant to mjcf).
- Increase abdomen `gainprm` and joint stiffness to prevent abdomen from hanging low.
- Update collision exclusion to account for new trochanter bodies.
- Factor out weightless geoms into a separate default class and a separate visualization group.
- Adjust leg, head density to match empirical mass better.
- For improved human readability, can split fly model into several XML files: one main high-level file that includes multiple files with “clutter” (muscle sites, bristle sites, etc.)
- Two versions of the fly are generated: with and without muscles. The version with the muscles also uses hi-def exoskeleton meshes for the thorax, head, legs and wings (hi-def abdomen might be added in the future). Sites to route muscles (`mu_` markers) are present in both flies.
- Can generate several fly versions of different complexity (for example, with/without bristle markers, with/without bristle meshes, etc).
- Muscles
  - Add all leg muscles (120 real muscles modeled as 172 individual mujoco tendons).
  - Add 14 antenna muscles (7 mujoco tendons for each antenna).
  - One real muscle can be represented by more than one mujoco tendon, so can group and control multiple mujoco tendons as one.
  - Rework pipeline to add muscles. Fly body and muscle markers are exported from blender as one.
- Sensor mapping
  - Bristle sites, right side thorax, head, antenna and legs (as `br_` markers).
  - Hair plates sites, right side legs (as `hp_` markers).
  - Campaniform sensilla, right side legs (as `cs_` markers).
  - Bristles, hair plates and campaniforms joined with the corresponding legs meshes. Note: that will increase the number of meshes exported to MuJoCo, since the exporter treats every material as a separate mesh. Two versions of the Blender model exist, one with bristles on the right side only, one with symmetrized bristles.
- Changes to the rig (armature)
  - Abdomen bones rolled to align the X-axis with the horizontal, and moved to align them with the midline.
  - Thorax bone rolled to align  the X-axis with the horizontal.
  - Haustellum and labrum bones rolled.
- Changes to the meshes
  - New antenna meshes. The antennae are positioned in a more natural position (more forward-pointing and inward-rotated).
  - New, better quality T2 coxa mesh (shouldn't require the corresponding collision body/geom adjustment).
  - Symmetrized 1st abdominal segment mesh (shouldn't require the corresponding collision body/geom adjustment)
  - Small change to the wing membrane. It fixed weird reflections when smooth shader applied.
  - Small/cosmetic changes to the thorax (shouldn't require the corresponding collision bodygeom adjustment).
- Re-fit collision geoms: legs, antennae, labrums, abdomen_3.
- Properly de-duplicate mesh vertices and faces during raw blender-to-mujoco export.

<a id="v2.0"></a>
## v2.0 (2025-10-27)
- Meshes extracted from higher-magnification confocal scans (v1.0 - 25x objective resolution; v2.0 - 40x).
Two versions of the model exoskeleton exist, one with hi-def meshes, one with simplified meshes.
- DoFs
  - New coxa-trochanter joint in all legs (single DoF).
  - The T1 thorax-coxa joint has 3 DoFs; T2 and T3 thorax-coxa joints have 1 DoF (rotation along the x axis).
  Additional DoFs for those joints (rotation around Y and Z axes) most likely exist in RL fly and we might implement them.
  The range of movement around those axes is likely limited, based on anatomy.
  - Leg joint axes are established based on the features of the joints’ anatomy and are different from those in V1.0. Tarsal joint axes are not parallel anymore.
  - The joints movement/rotation ranges are determined based on the anatomy.
- v2.0 has legs, thorax and head bristles in anatomically accurate positions and with the morphology (length, thickness, curvature) approximating that in the RL fly.
Bristles in v1.0 served mostly esthetic purposes.
- Tweaked the 1st abdominal segment a little (it wasn't symmetrical for some reason), the T3 coxa (fixed that geometry issue yesterday), T2 coxa (a better-quality mesh), 
thorax is slightly modified for cosmetic reasons. Tweaked the geometry of all 6 tarsal claws (just the black claw part). 
Those changes shouldn't affect the size or position of the associated geoms.
- The antennae are new, and their position is a bit different than before.
- Add T1 leg muscles (only T1).
- New/different rest pose. This will be updated using reference material from Rob.
