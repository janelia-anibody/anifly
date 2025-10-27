# Changelog
All notable changes to this project will be documented here.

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
