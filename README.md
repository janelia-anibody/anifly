# `fruitfly`

Fruit fly body models for [MuJoCo](https://github.com/google-deepmind/mujoco) physics.

<img src="fly-views.png" width="100%">

This repository contains stand-alone fly body models structured as follows:
* MJCF XML files, can be directly opened with MuJoCo's `simulate` viewer.
* Fly body meshes.
* Raw XML files as exported from Blender.
* Scripts to generate MJCF XML files from raw Blender XML files.
* Fly Blender models.

## Installation
No installation is required to use the fly models.

If you'd like to run the python scripts to generate MJCF XML model files, please install [dm_control](https://github.com/google-deepmind/dm_control):
```bash
pip install dm_control
```
