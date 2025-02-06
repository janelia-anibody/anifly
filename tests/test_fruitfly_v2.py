"""Test fruitfly 2.0"""

import os
import numpy as np

import mujoco


root_dir = os.path.dirname(os.path.dirname(__file__))
xml_path = os.path.join(root_dir, 'fruitfly_v2/assets/fruitfly.xml')


def test_compiles_and_steps():

    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    for _ in range(100):
        mujoco.mj_step(model, data)
        data.ctrl[:] = np.random.uniform(-0.1, 0.1, model.nu)


def test_masses():
    pass
