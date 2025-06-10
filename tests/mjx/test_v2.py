import jax
import mujoco
from mujoco import mjx
import jax.numpy as jnp


def test_mjx():
    """Test jitting and vmapping of model; this just tests if that works."""
    model = mujoco.MjModel.from_xml_path("mjx/fruitfly_v2/assets/fruitfly.xml")
    mjx_model = mjx.put_model(model)

    @jax.vmap
    def batched_step(vel):
        mjx_data = mjx.make_data(mjx_model)
        qvel = mjx_data.qvel.at[0].set(vel)
        mjx_data = mjx_data.replace(qvel=qvel)
        pos = mjx.step(mjx_model, mjx_data).qpos[0]
        return pos

    vel = jnp.linspace(0, 0.1, 20)
    _ = jax.jit(batched_step)(vel).block_until_ready()


def test_mjx_vs_mujoco():
    """Compare mujoco model mjx model."""
    # Settings
    n_steps = 10
    vel = 0.1

    # Standard model
    model = mujoco.MjModel.from_xml_path("mjx/fruitfly_v2/assets/fruitfly.xml")
    data = mujoco.MjData(model)
    for _ in range(n_steps):
        data.qvel[0] = vel
        mujoco.mj_step(model, data)
    pos_mujoco = data.qpos

    # MJX model
    mjx_model = mjx.put_model(model)
    mjx_data = mjx.make_data(mjx_model)

    step_fn = jax.jit(mjx.step)
    for _ in range(n_steps):
        mjx_data = mjx_data.replace(qvel=mjx_data.qvel.at[0].set(vel))
        mjx_data = step_fn(mjx_model, mjx_data)
    pos_mjx = mjx_data.qpos

    msg = f"Expected Mujoco and MJX position to be the same, got difference {jnp.max(jnp.abs(pos_mujoco - pos_mjx))}"
    assert jnp.allclose(pos_mujoco, pos_mjx, atol=1e-6, rtol=1e-6), msg


if __name__ == "__main__":
    test_mjx()
    test_mjx_vs_mujoco()
