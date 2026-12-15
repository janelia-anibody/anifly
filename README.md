# AniFly

Fruit fly body models for the
[MuJoCo](https://github.com/google-deepmind/mujoco) physics engine, to be
described in the upcoming bioRxiv paper _Body-wide physics simulation of
Drosophila muscle actuation and sensory transduction_.

![](assets/header.png)

## Using AniFly

Drag a model from the `assets` directory into [MuJoCo
Studio](https://mujoco.readthedocs.io/en/stable/studio/index.html), or import it
programmatically with MuJoCo 4.0+ using `MjModel.from_xml_path` or
`MjSpec.from_file`.

## Model variants

`assets/female-full.xml` is our most detailed model of an adult female fruit
fly, extending the [_Drosophila_ whole-body physics
model](https://github.com/TuragaLab/flybody) presented in [Vaxenburg et al.
(2025)](https://doi.org/10.1038/s41586-025-09029-4) with body-wide
mechanosensation, proprioception, and musculature.

`assets/female-simple.xml` is a simplified version of the full model, controlled
via actuators that apply torque at individual joints rather than muscles.

`assets/female-full-with-floor.xml` and `assets/female-simple-with-floor.xml`
are convenience models that include both a fly and a floor for it to stand on.

## Citation

If you use AniFly for published research, please cite:

```
@article{ellisjoyce2026bodywide,
  title={
    Body-wide physics simulation of \textit{Drosophila} muscle actuation and
    sensory transduction
  },
  author={
    Ellis-Joyce, J. and Both, G. and Eberle, M. and McGill, M. and
    Siwanowicz, I. and Vaxenburg, R. and {Tata Ramalingasetty}, S. and
    Verma, S. and Bates, A. and Ispizua, J. and Abe, E. and Yan, J. and
    Othayoth, R. and Pals, M. and Huston, S. and Azevedo, T. and Tuthill, J. and
    Brunton, B. and Macke, J. H. and Korff, W. and Johnson, R. and
    Turaga, S. C. and {the AniBody Project Team}
  },
  journal={bioRxiv},
  year={2026},
  note={
    J. Ellis-Joyce, G. Both, M. Eberle, M. McGill, I. Siwanowicz, R. Vaxenburg,
    and S. Tata Ramalingasetty contributed equally
  }
}
```
