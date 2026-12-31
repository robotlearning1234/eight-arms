# Data from cuArms

From [NVlabs/cuarms](https://github.com/NVlabs/cuarms) at commit `6589fad0`. Two licences:

- The targets and the workpiece boxes come from RoboBallet: © 2025 Google LLC, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), as
  cuArms' own [third-party notices](https://github.com/NVlabs/cuarms/blob/6589fad02f128ff5803caa588f22c9693ab17266/THIRD_PARTY_NOTICES.md) say. We repacked them.
- What NVIDIA made is under the NVIDIA License in `LICENSE`: **research and evaluation only, no commercial use.**

- `targets.npz`: the ten sets of 40 targets for eight arms, unchanged.
- `cell.json`: arm bases, start posture and workpiece boxes, taken from their benchmark cell.
- `plans/`: the ten plans their planner gave us (seed 0, 16 schedules, RTX PRO 6000), packed with `reproduce/cuarms/pack.py`.
