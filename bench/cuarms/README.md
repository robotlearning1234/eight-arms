# Data from cuArms

From [NVlabs/cuarms](https://github.com/NVlabs/cuarms) at commit `6589fad0`.

- The targets and the workpiece boxes come from RoboBallet: © 2025 Google LLC, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), as
  cuArms' own [third-party notices](https://github.com/NVlabs/cuarms/blob/6589fad02f128ff5803caa588f22c9693ab17266/THIRD_PARTY_NOTICES.md) say.
- NVIDIA's own work is under the NVIDIA License in `LICENSE`: **research and evaluation only, no commercial use.**

- `targets.npz`: the ten sets of 40 targets for eight arms, unchanged (their `8r_40t.npz`).
- `cell.json`: arm bases, start posture and workpiece boxes, unchanged (their `cell_8r.json`).
- `plans/`: the ten paths and time stamps their planner gave on our machine (seed 0, 16 schedules, RTX PRO 6000), packed with
  `reproduce/cuarms/pack.py`. The licences above are those of the inputs and the software; we state no separate terms for these files.
