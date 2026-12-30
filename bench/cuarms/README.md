# Data from cuArms

From [NVlabs/cuarms](https://github.com/NVlabs/cuarms) at commit `6589fad0`, under the NVIDIA License in `LICENSE`:
**research and evaluation only, no commercial use.** That covers this folder, not the rest of the repository.

- `targets.npz`: the ten sets of 40 targets for eight arms, unchanged.
- `cell.json`: arm bases, start posture and workpiece boxes, taken from their benchmark cell.
- `plans/`: the ten plans their planner gave us (seed 0, 16 schedules, RTX PRO 6000), packed with `reproduce/cuarms/pack.py`.
