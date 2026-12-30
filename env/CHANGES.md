# The MuJoCo environment

`roboballet/` is the complete RoboBallet release: environments, worlds with 4 and 8 Franka Panda arms, all meshes, the
official 10, 20 and 40-target test sets, and the training code.
Source: Zenodo record 16546403, `roboballet.tar.zst`, sha256 `ffb8447e6d0f309026d9baa8538d0c77931655323cbb532e0bf8c11a617ad537`.

Differences from the release:

- `data/start_states/` (1.6 GB, only used for training) is left out; get it from the same Zenodo record.
- `data/mujoco_world/8_pandas_world_lifted.xml` is new: the 8-arm world with the workpiece 0.6 m higher, where the
  targets are. In the released file the targets float above the workpiece.
- `environments/data_pb2.py` is generated from `data.proto`.

The simulator code itself is unchanged. `../bench/arena.py` adds three rules the release does not enforce: no joint moves
faster than 2.175 rad/s (the release limits only acceleration and parks arms at up to 2.5 rad/s), and a target counts only if
the tool stays on it for the whole 0.5 s. The finish time includes the braking of an arm that passes its home pose at speed.

`../bench/sim/` is a light copy for fast planning and checking: the same environment code, with the meshes that are only
displayed taken out of the model files. `tests/test_env.py` checks that both report the same contacts and tool positions.
Use the complete one anywhere with `ARENA_SIM=env`.
