# eight-arms

Release repo: planner, benchmark and saved plans. Read `README.md` first.

- Check: `make check` (two to five minutes). Before a release: `make verify` and `make baseline`.
- Every number in `README.md` comes from `results/`; `python bench/table.py` prints the table and
  `python bench/table.py --check` fails when the README differs.
- A planner change needs new results: `python bench/run.py plan SET --planner planner --name planner` for all three
  sets (cuarms, cells, four). Any contact or failed plan rejects the change.
- `bench/sim/` is upstream code; do not edit it.
- Develop planners on seeds 0-4999. `cells` and `four` are for judging only.
