#!/usr/bin/env python3
"""pack.py RUNS OUT : cuArms' plan.json files -> one small npz per episode, as in bench/cuarms/plans."""
import json
import re
import sys
from pathlib import Path

import numpy as np

out = Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
for file in sorted(Path(sys.argv[1]).glob('**/plan.json')):
  plan = json.loads(file.read_text())
  episode = int(re.search(r'_ep(\d+)_', str(file.parent.name) + '_').group(1))
  paths = np.stack([np.array(plan['paths'][f'arm{i}']) for i in range(8)], 1)
  np.savez_compressed(out / f'{episode}.npz', times=np.array(plan['times'], float), paths=paths)
  print(episode, paths.shape)
