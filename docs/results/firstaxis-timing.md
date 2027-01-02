# First axis: time of the short training runs, and the estimate for the full runs

Written by an AI assistant (Claude Code). Issue #119. Measured on 2027-01-01 in phot's cloud session (4 CPU threads,
PyTorch 2.16.0 CPU build). Wall-clock times are for reference only, not a result of the comparison.

| Model | Parameters | Seconds per batch of 32 steps | One pass over the 200 training episodes (26,442 steps) |
|---|---|---|---|
| SNM (h = 64, m = 32, s = c = 16, R = 2) | 96,387 | 0.020 | about 15 s |
| CEN (d = 64, L = 4) | 188,355 | 0.061 | about 45 s |

Short learning runs on all 200 training episodes, scored on 20 validation episodes (not reported as results):

| Model | Passes | Missed share | Error P95 (m) |
|---|---|---|---|
| SNM | 15 / 30 | 0.000 / 0.000 | 0.229 / 0.197 |
| CEN | 10 / 15 | 0.001 / 0.003 | 0.235 / 0.218 |

**Estimate for the full runs.** Seven trained settings: SNM at m = 32, 16, 8; CEN at the main size; CEN-eq; CEN with the
5 mm change rule; CEN with 16 zones. Each gets 4 hyperparameter trials at 200 episodes (30 passes), then 5 training
seeds at 25, 50, 100 and 200 episodes (30 passes each): about 400 passes-of-200-episodes per setting.

| Setting | Hours on this machine |
|---|---|
| SNM, each of m = 32, 16, 8 | about 1.6 (4.7 for the three) |
| CEN, main size | about 4.9 |
| CEN-eq | about 1.7 |
| CEN, change rule | about 4.9 |
| CEN, 16 zones | about 3 |
| Evaluation (no loss, 30 % loss, each device failing) | about 1 |
| **Total** | **about 20 hours**, no GPU needed |
