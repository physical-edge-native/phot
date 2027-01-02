# First axis: interim three-way table on the validation episodes (200 training episodes)

Written by an AI assistant (Claude Code) for issue #119. Produced by `scripts/firstaxis_val_table.py`.

**Interim, validation episodes only.** The test episodes stay closed until all training ends. The trial (learning rate and weight decay) was chosen on these same validation episodes (seed 0), so these figures favour the learned models and are not the result. The result is the test table, `scripts/firstaxis_results.py`.

**Bytes:** SNM (m = 32) sends more than CEN: 10,704 bytes per step against CEN's 7,128 (both with Dyne's 24-byte header). CEN-eq sends the same as CEN.

Validation: 40 episodes, no failure, no loss. Ranges are min–max over seeds (count in brackets). Verdicts follow gal's rule: lower/higher only with at least 5 seeds each and ranges that do not overlap; against CLS (a single value), a strict inequality on the whole range.

| measure | CLS | SNM, m = 32 | CEN (d = 64, L = 4) | CEN-eq (d = 24, L = 3) |
|---|---|---|---|---|
| missed share | 0.0048 | 0.0009–0.0026 (5) | 0.0007–0.0059 (5) | 0.0031–0.0214 (5) |
| P95 position error (m) | 0.2141 | 0.1946–0.2175 (5) | 0.1847–0.2006 (5) | 0.2205–0.2819 (5) |
| max delay (steps) | 22 | 13–27 (5) | 13–28 (5) | 25–53 (5) |
| wrong cells share | 0.0042 | 0.0076–0.0088 (5) | 0.0075–0.0087 (5) | 0.0100–0.0131 (5) |
| bytes per step | — | 10,704 | 7,128 | 7,128 |

## Verdicts (validation, interim)

| measure | SNM vs CEN | SNM vs CEN-eq | SNM vs CLS | CEN vs CLS | CEN-eq vs CLS |
|---|---|---|---|---|---|
| missed share | no difference shown | lower | lower | no difference shown | no difference shown |
| P95 position error (m) | no difference shown | lower | no difference shown | lower | higher |
| max delay (steps) | no difference shown | no difference shown | no difference shown | no difference shown | higher |
| wrong cells share | no difference shown | lower | higher | higher | higher |

## Per seed

| setting | seed | missed share | P95 (m) | max delay |
|---|---|---|---|---|
| SNM, m = 32 | 0 | 0.0018 | 0.209 | 19 |
| SNM, m = 32 | 1 | 0.0009 | 0.212 | 27 |
| SNM, m = 32 | 2 | 0.0011 | 0.212 | 13 |
| SNM, m = 32 | 3 | 0.0026 | 0.217 | 25 |
| SNM, m = 32 | 4 | 0.0009 | 0.195 | 24 |
| CEN (d = 64, L = 4) | 0 | 0.0050 | 0.198 | 14 |
| CEN (d = 64, L = 4) | 1 | 0.0024 | 0.200 | 25 |
| CEN (d = 64, L = 4) | 2 | 0.0059 | 0.199 | 28 |
| CEN (d = 64, L = 4) | 3 | 0.0009 | 0.201 | 13 |
| CEN (d = 64, L = 4) | 4 | 0.0007 | 0.185 | 24 |
| CEN-eq (d = 24, L = 3) | 0 | 0.0031 | 0.222 | 35 |
| CEN-eq (d = 24, L = 3) | 1 | 0.0214 | 0.250 | 26 |
| CEN-eq (d = 24, L = 3) | 2 | 0.0208 | 0.221 | 53 |
| CEN-eq (d = 24, L = 3) | 3 | 0.0153 | 0.282 | 32 |
| CEN-eq (d = 24, L = 3) | 4 | 0.0033 | 0.235 | 25 |
