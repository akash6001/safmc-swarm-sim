# The map now uses the drone's own ToF column rule (2026-12-25)

## What changed

The drone's code (`urex-nanoslam`, branch `localisation-tests`, commit fc632ac,
`components/nanoslam/scan.c`, `scan_reduce_frame`) turns each 8-zone column into one value:

* rows 2-5 only, readings between 0.3 m and 2.5 m;
* at least two rows valid, and all valid rows within 10 cm of each other, else the column is dropped;
* "free out to 2.5 m" only when no row has a hit and at least two rows saw nothing.

The sim's map took the median of whatever rows returned, even one, out to 3.5 m, and cleared every
empty column. It now follows the drone (`map.column: firmware`, the default). `map.column: any_row`
is the old map and reproduces main's scores exactly (zone_split, quick config, seeds 0-1).

Not changed: localisation still takes the median of rows 2-5 within 2.5 m without the two-row rule, and
obstacle avoidance still uses the nearest raw row. In the agreement test the sim leaves out the
grazing-footprint error, which is common to all rows of a column on a vertical wall.

## Missions

`configs/swarm/nanoslam_icp.yaml`, 10 paired seeds (0-9), +- is a 95 % interval.

| strategy | floor | score, old map -> new | coverage, old -> new |
|---|---|---|---|
| frontier_shared | silent (default) | 16.7 -> 20.9 (+4.2 +- 4.6) | 0.924 -> 0.927 |
| zone_split | silent (default) | 19.6 -> 17.9 (-1.7 +- 7.1) | 0.912 -> 0.919 |
| frontier_shared | returns (`grazing`) | 14.3 -> 17.3 (+3.0 +- 5.6) | 0.890 -> 0.924 |

No score change is clear at 10 seeds. Scores from before this change should not be compared with new ones.

What a floor that returns costs frontier_shared (silent -> returns):

| map | coverage | coverage_unknown | score |
|---|---|---|---|
| old | **-0.035 +- 0.031** (8 of 10 seeds worse) | **-0.046 +- 0.038** | -2.4 +- 3.8 |
| new | -0.004 +- 0.010 | 0.000 +- 0.018 | -3.6 +- 6.0 (8 of 10 worse, p = 0.10) |

So the coverage loss from a visible floor came from the sim's looser map. The score is not settled:
it was lower in 8 of 10 seeds with the new map too, which is not a clear difference. Avoidance still
sees single floor rows, and that was not tested separately.
