# Hover endurance from the PX4 battery logs (18 Dec 2026)

`python -m safmc_sim flights battery --ulog <the 60 PX4 logs>`

```
49 flights on 15 packs, 1928 s airborne
capacity 2668 mAh (5-95 % 2381-2973), cell resistance 0.8 mOhm, fit rms 22 mV/cell
flight current median 14.6 A, start SoC 0.89
time to PX4 critical (0.07, SoC 0.04): 562 s (5-95 %: 501-626 s)
time to PX4 low (0.15): 548 s
deepest point reached in flight: 3.71 V/cell, remaining 0.25, 1642 mAh used
```

Set in config.py as drone.hover_endurance_s = 611 s (the sim lands at 8 % of it, i.e. after 562 s). One zone_split mission on the default swarm with this value: battery landings between 511 and 581 s, run ended at 572 s.
