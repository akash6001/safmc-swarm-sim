# frontier_individual

Like frontier_shared, but each drone keeps its own map only: no map sharing and no
discount near teammates. Beacons (positions) are still sent for collision avoidance and
task allocation. This is the baseline that shows what sharing the map is worth.

States: SEARCH (own frontier) -> HOLD (nothing reachable left); landing tasks as built in.
