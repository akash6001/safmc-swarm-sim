# zone_split

Split the search area into zones before take-off and give each searcher one zone.

Zones
- The Known Search Area and the Unknown Search Area are cut into near-square cells in
  proportion to their areas, `n_zones` cells in total (default: one per searcher).
- Searcher k gets zone k mod n_zones. Reporters search like searchers.

States (per drone)
- TRANSIT: fly towards the zone centre until inside the zone.
- SEARCH_ZONE: frontier search limited to the zone (shared map), until the drone believes
  `zone_done_frac` of its zone is searched or no reachable goal is left in it.
- JOIN: shared frontier search anywhere.
- HOLD: nothing reachable left.
- Landing tasks (built-in auction) can interrupt any state.

Parameters: n_zones (0 = number of searchers), zone_done_frac (0.9).
