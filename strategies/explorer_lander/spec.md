# explorer_lander

The L-2 proposal: explorers find, landers land.

Roles
- explorer (`n_explorers`, default 40 % of the swarm): search with the shared frontier and
  broadcast every marker they confirm. They never take landing tasks while more than
  `min_explorers` explorers are still flying; in the last `explorer_land_after_s` seconds
  of the run they may.
- lander (the rest, minus reporters): take off in group 2, wait at a staging point just
  inside the Known area, and take landing tasks from the auction. With no task for
  `lander_idle_search_s` seconds, search the Known area themselves.
- reporter: built-in reporting.

States
- explorer: SEARCH -> HOLD (nothing left).
- lander: STAGE (fly to staging point) -> WAIT (hold) -> landing task (built in);
  WAIT -> SEARCH_KNOWN after the idle timeout; SEARCH_KNOWN -> landing task when one appears.
