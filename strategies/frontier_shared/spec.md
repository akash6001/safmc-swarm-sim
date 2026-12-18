# frontier_shared

All drones are searchers (plus the configured reporters). Every drone merges the
team's shared "searched" map from its teammates and picks frontier goals with a
discount near teammates' goals and positions (Burgard 2005), so the team spreads out.

States
- SEARCH: fly to the best shared frontier goal (gain / travel cost). New goal when reached,
  blocked or after 25 s.
- (built in) GOTO_TASK / APPROACH / LAND when the auction gives this drone a landing task.
- HOLD: nothing left to search that this drone can reach.

Transitions
- SEARCH -> HOLD when no reachable frontier goal is left.
- Any -> landing task when the configured allocation (auction by default) assigns one.
