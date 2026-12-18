"""Shared frontier: every drone uses the merged team map and avoids teammates' goals."""
from safmc_sim.strategy_api import Strategy


class FrontierSharedStrategy(Strategy):
    name = "frontier_shared"
    description = "Coverage-frontier search on the shared team map, discounting teammates' goals."
    PARAMS = {}
    CONFIG = {"map.share": True}

    def search(self, drone, t):
        goal = drone.memory.get("goal")
        pos = drone.pose[:2]
        if goal is None or (abs(goal[0] - pos[0]) + abs(goal[1] - pos[1]) < 0.4) \
                or t - drone.memory.get("goal_t", -1e9) > 25.0:
            goal = drone.frontier_goal(shared=True)
            drone.memory["goal"], drone.memory["goal_t"] = goal, t
        if goal is None:
            drone.state = "HOLD"
            drone.hold()
            return
        drone.state = "SEARCH"
        if not drone.fly_to(goal):
            drone.memory["goal"] = None
