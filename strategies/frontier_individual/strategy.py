"""Individual frontier: each drone explores with its own map, ignoring teammates' maps and goals."""
from safmc_sim.strategy_api import Strategy


class FrontierIndividualStrategy(Strategy):
    name = "frontier_individual"
    description = "Coverage-frontier search on each drone's own map; no map sharing, no teammate discount."
    PARAMS = {}
    CONFIG = {"map.share": False}

    def search(self, drone, t):
        goal = drone.memory.get("goal")
        pos = drone.pose[:2]
        if goal is None or (abs(goal[0] - pos[0]) + abs(goal[1] - pos[1]) < 0.4) \
                or t - drone.memory.get("goal_t", -1e9) > 25.0:
            goal = drone.frontier_goal(shared=False)
            drone.memory["goal"], drone.memory["goal_t"] = goal, t
        if goal is None:
            drone.state = "HOLD"
            drone.hold()
            return
        drone.state = "SEARCH"
        if not drone.fly_to(goal):
            drone.memory["goal"] = None
