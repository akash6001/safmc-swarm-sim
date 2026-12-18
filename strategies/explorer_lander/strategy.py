"""Explorer-lander: explorers find and broadcast markers, landers wait and land on them."""
from safmc_sim.strategy_api import Strategy


class ExplorerLanderStrategy(Strategy):
    name = "explorer_lander"
    description = "Explorers search and never land early; landers stage near the doorway and take tasks."
    PARAMS = {"explorer_frac": 0.4, "min_explorers": 2, "explorer_land_after_s": 480.0,
              "lander_idle_search_s": 60.0}
    CONFIG = {"map.share": True}

    def assign_roles(self, world):
        n = world.n_drones
        n_rep = int(min(world.cfg.tasks.n_reporters, 3, n - 1))
        n_exp = max(1, int(round(self.params["explorer_frac"] * n)))
        roles = ["explorer"] * n_exp + ["lander"] * (n - n_exp - n_rep) + ["reporter"] * n_rep
        return roles

    def takeoff_groups(self, world):
        roles = self.assign_roles(world)
        return [1 if r == "explorer" else 2 for r in roles]

    def setup(self, world):
        x0, y0, x1, y1 = world.known_rect
        self.staging = (world.doorway[0] + 1.5, y0 + 1.0)

    def may_land(self, drone, t):
        if drone.role == "explorer":
            if drone.time_left_s < 600 - self.params["explorer_land_after_s"]:
                return True
            flying = sum(1 for n in drone.neighbours().values() if n["mode"] in (1, 2) and n["age_s"] < 3)
            return False if flying >= self.params["min_explorers"] else None
        return None

    def search(self, drone, t):
        m = drone.memory
        if drone.role == "explorer":
            g = m.get("goal")
            x, y = drone.pose[:2]
            if g is None or abs(g[0] - x) + abs(g[1] - y) < 0.4 or t - m.get("goal_t", -1e9) > 25:
                g = drone.frontier_goal(shared=True)
                m["goal"], m["goal_t"] = g, t
            if g is None:
                drone.state = "HOLD"
                drone.hold()
            else:
                drone.state = "SEARCH"
                if not drone.fly_to(g):
                    m["goal"] = None
            return
        if drone.role == "lander":
            m.setdefault("idle_since", t)
            if drone.state in ("init", "STAGE"):
                x, y = drone.pose[:2]
                sx, sy = self.staging
                off = ((drone.id % 5) - 2) * 0.7
                tgt = (sx + off, sy)
                if abs(tgt[0] - x) + abs(tgt[1] - y) < 0.4 or not drone.fly_to(tgt):
                    drone.state = "WAIT"
                else:
                    drone.state = "STAGE"
                return
            if drone.state == "WAIT":
                if t - m["idle_since"] > self.params["lander_idle_search_s"]:
                    drone.state = "SEARCH_KNOWN"
                else:
                    drone.hold()
                    return
            drone.state = "SEARCH_KNOWN"
            drone.coverage("known")
            return
        drone.default_search()
