"""Zone split: each drone searches its own pre-assigned zone, then joins the shared frontier."""
from safmc_sim.strategy_api import Strategy


def _area(r):
    return (r[2] - r[0]) * (r[3] - r[1])


class ZoneSplitStrategy(Strategy):
    name = "zone_split"
    description = "Pre-assigned zones (Known + Unknown areas cut into cells); search own zone, then join."
    PARAMS = {"n_zones": 0, "zone_done_frac": 0.9}
    CONFIG = {"map.share": True}

    def setup(self, world):
        n = int(self.params["n_zones"]) or max(1, world.n_drones)
        ak, au = _area(world.known_rect), _area(world.unknown_rect)
        nk = max(1, round(n * ak / (ak + au)))
        nu = max(1, n - nk)
        self.zones = world.grid_split(world.known_rect, nk) + world.grid_split(world.unknown_rect, nu)

    def search(self, drone, t):
        m = drone.memory
        if "zone" not in m:
            m["zone"] = self.zones[drone.id % len(self.zones)]
            drone.state = "TRANSIT"
        z = m["zone"]
        x, y = drone.pose[:2]
        inside = z[0] <= x <= z[2] and z[1] <= y <= z[3]
        if drone.state == "TRANSIT":
            if inside:
                drone.state = "SEARCH_ZONE"
            else:
                c = ((z[0] + z[2]) / 2, (z[1] + z[3]) / 2)
                if drone.fly_to(c):
                    return
                drone.state = "SEARCH_ZONE"       # centre unreachable (wall): search from here
        if drone.state == "SEARCH_ZONE":
            if drone.searched_fraction(z) >= self.params["zone_done_frac"]:
                drone.state = "JOIN"
            else:
                g = m.get("goal")
                if g is None or abs(g[0] - x) + abs(g[1] - y) < 0.4 or t - m.get("goal_t", -1e9) > 25:
                    g = drone.frontier_goal(rect=z, shared=True)
                    m["goal"], m["goal_t"] = g, t
                if g is None:
                    drone.state = "JOIN"
                elif drone.fly_to(g):
                    return
                else:
                    m["goal"] = None
                    return
        if drone.state in ("JOIN", "HOLD"):
            g = drone.frontier_goal(shared=True) if drone.state == "JOIN" or t - m.get("hold_t", 0) > 10 else None
            if g is None:
                drone.state = "HOLD"
                m["hold_t"] = t
                drone.hold()
            else:
                drone.state = "JOIN"
                if not drone.fly_to(g):
                    drone.hold()
