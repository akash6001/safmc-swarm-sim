# How the code fits together

Block diagrams of the simulator, from the whole thing down to each part. Every box names the file and
function it stands for, so you can open the code next to it. How accurate each model is, and where its
numbers come from, is in [model.md](model.md).

**Reading the diagrams.** Orange boxes know the truth (real positions, real walls). Blue boxes are what
one drone knows, and there is a separate copy for every drone. Grey boxes are settings, results and tools.
An arrow is data passed from one box to the next, with how often it happens. Rates are the defaults.

[Overview](#1-the-whole-simulator) ·
[Time step](#2-one-time-step) ·
[Arena and scoring](#3-arena-and-scoring) ·
[Physics](#4-drone-physics-and-px4) ·
[Sensors](#5-sensors) ·
[Localisation](#6-localisation) ·
[Mapping](#7-mapping-and-map-sharing) ·
[Planning](#8-planning-and-avoidance) ·
[Mission logic](#9-mission-logic) ·
[Strategies](#10-strategies) ·
[Radio](#11-radio) ·
[Onboard computer](#12-onboard-computer) ·
[Commands](#13-commands-and-results) ·
[Validation](#14-validation) ·
[PX4 SITL](#15-px4-sitl)

## 1. The whole simulator

<!-- overview:start (the README shows the same diagram) -->
```mermaid
flowchart TB
  CFG["Settings<br/>config.py, configs/,<br/>strategies/"]:::tool
  ARENA["Arena<br/>arena.py"]:::truth
  PHYS["Physics and PX4<br/>dynamics.py"]:::truth
  SENS["Sensors<br/>sensors.py"]:::truth
  LOC["Localisation<br/>loc/"]:::drone
  MAP["Maps<br/>mapping.py"]:::drone
  BRAIN["Mission logic<br/>and your strategy<br/>agent.py, strategies/"]:::drone
  PLAN["Path planning<br/>planning.py"]:::drone
  RADIO["Radio<br/>radio.py"]:::truth
  SCORE["Score and records<br/>scoring.py,<br/>recorder.py"]:::tool
  CFG -->|"settings and seed"| ARENA
  ARENA -->|"walls, markers"| SENS
  PHYS -->|"true poses"| SENS
  SENS -->|"distances, 15 Hz"| LOC
  SENS -->|"distances, 5 Hz"| MAP
  LOC -->|"estimated pose"| MAP
  MAP -->|"known walls"| PLAN
  PLAN -->|"path"| BRAIN
  RADIO <-->|"messages"| BRAIN
  BRAIN -->|"where to fly, 5 Hz"| PHYS
  PHYS -->|"final true positions"| SCORE
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```
<!-- overview:end -->

- **Arena:** makes a random play field from the booklet's rules, with walls, victims, fires and the
  reporting boxes. The seed (a number that fixes all the randomness) decides which one you get.
- **Physics:** moves every drone and copies how PX4, the flight controller, steers it. PX4 only knows its
  own estimate of where it is, so its errors move the real drone.
- **Sensors:** turn the true scene into the noisy readings a drone would get.
- **Localisation:** works out where the drone is from those readings. Everything the drone does next uses
  this estimate, never the truth.
- **Maps, planning, mission logic:** decide where to fly and when to land. A strategy you write plugs in here.
- **Radio:** carries messages between drones, and loses some.
- **Score:** applies the booklet's rules to where the drones *really* ended up.

Left out to keep the picture readable: PX4's own position estimate also goes to localisation, marker sightings
and the estimated pose also go to the mission logic, and shared maps arrive over the radio. Sections 4 to 7
show them.

`sim.py` (`Simulation.run`) owns all of these boxes and calls them in a fixed order, shown next.

## 2. One time step

The clock moves in steps of 1/30 s. Each part has its own rate and only runs on the steps where it is due.

```mermaid
flowchart TB
  A["1. Take-offs<br/>Swarm.command_takeoff"]:::truth
  B["2. Physics, PX4,<br/>battery, collisions<br/>30 Hz<br/>Swarm.step"]:::truth
  C["3. Distance scan<br/>15 Hz (map: 5 Hz)<br/>ToFRing.scan,<br/>_tof_jobs"]:::truth
  D["4. Camera, 5 Hz<br/>Camera.detect,<br/>_camera_jobs"]:::truth
  E["5. Radio, 20 Hz<br/>PacketNetwork.step,<br/>_msg_job"]:::truth
  F["6. Decisions, 5 Hz<br/>_decide_job"]:::drone
  G["7. Each processor<br/>runs its queued jobs<br/>30 Hz<br/>ComputeSystem.advance"]:::drone
  H["8. Record, then stop<br/>if all are down or<br/>time is up"]:::tool
  A --> B --> C --> D --> E --> F --> G --> H
  H -->|"next step"| A
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

All of this is in `Simulation.run` in `sim.py`. Steps 3 to 6 do not do the drone's thinking themselves. They
put jobs in the queue of that drone's simulated processor, and step 7 runs them. A slow job finishes in a
later step, so its result arrives late, as it would on the real chip.

The mission clock starts when the first drone leaves the Start Area. The run ends when every drone has landed
or crashed, or 10 minutes after that start.

**Simplified:** all drones take their readings on the same ticks. A message created in step 6 waits for the
next radio step, which adds delay that a real radio would not have. UWB ranging, an optional positioning
radio the drones don't carry, would run between steps 3 and 4 and is off by default.

## 3. Arena and scoring

```mermaid
flowchart TB
  CFG["Arena settings, seed<br/>config.py"]:::tool
  GEN["Make a field, retry<br/>if it breaks a rule<br/>generate"]:::truth
  TGT["Place victims, fires,<br/>comms terminals<br/>_place_targets"]:::truth
  REAL["Real field<br/>walls, targets, zones"]:::truth
  PRIOR["Diagram layout,<br/>no random shifts<br/>prior_walls"]:::drone
  FINAL["Where drones<br/>really landed<br/>Swarm.p, phase"]:::truth
  COVER["Within 1 m,<br/>nothing in between?<br/>covering"]:::tool
  RULES["Fire rule, comms<br/>bonus, reporting<br/>score"]:::tool
  OUT["Points"]:::tool
  CFG --> GEN --> TGT --> REAL
  GEN --> PRIOR
  REAL --> COVER
  FINAL --> COVER --> RULES --> OUT
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

- **Real field:** walls shift by up to 0.3 m from the booklet's diagram, because the booklet gives no exact
  positions. The Unknown Search Area gets random walls and pillars.
- **Diagram layout:** the *prior map*, meaning what the team believes before take-off. Drones start with it,
  so their first map is slightly wrong, as it would be on the day.
- **Scoring** (`scoring.py`): a landed drone within 1 m of a victim with a clear line to it scores 2 or 4
  points. A fire within 2.5 m of a victim must be covered by a drone too. Covering both comms terminals
  multiplies the victim points by 1.5. Drones in the reporting box that matches the rescued count add
  points, and drones in a wrong box take away 4 each.

**Simplified:** markers never move or fall over. Mission logic uses the real doorway centre and boundary line,
which a real drone would only know roughly.

## 4. Drone physics and PX4

```mermaid
flowchart TB
  SP["Where to fly<br/>set_setpoint_L"]:::drone
  PX["PX4 position and<br/>speed control<br/>_control_and_integrate"]:::truth
  MOVE["True motion: lag,<br/>drag, turbulence<br/>_control_and_integrate"]:::truth
  FLOW["PX4's estimate from<br/>optical flow<br/>_odometry"]:::truth
  BAT["Battery use<br/>_battery"]:::truth
  HIT["Hit a wall, net<br/>or drone?<br/>_collisions"]:::truth
  LOC["Localisation"]:::drone
  SP --> PX
  PX -->|"tilt wanted"| MOVE
  MOVE -->|"true speed"| FLOW
  FLOW -->|"estimated position and speed"| PX
  FLOW -->|"odometry"| LOC
  MOVE -->|"true position"| HIT
  MOVE -->|"speed"| BAT
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
```

- **Setpoint:** the point PX4 is told to fly to. **Optical flow** measures speed by watching the floor move
  under the drone. Adding that speed up over time gives a position, called *odometry*. It drifts, because
  small errors add up.
- **The loop that matters:** PX4 steers by its own estimate, not by the truth. If flow reads 2 % too long,
  the drone stops 2 % short and does not know it.
- **Battery:** drains with time and speed. At 8 % the drone lands where it is.
- **Collisions:** touching a wall, a pillar or the net is a crash. When two drones touch, both crash 80 % of the time.

**Simplified:** flight is flat, at one height. There is no downwash, the air a drone pushes onto others below it.
This is a copy of PX4's control loops, not PX4 itself. Section 15 is the mode that runs the real one.

## 5. Sensors

```mermaid
flowchart TB
  POSE["True pose and tilt<br/>Swarm.p, lean"]:::truth
  WORLD["Real walls, markers,<br/>other drones"]:::truth
  RAY["Cast 64 columns<br/>of 4 beams<br/>ToFRing.scan"]:::truth
  NOISE["Add misses, noise,<br/>wild readings<br/>ToFRing.scan"]:::truth
  CAM["In view, big enough,<br/>not blurred?<br/>Camera.detect"]:::truth
  MED["Middle value<br/>for localisation<br/>15 Hz"]:::drone
  COL["Rows that agree<br/>for the map, 5 Hz<br/>firmware_columns"]:::drone
  MIN["Nearest value<br/>for avoidance<br/>15 Hz"]:::drone
  TAG["Seen twice in 2 s?<br/>Agent.on_tag"]:::drone
  POSE --> RAY
  WORLD --> RAY
  RAY --> NOISE
  NOISE --> MED
  NOISE --> COL
  NOISE --> MIN
  POSE --> CAM
  WORLD --> CAM
  CAM -->|"marker and offset, 5 Hz"| TAG
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
```

- **ToF ring:** eight time-of-flight sensors around the drone. Each measures distance by timing light, over
  8 columns and 8 rows, so the ring has 64 columns. The simulator uses the 4 middle rows, which look roughly level.
- **One scan, three uses:** localisation, the map and avoidance each reduce the same scan in their own way.
- **Camera:** looks forward and down for **AprilTags**, printed square codes on the markers. A tag counts once
  it has been seen twice within 2 seconds.

**Simplified:** each zone is one beam through its centre. The floor never returns a reading, which matches the
recorded flights but may not match the competition floor. Tags have no glare and no false detections.

## 6. Localisation

The default is `hybrid`: one method where the team has a map, another where it doesn't.

```mermaid
flowchart TB
  ODO["PX4 odometry<br/>15 Hz"]:::truth
  SCAN["ToF middle values<br/>15 Hz"]:::truth
  AMCL["AMCL: match scan<br/>to diagram map<br/>loc/mcl.py"]:::drone
  SLAM["NanoSLAM: map<br/>while flying<br/>loc/nanoslam.py"]:::drone
  PICK["Which area does the<br/>drone think it is in?<br/>Hybrid._pick"]:::drone
  PUB["Hold the correction<br/>until the next one<br/>Published"]:::drone
  EST["Estimated pose<br/>Agent.est"]:::drone
  ODO --> AMCL
  ODO --> SLAM
  SCAN --> AMCL
  SCAN --> SLAM
  AMCL -->|"Start and Known areas"| PICK
  SLAM -->|"Unknown area"| PICK
  PICK -->|"correction to odometry"| PUB
  PUB --> EST
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
```

- **AMCL** (adaptive Monte Carlo localisation) keeps a cloud of guesses about where the drone is. Guesses
  that explain the scan survive, and the average is the estimate.
- **NanoSLAM** (simultaneous localisation and mapping) saves a scan every second and lines each one up with
  earlier ones. Lining up two scans is called **ICP**. When it recognises an old place, it corrects the whole
  path.
- **Correction:** every method returns a shift and turn to apply to the odometry, so the drone can keep going
  between updates.
- **Other methods:** `odom`, `mcl`, `icp_map` and `uwb_ekf`, plus the `fw_*` set, which copies the code the
  drones flew in December. `make_localiser` in `loc/__init__.py` picks one from `loc.method`.

**Simplified:** NanoSLAM runs from take-off, and its memory holds 128 poses, one a second. After that it stops
adding poses, as the firmware does, so late in a mission the Unknown area runs on odometry and the last correction.

## 7. Mapping and map sharing

```mermaid
flowchart TB
  COL["ToF columns<br/>5 Hz"]:::truth
  EST["Estimated pose"]:::drone
  FINE["Own fine map<br/>0.1 m cells<br/>OccGrid.update"]:::drone
  TEAM["Team map, 0.2 m:<br/>free, wall, unknown<br/>Knowledge"]:::drone
  FOOT["Floor the camera<br/>has covered, 5 Hz<br/>mark_searched"]:::drone
  OUT["Cells that changed<br/>export_delta"]:::drone
  RADIO["Radio"]:::truth
  IN["Teammates' cells,<br/>by majority<br/>merge_delta"]:::drone
  PLAN["Planner, search"]:::drone
  COL --> FINE
  EST --> FINE
  FINE -->|"1 Hz, absorb_own"| TEAM
  EST --> FOOT --> TEAM
  TEAM -->|"1 Hz"| OUT --> RADIO
  RADIO --> IN --> TEAM
  TEAM --> PLAN
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
```

- **Fine map:** each cell holds a score that rises when a beam ends there and falls when a beam passes
  through. This is a *log-odds occupancy grid*.
- **Team map:** what the planner uses. A drone's own readings always win. For cells it has not seen, it counts
  what teammates report, and a tie counts as a wall.
- **Searched floor:** separate from walls. It records where a marker would have been seen, which drives the search.

**Simplified:** maps are drawn at the estimated pose and never redrawn when the pose is corrected later, so
localisation errors stay in the map until new readings overwrite them.

## 8. Planning and avoidance

```mermaid
flowchart TB
  GOAL["Goal<br/>Agent._fly_to"]:::drone
  COST["Stay clear of walls,<br/>avoid unknown cells<br/>cost_map"]:::drone
  DIJ["Shortest routes<br/>to everywhere<br/>distances"]:::drone
  PATH["Route to the goal,<br/>straightened<br/>path_to"]:::drone
  TIGHT["Allow squeezing<br/>past walls<br/>relaxed_cost"]:::drone
  FAIL["Give up:<br/>fly_to is False"]:::drone
  CARROT["Point a little way<br/>along the route<br/>carrot_on_path"]:::drone
  DOOR["Give way at<br/>the doorway<br/>_doorway"]:::drone
  REACT["Slow, stop or back off<br/>from close readings<br/>reactive"]:::drone
  SEP["Keep away<br/>from teammates<br/>inter_drone"]:::drone
  SP["Setpoint to PX4<br/>set_setpoint_L"]:::truth
  GOAL --> COST --> DIJ --> PATH
  PATH -->|"none"| TIGHT
  TIGHT -->|"none"| FAIL
  TIGHT -->|"found"| CARROT
  PATH -->|"found"| CARROT
  CARROT --> DOOR --> REACT --> SEP --> SP
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
```

- **Clearance:** the drone's radius plus 0.30 m, about 0.43 m in all.
- **Route:** *Dijkstra's algorithm* finds the cheapest path over the team map's cells. Routes are worked out
  again every 3 s, or at once when the goal changes. The path and the steps above it run on the drone's map.
- **Avoidance:** the steps from the doorway rule down run on every decision, using live readings rather than
  the map, so they catch walls the map has wrong.
- **Teammates:** a drone only knows where others are from their radio beacons, which carry their own errors.

**Simplified:** the route ignores where other drones are going. Only the last steps keep drones apart.

## 9. Mission logic

What one drone decides, 5 times a second, in `Agent.decide`. The first *yes* ends the tick.

```mermaid
flowchart TB
  T["Update the pose,<br/>beacon at 5 Hz,<br/>share map at 1 Hz"]:::drone
  B{"Battery or time<br/>nearly gone?"}:::drone
  B1["Leave any report<br/>box, then land<br/>_battery_or_deadline"]:::drone
  R{"Reporter, and<br/>time to report?"}:::drone
  R1["Land in the box<br/>for the count<br/>_do_report"]:::drone
  S{"Strategy takes over?<br/>on_decide"}:::drone
  S1["Strategy flies<br/>the drone"]:::drone
  A["At the task's spot?<br/>Then land<br/>_approach"]:::drone
  K["Bid for the best task<br/>_allocate"]:::drone
  K1{"Won a task?"}:::drone
  G["Fly to its<br/>landing spot<br/>_fly_to"]:::drone
  F["Search<br/>Strategy.search"]:::drone
  T --> B
  B -->|"yes"| B1
  B -->|"no"| R
  R -->|"yes"| R1
  R -->|"no"| S
  S -->|"yes"| S1
  S -->|"no"| A
  A -->|"not there yet"| K
  K --> K1
  K1 -->|"yes"| G
  K1 -->|"no"| F
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
```

- **Task:** a victim, a fire that blocks a victim, or a comms terminal.
- **Bidding:** each drone's bid is the task's value, reduced by how long the flight takes. Drones broadcast
  bids and the highest wins. Within 2 m of the spot the winner sends a *lock* so nobody else comes. This is a
  *distributed auction*: no central computer is needed.
- **Reporters:** two drones never take tasks. About 500 s in, they land in the reporting box for the number of
  victims they believe are rescued.
- **Landed drones** keep repeating what they cover, every 3 s, and relay messages.

**Simplified:** a drone knows its battery level exactly. Drones that may not land, such as reporters, skip the bidding.

## 10. Strategies

```mermaid
flowchart TB
  FILE["strategies/NAME/<br/>strategy.py"]:::tool
  LOAD["Load it<br/>make_strategy"]:::tool
  WORLD["World: the booklet<br/>layout, for setup and<br/>assign_roles"]:::drone
  HOOK["Hooks: search,<br/>may_land, on_detect,<br/>on_message"]:::drone
  API["DroneAPI: what one<br/>drone knows<br/>and can do"]:::drone
  AG["Agent: its pose,<br/>map, targets"]:::drone
  FLY["Planner"]:::drone
  NET["Radio"]:::truth
  FILE --> LOAD
  LOAD -->|"once, before take-off"| WORLD
  LOAD --> HOOK
  AG -->|"5 Hz"| HOOK
  HOOK -->|"asks and commands"| API
  API <-->|"pose, targets, frontier_goal"| AG
  API -->|"fly_to, coverage, land"| FLY
  API -->|"broadcast"| NET
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

- **Strategy:** how the swarm searches and who may land. You write hooks, and any hook you leave out uses the
  built-in behaviour.
- **Frontier:** the edge of the searched floor. `frontier_goal` returns the best unsearched spot for its
  distance.
- **DroneAPI and World** are the only things a strategy should touch.

**Watch out:** one Strategy object serves all drones, so anything kept on `self` is shared between drones
without the radio. Keep per-drone data in `drone.memory`. The rule check (`strategy check`) is a guard against
mistakes and can be bypassed. `record` and `run` do not run it, so read a strategy before you trust its score.

## 11. Radio

```mermaid
flowchart TB
  SEND["Drone sends<br/>a message<br/>Agent._tx"]:::drone
  Q["Send queue<br/>40 long<br/>_enqueue"]:::truth
  WAIT["Wait for quiet,<br/>plus a random pause<br/>_load, _freeze"]:::truth
  AIR["On the air, may<br/>overlap others<br/>_start"]:::truth
  RX["Strong enough at<br/>each receiver?<br/>_end"]:::truth
  BOX["Receiver's inbox<br/>_arrive"]:::truth
  MSG["Handle it<br/>Agent.on_msg"]:::drone
  SEND --> Q --> WAIT --> AIR --> RX
  RX -->|"yes"| BOX --> MSG
  RX -->|"no"| LOST["Lost, no retry"]:::truth
  BOX -->|"mesh: pass on"| Q
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
```

- **ESP-NOW** is the radio protocol of the ESP32 chip. It broadcasts without checking that anyone heard.
- **Mesh:** in `espnow_mesh`, which the default swarm file uses, drones pass on others' messages, up to 3 hops.
  Beacons and map cells are not passed on.
- **What gets through** depends on distance, walls in between, fading (the signal rising and falling as drones
  move) and overlapping transmissions.
- **Messages:** beacon (position and goal), target, bid, lock, landed, map cells, and your strategy's own.

**Simplified:** none of the radio numbers has been measured on your hardware. [radio.md](radio.md) lists the guesses.
With `wifi_ap`, messages go through an access point and are retried.

## 12. Onboard computer

```mermaid
flowchart TB
  JOBS["Jobs from the<br/>time step<br/>DroneCPU.submit"]:::tool
  C0["Core 0"]:::tool
  C1["Core 1"]:::tool
  A1["1. Radio, ToF readout"]:::drone
  A2["2. Messages"]:::drone
  A3["3. Localisation"]:::drone
  A4["4. Decisions"]:::drone
  A5["5. Mapping"]:::drone
  B1["1. AprilTag camera"]:::drone
  B2["2. NanoSLAM"]:::drone
  DONE["Result takes effect<br/>when the job ends<br/>DroneCPU.advance"]:::tool
  JOBS --> C0
  JOBS --> C1
  C0 --> A1 --> A2 --> A3 --> A4 --> A5 --> DONE
  C1 --> B1 --> B2 --> DONE
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

The drone's ESP32-S3 has two cores. Each core works down its list, most urgent first, so here an arrow means
"runs before", not data.
Each job is priced by counting the work it did (cells, beams, pixels) and multiplying by a cost per unit. When
a core is too busy, camera frames and scans are skipped, decisions come late and messages wait.

**Simplified:** only NanoSLAM's times were measured on the drone. The rest are published benchmarks or
estimates, listed by `python -m safmc_sim compute`.

## 13. Commands and results

```mermaid
flowchart TB
  STR["Strategy folder and<br/>swarm config file"]:::tool
  REC["record: one mission<br/>per seed<br/>workflow.py"]:::tool
  SIM["Fly the mission<br/>Simulation.run"]:::truth
  DIR["Results folder:<br/>events, paths, packets,<br/>replay.html"]:::tool
  MET["36 fixed metrics<br/>metrics.py compute_metrics"]:::tool
  CMP["compare: two runs,<br/>same seeds<br/>stats.py paired"]:::tool
  REV["review: tables<br/>and warnings<br/>review.py"]:::tool
  STR --> REC --> SIM
  SIM -->|"recorder.py"| DIR
  DIR --> MET
  MET --> CMP
  MET --> REV
  CMP --> REV
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

- **Paired comparison:** two versions fly the same seeds, so they get the same fields, and only the difference
  per seed is judged. That takes most of the luck out.
- **Quick looks without a results folder:** `run`, `mc`, `sweep` and `optimise` go through `experiment.py`.
  They call the same `Simulation.run` and print a table.

## 14. Validation

`python -m safmc_sim validate` asks whether the simulator can be trusted.

```mermaid
flowchart TB
  DATA["Real flights<br/>validation/data"]:::truth
  FIT["Fit the drone<br/>model<br/>fit.py"]:::tool
  CHK["Rule and sanity<br/>checks<br/>run_checks"]:::tool
  LAB["Lab rectangle<br/>lab_checks"]:::tool
  REP["Refly the same<br/>flights<br/>l1_replay.py"]:::tool
  HOLD["Flights kept out<br/>of the fit<br/>holdout.py"]:::tool
  RPT["report.md<br/>runner.py"]:::tool
  DATA --> FIT
  FIT -->|"fitted values"| REP
  FIT -->|"fitted values"| HOLD
  DATA --> REP
  DATA --> HOLD
  CHK --> RPT
  LAB --> RPT
  REP --> RPT
  HOLD --> RPT
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

- **Vicon:** cameras around a room that track a drone to the millimetre, used here as the truth.
- **Hold-out flights:** never used to tune anything, so they are the fairest test.

**Simplified:** the replay compares where drones landed, not the whole path, and nearly every flight is from drone 6.

## 15. PX4 SITL

SITL means *software in the loop*: the real PX4 firmware runs on your computer and flies simulated physics. It
is a separate mode for checking failsafes on 1 to 5 drones, and full missions don't use it.

```mermaid
flowchart TB
  SC["Scenario, such as<br/>router off<br/>SCENARIOS"]:::tool
  ESP["Stand-in for<br/>the ESP32<br/>EspBrain"]:::drone
  PX4["Real PX4,<br/>one per drone<br/>Px4Process"]:::truth
  QUAD["Quad physics and<br/>sensors, 250 Hz<br/>quad.py"]:::truth
  OWN["Same scenario on<br/>the simple PX4 copy<br/>compare.py"]:::tool
  RPT["report.md<br/>report.py"]:::tool
  SC --> ESP
  ESP -->|"setpoints, 20 Hz"| PX4
  PX4 -->|"motor commands"| QUAD
  QUAD -->|"sensor readings"| PX4
  SC --> OWN
  QUAD --> RPT
  OWN --> RPT
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

Setup, scenarios and results are in [px4_sitl.md](px4_sitl.md).
