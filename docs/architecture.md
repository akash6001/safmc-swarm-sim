# How the code fits together

Block diagrams of the simulator, from the whole thing down to each part. Every box names the file and
function it stands for, so you can open the code next to it. How accurate each model is, and where its
numbers come from, is in [model.md](model.md).

**Reading the diagrams.** Orange is the truth (real positions, real walls). Blue is what one drone knows, and
every drone has its own copy. Grey is settings, results and tools.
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

<picture>
  <source media="(max-width: 600px) and (prefers-color-scheme: dark)" srcset="diagrams/overview-phone-dark.svg">
  <source media="(max-width: 600px)" srcset="diagrams/overview-phone-light.svg">
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/overview-dark.svg">
  <img src="diagrams/overview-light.svg" alt="Block diagram: settings make the arena, sensors read the simulated world, each drone works out where it is, its map, its route and what to do next, and the score uses where drones really landed">
</picture>

- **Arena:** makes a random play field from the booklet's rules, with walls, victims, fires and the
  reporting boxes. The seed (a number that fixes all the randomness) decides which one you get.
- **Drones and PX4:** moves every drone and copies how PX4, the flight controller, steers it. PX4 only knows its
  own estimate of where it is, so its errors move the real drone.
- **Sensors:** turn the true scene into the noisy readings a drone would get.
- **Where am I?** This is *localisation*. It works out where the drone is from those readings. Everything the drone does next uses
  this estimate, never the truth.
- **Map, Route, What next?** decide where to fly and when to land. A strategy you write plugs into the last one.
- **Radio:** carries messages between drones, and loses some.
- **Score:** applies the booklet's rules to where the drones *really* ended up.

Left out to keep the picture readable: PX4's own position estimate also goes to localisation, marker sightings
and the estimated pose also go to the mission logic, and shared maps arrive over the radio. Sections 4 to 7
show them.

`sim.py` (`Simulation.run`) owns all of these boxes and calls them in a fixed order, shown next.

## 2. One time step

The clock moves in steps of 1/30 s. Each part has its own rate and only runs on the steps where it is due.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/time-step-dark.svg">
  <img src="diagrams/time-step-light.svg" alt="The eight steps of one simulator tick">
</picture>

All of this is in `Simulation.run` in `sim.py`. Steps 3 to 6 do not do the drone's thinking themselves. They
put jobs in the queue of that drone's simulated processor, and step 7 runs them. A slow job finishes in a
later step, so its result arrives late, as it would on the real chip.

The mission clock starts when the first drone leaves the Start Area. The run ends when every drone has landed
or crashed, or 10 minutes after that start.

**Simplified:** all drones take their readings on the same ticks. A message created in step 6 waits for the
next radio step, which adds delay that a real radio would not have. UWB ranging, an optional positioning
radio the drones don't carry, would run between steps 3 and 4 and is off by default.

## 3. Arena and scoring

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/arena-dark.svg">
  <img src="diagrams/arena-light.svg" alt="How a field is made and how a mission is scored">
</picture>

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

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/physics-dark.svg">
  <img src="diagrams/physics-light.svg" alt="How a drone moves, and how PX4 steers by its own estimate">
</picture>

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

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/sensors-dark.svg">
  <img src="diagrams/sensors-light.svg" alt="How readings are made and what they are used for">
</picture>

- **ToF ring:** eight time-of-flight sensors around the drone. Each measures distance by timing light, over
  8 columns and 8 rows, so the ring has 64 columns. The simulator uses the 4 middle rows, which look roughly level.
- **One scan, three uses:** localisation, the map and avoidance each reduce the same scan in their own way.
- **Camera:** looks forward and down for **AprilTags**, printed square codes on the markers. A tag counts once
  it has been seen twice within 2 seconds.

**Simplified:** each zone is one beam through its centre. The floor never returns a reading, which matches the
recorded flights but may not match the competition floor. Tags have no glare and no false detections.

## 6. Localisation

The default is `hybrid`: one method where the team has a map, another where it doesn't.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/localisation-dark.svg">
  <img src="diagrams/localisation-light.svg" alt="How a drone works out where it is">
</picture>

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

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/mapping-dark.svg">
  <img src="diagrams/mapping-light.svg" alt="How a drone builds its map and shares it">
</picture>

- **Fine map:** each cell holds a score that rises when a beam ends there and falls when a beam passes
  through. This is a *log-odds occupancy grid*.
- **Team map:** what the planner uses. A drone's own readings always win. For cells it has not seen, it counts
  what teammates report, and a tie counts as a wall.
- **Searched floor:** separate from walls. It records where a marker would have been seen, which drives the search.

**Simplified:** maps are drawn at the estimated pose and never redrawn when the pose is corrected later, so
localisation errors stay in the map until new readings overwrite them.

## 8. Planning and avoidance

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/planning-dark.svg">
  <img src="diagrams/planning-light.svg" alt="From a goal to the point PX4 is told to fly to">
</picture>

- **Clearance:** the drone's radius plus 0.30 m, about 0.43 m in all.
- **Route:** *Dijkstra's algorithm* finds the cheapest path over the team map's cells. Routes are worked out
  again every 3 s, or at once when the goal changes. The path and the steps above it run on the drone's map.
- **Avoidance:** the steps from the doorway rule down run on every decision, using live readings rather than
  the map, so they catch walls the map has wrong.
- **Teammates:** a drone only knows where others are from their radio beacons, which carry their own errors.

**Simplified:** the route ignores where other drones are going. Only the last steps keep drones apart.

## 9. Mission logic

What one drone decides, 5 times a second, in `Agent.decide`. The first *yes* ends the tick.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/mission-dark.svg">
  <img src="diagrams/mission-light.svg" alt="What a drone decides, five times a second">
</picture>

- **Task:** a victim, a fire that blocks a victim, or a comms terminal.
- **Bidding:** each drone's bid is the task's value, reduced by how long the flight takes. Drones broadcast
  bids and the highest wins. Within 2 m of the spot the winner sends a *lock* so nobody else comes. This is a
  *distributed auction*: no central computer is needed.
- **Reporters:** two drones never take tasks. About 500 s in, they land in the reporting box for the number of
  victims they believe are rescued.
- **Landed drones** keep repeating what they cover, every 3 s, and relay messages.

**Simplified:** a drone knows its battery level exactly. Drones that may not land, such as reporters, skip the bidding.

## 10. Strategies

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/strategies-dark.svg">
  <img src="diagrams/strategies-light.svg" alt="How a strategy plugs in">
</picture>

- **Strategy:** how the swarm searches and who may land. You write hooks, and any hook you leave out uses the
  built-in behaviour.
- **Frontier:** the edge of the searched floor. `frontier_goal` returns the best unsearched spot for its
  distance.
- **DroneAPI and World** are the only things a strategy should touch.

- **A process of its own:** your code runs in a second Python process (`strategy_worker.py`) that only gets copies
  of what a drone knows. The true field, targets and positions stay in the simulator's process.
- **One copy per drone:** each drone has its own Strategy object and module, so `self` is private to it. Drones
  tell each other things only with `drone.broadcast`.
- **The rule check** (`strategy check`) runs before every flight, in `run`, `record` and all other commands. A
  file that fails it isn't flown.

**Watch out:** the same seed always gives the same field. A strategy tuned on, or written to recognise, seeds
0-19 can look better than it is, so settle a close comparison on seeds you haven't used before. The field
boundary at the doorway wall that `World` gives is the true one, up to 0.15 m off the booklet's.

## 11. Radio

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/radio-dark.svg">
  <img src="diagrams/radio-light.svg" alt="The life of one radio message">
</picture>

- **ESP-NOW** is the radio protocol of the ESP32 chip. It broadcasts without checking that anyone heard.
- **Mesh:** in `espnow_mesh`, which the default swarm file uses, drones pass on others' messages, up to 3 hops.
  Beacons and map cells are not passed on.
- **What gets through** depends on distance, walls in between, fading (the signal rising and falling as drones
  move) and overlapping transmissions.
- **Messages:** beacon (position and goal), target, bid, lock, landed, map cells, and your strategy's own.

**Simplified:** none of the radio numbers has been measured on your hardware. [radio.md](radio.md) lists the guesses.
With `wifi_ap`, messages go through an access point and are retried.

## 12. Onboard computer

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/computer-dark.svg">
  <img src="diagrams/computer-light.svg" alt="What runs on each core of the drone's processor, most urgent first">
</picture>

The drone's ESP32-S3 has two cores. Each core works down its list, most urgent first, so here an arrow means
"runs before", not data.
Each job is priced by counting the work it did (cells, beams, pixels) and multiplying by a cost per unit. When
a core is too busy, camera frames and scans are skipped, decisions come late and messages wait.

**Simplified:** only NanoSLAM's times were measured on the drone. The rest are published benchmarks or
estimates, listed by `python -m safmc_sim compute`.

## 13. Commands and results

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/commands-dark.svg">
  <img src="diagrams/commands-light.svg" alt="From a strategy to a review">
</picture>

- **Paired comparison:** two versions fly the same seeds, so they get the same fields, and only the difference
  per seed is judged. That takes most of the luck out.
- **Quick looks without a results folder:** `run`, `mc`, `sweep` and `optimise` go through `experiment.py`.
  They call the same `Simulation.run` and print a table.

## 14. Validation

`python -m safmc_sim validate` asks whether the simulator can be trusted.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/validation-dark.svg">
  <img src="diagrams/validation-light.svg" alt="How the simulator is checked against real flights">
</picture>

- **Vicon:** cameras around a room that track a drone to the millimetre, used here as the truth.
- **Hold-out flights:** never used to tune anything, so they are the fairest test.

**Simplified:** the replay compares where drones landed, not the whole path, and nearly every flight is from drone 6.

## 15. PX4 SITL

SITL means *software in the loop*: the real PX4 firmware runs on your computer and flies simulated physics. It
is a separate mode for checking failsafes on 1 to 5 drones, and full missions don't use it.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="diagrams/px4-dark.svg">
  <img src="diagrams/px4-light.svg" alt="Real PX4 flying on the simulator's physics">
</picture>

Setup, scenarios and results are in [px4_sitl.md](px4_sitl.md).

To change a diagram, edit `docs/diagrams/draw.py` and run `python docs/diagrams/draw.py`.
