# Algorithms in DroneOpsSimulation

This document lists every algorithm the simulation uses, in the order they run, with a short
explanation of each. Constants are the values in the code; file paths point to where each
algorithm lives.

## 1. End-to-end flow

```mermaid
flowchart TD
    subgraph T[1. Trip]
        A[Click waypoints on the Cesium globe] --> B[Trip saved in data/trips.json]
        B --> C[Draw bounding box<br/>enclosing square + 1 km margin]
    end
    subgraph W[2. Weather]
        D1[Find newest RRFS cycle] --> D2[Byte-range download of needed GRIB2 fields]
        D2 --> D3[Decode GRIB2, crop, rotate winds]
        D3 --> D4[Select pressure levels that bracket flight heights]
        D4 --> D5[Download terrain tiles]
        D5 --> D6[Write Zarr v3 store<br/>data/weather/trip-id.zarr]
    end
    subgraph P[3. Path planning]
        E1[Interpolate weather to departure time and to each point] --> E2[Air density from pressure, temperature, humidity]
        E2 --> E3[RRT* per leg, cost = flight energy]
        E3 --> E4[Shortcut smoothing]
        E4 --> E5[Mission samples: takeoff, legs, landing]
    end
    subgraph D[4. Drone design]
        F1[BEMT tables for every propeller] --> F2[Genetic algorithm over part choices<br/>+ local search]
        F2 --> F3[Each design: thrust, gust, mission and energy checks]
        F3 --> F4[Monte Carlo gust trials on cheapest designs]
        F4 --> F5[Cargo capacity by bisection]
    end
    C -->|Get weather| D1
    D6 -->|Plan path| E1
    E5 -->|Design drone with cargo| F1
    F5 --> G[Outputs: best design, configurations.csv, rotor_speeds.csv]
```

## 2. Sequence of a full run

```mermaid
sequenceDiagram
    actor U as User
    participant W as Dioxus/WASM app + Cesium
    participant S as Axum server
    participant N as NOAA RRFS (AWS)
    participant T as AWS terrain tiles
    participant FS as Local files

    U->>W: Click waypoints, Draw bounding box, Save
    W->>S: POST/PUT /api/trips
    S->>FS: Write data/trips.json (atomic)
    U->>W: Get weather
    W->>S: POST /api/trips/{id}/weather
    S->>N: HEAD .idx files (find cycle), GET .idx, GET byte ranges
    S->>T: GET Terrarium PNG tiles
    S->>FS: Write data/weather/{id}.zarr, then drop old design
    U->>W: Plan path
    W->>S: POST /api/trips/{id}/plan
    S->>FS: Read Zarr store
    S->>S: RRT* + shortcut per leg, mission samples
    S->>FS: Write data/designs/{id}/mission.json
    S-->>W: Legs (path, energy, wind, density)
    U->>W: Drone page: cargo kg, Design drone
    W->>S: POST /api/trips/{id}/design {cargo_kg}
    S->>FS: Read catalog/*.csv and mission.json
    S->>S: BEMT tables, GA, Monte Carlo, cargo capacity
    S->>FS: Write design.json, configurations.csv, rotor_speeds.csv
    S-->>W: Best design, alternatives, failures
```

## 3. Map and trip algorithms (frontend)

| Algorithm | Where | What it does |
|---|---|---|
| Coordinate parsing | `src/coords.rs` | Splits one text box into latitude and longitude. Accepts commas, spaces, degree signs and N/S/E/W letters before or after the number, and checks the ranges. |
| Hover sampling | `js/cesium_bridge.js` | At most once per rendered frame, casts a ray from the cursor. Over 3D buildings it reads the depth buffer (`pickPosition`) for the roof height and `globe.getHeight` for the ground; elsewhere it intersects the terrain (`globe.pick`). Heights are above the WGS84 ellipsoid. |
| Click-through overlays | `js/cesium_bridge.js` | Markers, routes and boxes are drawn above buildings, so picking drills through them (`drillPick`) to find the building or ground underneath. |
| Waypoint centroid | `src/trips.rs` `centroid` | Mean of the waypoints' 3D unit vectors, so the center is correct across the antimeridian. |
| Enclosing square | `src/trips.rs` `enclosing_square` | Finds the waypoints' north/south/east/west extremes (longitudes relative to the centroid), converts the spans to meters with the WGS84 meters-per-degree at the center latitude, and takes `side = max(span_north, span_east) + 2 × 1000 m`. The square is north-aligned and centered on the extremes. |

## 4. Weather ingestion: RRFS GRIB2 to Zarr (`server/src/weather.rs`, `server/src/terrain.rs`)

1. **Cycle search.** Starting at the current hour and going back up to 6 hours, pick the newest
   RRFS cycle whose `.idx` inventory exists for the last of 3 hourly forecasts.
2. **Partial download.** Each GRIB2 file has an `.idx` text inventory with each message's byte
   offset. Only the needed messages are requested with HTTP range requests (8 in parallel), about
   20 MB per hour instead of about 340 MB.
   - Surface file: wind U/V at 10, 30, 50, 80, 100, 160 and 320 m above ground, gust, surface
     pressure, model terrain height, 2 m temperature and humidity.
   - Pressure-level file: geopotential height, temperature and specific humidity.
3. **GRIB2 decoding.** `gribberish` (pure Rust) decodes each message on RRFS's 3 km Lambert
   conformal grid.
4. **Cropping.** The smallest grid window covering the bounding box plus 0.06° (about two cells)
   is kept, for interpolation at the edges.
5. **Wind rotation.** RRFS stores winds relative to the grid. They are rotated to east/north by
   the angle `cone × (lon − lon₀)`, where `cone` is the Lambert cone constant from the two
   standard parallels.
6. **Pressure-level selection.** From the minimum and maximum surface pressure in the box, keep
   the 25 hPa levels from one level below the ground to 60 hPa (about 550 m) above it. This is
   typically 3–7 levels instead of all of them.
7. **Terrain.** AWS Terrain Tiles (Terrarium PNG) at the most detailed zoom (up to 14, about
   7 m pixels) that needs at most 36 tiles. Height is decoded as
   `R × 256 + G + B / 256 − 32768` meters.
8. **Zarr v3 store.** Arrays with named dimensions: `[time, height_above_ground, y, x]` for wind,
   `[time, isobaric, y, x]` for pressure-level fields, `[time, y, x]` for surface fields, and
   terrain in 256 × 256 chunks. Each time step is one chunk (the planner reads one time at a
   time), compressed with Zstandard level 5. The store is written beside the old one and then
   renamed into place, so a failed download never leaves a half-written store.

## 5. Atmosphere and interpolation (`server/src/planner.rs`)

- **In time:** linear between the two forecast hours around departure, clamped to the forecast
  range.
- **Horizontally:** bilinear between the four nearest grid points (weather and terrain).
- **Wind with height:** linear between the two wind heights above ground that bracket the point.
- **Pressure with height:** the surface (2 m) values plus every pressure level above the model
  ground form a column. Between two levels, `ln p`, temperature and humidity are linear in height,
  so pressure is exact for an isothermal layer. Beyond the column, temperature follows the
  standard lapse rate (6.5 K/km) and pressure the hypsometric equation
  `p = p₀ exp(−g Δz / (R_d T̄_v))`.
- **Air density (moist air):** `ρ = p / (R_d T_v)`, with virtual temperature
  `T_v = T (1 + 0.608 q)` and `R_d = 287.05 J/(kg K)`. Humid, hot or high air is thinner.

## 6. Path planning (`server/src/planner.rs`)

### 6.1 Energy cost of a straight segment

The planner uses the rotary-wing power model of Zeng, Xu and Zhang (IEEE TWC 2019) for a 2 kg
quadcopter:

`P(V) = P₀ (1 + 3V²/U_tip²) + Pᵢ (√(1 + V⁴/(4v₀⁴)) − V²/(2v₀²))^½ + ½ d₀ ρ s A V³`

(blade profile, induced and parasite power). Extensions:

- **Density:** fixed-pitch rotors spin faster in thin air, so hover power grows as `1/√ρ` and
  available thrust falls in proportion to `ρ`. A segment needing more than 80% of the available
  thrust is rejected.
- **Climb:** adds `W v_z / 0.8`.
- **Gusts:** power is multiplied by `1 + 0.3 × (gust − mean wind) / airspeed`.
- **Wind triangle:** for each airspeed from 2 to 20 m/s (1 m/s steps), the crosswind is cancelled
  by crabbing, and the ground speed along the track is `tailwind ± √(V_a² − crosswind²)`. The
  airspeed and direction with the least energy (`power × time`) wins. This is what makes
  headwind, tailwind and crosswind change the cost.
- A segment is split into pieces of at most 10 m. Each piece must stay inside the box and between
  30 m and 120 m above the terrain, and each piece's cost uses the wind and density at its middle.

### 6.2 RRT* (optimal rapidly-exploring random tree)

Each leg runs from waypoint *k* to *k+1*, both at 50 m above ground.

1. Start a tree at the start point.
2. Repeat 2,500 times:
   1. Sample a random point in the box at a random height of 30–120 m above ground. With
      probability 0.1, sample the goal instead (goal bias).
   2. Find the nearest tree node and step toward the sample by at most one step
      (`side / 12`, clamped to 80–500 m).
   3. **Choose parent:** among up to 24 nodes within two steps, connect the new node to the one
      giving the lowest total energy from the start, using only flyable segments.
   4. **Rewire:** for each of those neighbors, if reaching it through the new node costs less
      energy, change its parent and update the costs of its whole subtree.
3. Among the nodes within two steps of the goal that can reach it, pick the one with the lowest
   total energy, and trace parents back to the start.

The random seed is an FNV-1a hash of the trip id and leg number, so the same trip and weather
always give the same path.

### 6.3 Shortcut smoothing

From each point, jump to the farthest later point whose straight segment costs no more energy
than the path in between. This removes RRT*'s zig-zags without giving up energy.

### 6.4 Mission samples

The final mission is a vertical takeoff to the first waypoint, every leg, and a vertical landing.
It is cut into steady-flight samples of at most 50 m. Each sample stores its time, duration,
heading, air-relative velocity, climb rate, wind, gust, height above ground and air density.
These samples are what the drone design flies.

## 7. Drone design (`server/src/design/`)

### 7.1 Parts catalog (`catalog.rs`)

Six CSV files in `catalog/`: propellers, motors, ESCs, batteries, frames and avionics. They are
read and validated (unique ids, positive values, sane cell counts) on every design request. The
app never writes them; edit the files directly.

### 7.2 BEMT: blade element momentum theory (`bemt.rs`)

For one propeller at a given speed and axial inflow:

1. Split the blade from 15% of the radius to the tip into 24 elements. Chord tapers toward the
   tip; pitch angle comes from the propeller's geometric pitch: `atan(pitch / (2πr))`.
2. **Blade element:** each section sees axial speed `V + vᵢ` and tangential speed `Ωr`, giving
   inflow angle `φ`. Angle of attack is `θ − φ`. Lift `c_l = 5.7 (α + 0.05)`, capped at 1.2
   (stall), and drag `c_d = c_d0 + 0.02 c_l²` (plus a post-stall term). These are resolved into
   thrust and torque.
3. **Momentum:** the annulus at radius `r` gives thrust `4πrρ(V + vᵢ) vᵢ F`.
4. **Prandtl tip loss:** `F = (2/π) acos(exp(−B(1 − r/R) / (2 (r/R) sin φ)))`.
5. **Balance:** the induced velocity `vᵢ` at each element is found by bisection so that blade
   thrust equals momentum thrust. Thrust and torque are summed over the elements.
6. **Tables:** this runs once per propeller, for advance ratios `J = V/(nD)` from 0 to 1.2 in
   steps of 0.02, and is stored as thrust and power coefficients `C_T`, `C_P`. After that,
   `T = C_T ρ n² D⁴` and `P = C_P ρ n³ D⁵` are a table lookup, and the speed for a required
   thrust is found by bisection (up to 30,000 rpm).

### 7.3 Electrical chain (`electric.rs`, `powertrain.rs`)

- **Motor:** torque constant `K_t = 60 / (2π K_v)`; current `I = Q / K_t + I₀`; voltage
  `V = rpm / K_v + I R`.
- **ESC:** battery-side power is `P_motor / η`.
- **Battery:** open-circuit voltage `cells × 3.7 V`. The current that delivers power `P` through
  internal resistance `R` solves `V I − R I² = P`, giving `I = (V − √(V² − 4RP)) / (2R)`.
  Terminal voltage sags to `V − I R`. Pack energy drawn counts the internal losses.
- **Limits:** motor and ESC current ratings, the battery's C-rating current, and the motor voltage
  must fit within 95% of the sagged battery voltage.
- **Maximum state:** the fastest speed all four rotors can hold together within every limit, by
  bisection.

### 7.4 Airframe, forces and the quad-X mixer (`airframe.rs`, `flight.rs`)

- **Steady loads:** body drag `D = ½ ρ C_D A V_air²`. The thrust vector tilts to balance weight
  and drag, `T = √(W² + D²)`. Air passes through the tilted disks at the component of the flight
  velocity along the thrust, which is the BEMT inflow.
- **Drag moment:** drag acts 3 cm above the center of gravity, so it pitches and rolls the drone.
  Drag is rotated into body axes using the heading.
- **Mixer:** four rotors at `(±a, ±a)`, where `a = arm / √2`. Each rotor makes
  `T/4 − M_x·y/(4a²) + M_y·x/(4a²)`, cancelling the drag moment. Diagonal pairs spin in opposite
  directions, so yaw stays balanced. This is why front, rear, left and right rotors run at
  different speeds in headwind and crosswind.
- **Fit:** a propeller must be allowed by the frame and clear its neighbor (`arm × √2`) by 2 cm.

### 7.5 Gust and turbulence tolerance (`tolerance.rs`)

- **Dryden turbulence (MIL-F-8785C, low altitude):** `σ_w = 0.1 × wind`, and
  `σ_u = σ_w / (0.177 + 0.000823 h)^0.4` (h in ft). Length scales: `L_w = h`, and
  `L_u = h / (0.177 + 0.000823 h)^1.2`.
- **Required:** the horizontal gust to withstand is the airspeed plus the larger of the forecast
  gust excess and `3σ_u`. The vertical gust to withstand is `3σ_w`.
- **Horizontal tolerance:** the largest headwind or diagonal wind (bisection up to 40 m/s) the
  drone can hold against with every rotor under 80% of its maximum thrust. 20% is kept for
  attitude control.
- **Vertical tolerance:** the strongest downdraft for which the BEMT thrust with that inflow
  still carries the weight with the 20% reserve.

### 7.6 Checking one design (`search.rs`, `mission.rs`)

Checks run cheapest first, stopping at the first failure:

1. **Compatibility:** battery cells within the motor and ESC ratings, and the propeller within
   the motor's maximum size and fitting the frame.
2. **Thrust-to-weight:** at least 2 at the lowest air density on the route.
3. **Gust tolerance:** horizontal and vertical, as in 7.5.
4. **Fly the mission:** for every sample, compute steady loads, mix them to four rotor thrusts,
   find each rotor's speed from the BEMT table, then motor, ESC and battery current. Any rotor or
   current or voltage limit fails the design.
5. **Energy:** pack energy drawn must be within 80% of the battery capacity (20% landing
   reserve).

Takeoff mass is frame, four motors, four ESCs, four propellers, battery, avionics and **cargo**.

### 7.7 Genetic algorithm (`genetic.rs`)

- **Genome:** five genes, the indexes of the frame, motor, ESC, propeller and battery. The
  starter catalog has 37,800 combinations.
- **Fitness (minimized):** the cost of a feasible design. An infeasible design costs
  `cost + $10,000 × (stage + shortfall)`. `stage` counts how many checks it is from passing, and
  `shortfall` is how far it misses the check it fails. So any feasible design beats every
  infeasible one, and infeasible designs are still ranked by how close they are.
- **Per generation (population 64):**
  1. Keep the best 4 unchanged (elitism).
  2. Pick each parent as the fittest of 3 random members (tournament selection).
  3. Take each gene from either parent at random (uniform crossover).
  4. Replace each gene with a random part with probability 0.2 (mutation).
  5. Repair: a battery or propeller the other parts cannot use is swapped for a compatible one.
- **Stopping:** after 100 generations, or 20 generations without improvement.
- **Islands:** 4 independent populations with different seeds, sharing one cache of evaluations,
  so one population stuck in a poor region does not decide the result.
- **Local search:** each island's best design is refined by moving to the fittest design that
  differs in one part, or failing that in two parts (for example, a higher-voltage battery with
  motors rated for it), until no move is fitter.
- **Speed:** every design is evaluated once, cached, and evaluated in parallel (Rayon).
- **Check:** a unit test compares the GA with brute force over all combinations, at 0 and 1.5 kg
  of cargo and 6 seeds; the GA finds the same cheapest design while evaluating about 5–12% of the
  combinations.

### 7.8 Monte Carlo gust trials (`montecarlo.rs`)

The cheapest feasible designs (in price order) each fly the mission 200 times. One trial:

1. A unit-variance first-order Gauss-Markov process `z` per axis (east, north, up):
   `z ← ρ z + √(1 − ρ²) N(0, 1)`, with correlation `ρ = exp(−distance / L)` over the distance
   flown through the air. This gives gusts correlated over the Dryden length scales.
2. **Gust:** `z × σ` at the sample, with `σ` from Dryden (horizontal at least
   `(forecast gust − wind) / 3`). Scaling a unit state means a change of turbulence takes effect
   at once.
3. **Perturbed flight:** the drone flies the sample with its air-relative velocity and climb rate
   reduced by the gust.
4. **Failure:** the gust exceeds the drone's horizontal or vertical tolerance, a rotor or current
   limit is hit, or the pack energy goes past the 80% usable capacity.

Normal draws use Box-Muller. Trials use fixed seeds, so results are repeatable, and run in
parallel. A design needs at least 95% successful trials. Designs that fail are marked
"completes too few Monte Carlo gust trials". Trials continue down the price list until the best
design and 5 alternatives pass.

### 7.9 Cargo capacity (`mod.rs`)

For the best design and each alternative, the heaviest cargo is found in two steps:

1. Bisection for the largest cargo that passes the nominal checks (up to 50 kg).
2. Below that, bisection to 0.01 kg for the largest cargo that also passes the 95% Monte Carlo
   requirement.

### 7.10 Rotor-speed schedule

The best design flies every mission sample once more. Each row of `rotor_speeds.csv` has the
time, leg, position, heading, airspeed, wind, air density, total thrust, the rpm and current of
rotors 1–4 (ArduPilot quad-X order: 1 front-right, 2 rear-left, 3 front-left, 4 rear-right),
battery current and voltage, power, energy used and battery remaining. `configurations.csv` lists
every design the GA evaluated, cheapest feasible first, with its parts, cost, mass, margins, gust
tolerances, success probability and the reason it failed, if it did.

## 8. Data lifecycle

| Event | Effect |
|---|---|
| Trip deleted | Its weather store and design files are deleted. |
| Bounding box changed | Weather store and design files are deleted. |
| Waypoints changed | Design files are deleted (weather kept). |
| New weather saved | The old design is deleted only after the new store is written. |
| Plan path | Writes `mission.json`, which the Drone page designs from. |
