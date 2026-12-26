# drone_sim

An educational quadcopter simulator written in Rust with [Bevy](https://bevyengine.org).

Build a drone part by part, watch the air move around it in a GPU fluid simulation, fly it,
tune its flight controller, drain its battery, break it, jam it, spoof its GPS, help it fight
back, and plan missions for it or for a whole swarm. All the physics is written from scratch (no physics engine), so you can read
how each thing works.

![Building a drone](docs/build.jpg)

> **For learning only.** Part specifications are generic and illustrative, and results are
> not engineering predictions. Do not use them to design or fly a real aircraft. Jamming and
> spoofing exist purely as effects inside the simulation: the program contains no radio code.
> Interfering with real radio or GPS signals is illegal in many countries.

## Contents

- [Built with AI](#built-with-ai)
- [Getting started](#getting-started)
- [What you can do](#what-you-can-do)
- [Controls](#controls)
- [Things to try](#things-to-try)
- [How it works](#how-it-works)
- [Project layout](#project-layout)
- [Tests and accuracy](#tests-and-accuracy)
- [Limitations](#limitations)
- [How it was built](#how-it-was-built)
- [Contributing](#contributing)
- [License](#license)

## Built with AI

This project was built with AI: [Claude](https://claude.com), by Anthropic, working through
[Claude Code](https://claude.com/claude-code). Claude wrote the code, the tests and this
documentation. A person chose what to build and directed the work stage by stage.

Keep that in mind when reading the results. The tests check the program against theory and
against itself, and were written by the same AI as the code. Bug reports and independent review
are very welcome.

## Getting started

You need:

- A recent stable [Rust](https://rustup.rs) toolchain (1.97.1 or newer).
- A GPU with compute shader support. The wind tunnel uses about 400 MB of GPU memory.

```sh
git clone https://github.com/tomasamado97/drone_sim.git
cd drone_sim
cargo run --release
```

Always use `--release`: the flight physics runs 2000 steps per second and debug builds are slow.
The first build takes a while because it compiles Bevy.

**Platforms.** Developed and tested on macOS (Apple M1 Max) only. Bevy also supports Linux and
Windows, but this project has not been tried there. On Linux, install
[Bevy's system dependencies](https://github.com/bevyengine/bevy/blob/main/docs/linux_dependencies.md)
first. If you run the built binary directly instead of through `cargo run`, keep the `assets/`
folder next to it or set `BEVY_ASSET_ROOT` to the project folder.

In the app, press **Example build**, then open **Wind tunnel** or **Fly**.

## What you can do

The app has three screens: **Build**, **Wind tunnel** and **Fly**.

### Build

Choose a frame, motors, propellers, speed controllers (ESCs), battery, flight controller and an
optional payload. Move the battery and payload to shift the balance. The 3D model updates as
you go.

Live readouts show mass, centre of mass, moments of inertia, maximum thrust, thrust-to-weight
ratio, hover throttle and current, hover time, and downwash speed. Warnings appear for
mismatched or overloaded parts. **Save** and **Load** use a `drone.ron` file in the folder you
run the app from.

| Part | Choices |
|---|---|
| Frame | 3 inch compact, 5 inch freestyle, 7 inch long range |
| Motors | 1404 3800KV, 2207 2550KV, 2207 1950KV, 2807 1300KV |
| Propellers | 3x3 three-blade, 5x4.3 three-blade, 7x3.5 two-blade |
| ESCs | 20 A, 35 A, 50 A |
| Battery | 4S 850 mAh, 4S 1500 mAh, 6S 1100 mAh, 6S 3000 mAh Li-ion |
| Flight controller | Mini, Standard |
| Payload | none, action camera, sensor box |

### Wind tunnel

The drone is held still in a 1 m box of simulated air, computed on the GPU.

![Spinning blades leaving trails in the wind tunnel](docs/wind-tunnel.jpg)

- Set wind speed and direction, rotor thrust and height above the ground.
- See the flow as smoke particles, or as a slice (front, side or top) coloured by **speed**,
  **pressure** or **swirl** (how fast the air is turning).
- Rotors can be flat **disks** (faster) or **spinning blades**, which leave their own trails
  and tip vortices.
- Change the number of solver steps per frame, pause, or restart the air.

The air runs in slow motion, and the panel says by how much.

### Fly

Fly the drone you built, with wind, gusts, obstacles, ground contact and crashes. Turn the
flight controller off to feel why quadcopters need one. The **Instruments** window has these
tabs:

| Tab | What it shows |
|---|---|
| **Tuning** | PID gains and sensor delay, presets (Good, Sluggish, Bouncy, Shaky) and a step response test |
| **Battery** | Charge, voltage and current charts, a 1 to 20× faster drain, and your drone compared with each battery |
| **Efficiency** | Grams lifted per watt, and range against forward speed |
| **Faults** | Weak or dead motors, broken propellers, extra off-centre weight |
| **Sensors** | Gyro noise and drift, accelerometer noise, and charts of real motion against what the controller senses |
| **Mission** | A map for planning a route, simulating it and flying it, alone or as a swarm |
| **Signals** | Radio jamming, GPS jamming, GPS spoofing, failsafes and countermeasures |

### Mission planner

![Planning and flying a route](docs/mission.jpg)

On the **Mission** tab, click the map to add points, drag to move them and right-click to remove
them. Set each point's height, the cruise speed, and whether to come home at the end.

- **Simulate** flies the whole route ahead of time, with your present wind, faults and jammers,
  and reports the outcome, time, battery left and track.
- **Fly it** puts a fresh drone on the pad and lets the autopilot fly the route. Moving a stick
  takes over.

The map is an invented field, not a real place. Orange dots are 3 m posts, and the autopilot
does not avoid them. Routes are not saved when you close the app.

### Swarm mode

Tick **Swarm mode** on the **Mission** tab to send 2 to 12 copies of your drone along the route,
in a V, a line or a grid, with the spacing you choose. **Simulate** reports how many flew the
whole route, the closest any two came, and each drone's result, battery and distance from its
pad. **Fly it** shows them all in the air. The camera and instruments follow drone 1.

- Each drone has its own pad and flies the route that far to the side.
- They take route points together: each waits (up to 10 s) for the others it can still hear.
- Drones that touch crash.
- They all feel the same gusts, and there is no downwash between them.
- Broken motors and props affect drone 1 only, so you can see the rest carry on. Extra weight is
  carried by all.

### Jamming and spoofing

On the **Signals** tab, attacks can reach everywhere or only inside a circle that you place on
the mission map.

| Attack | What the drone does |
|---|---|
| Radio jammed | Stops hearing your sticks. Then carries on, returns home or lands, as you chose |
| GPS jammed | The autopilot has no position. It waits 5 s, then lands where it is. Manual flying still works |
| GPS spoofed | Believes the false position, flies to the wrong place and reports success |

#### Countermeasures

With these the drone can finish the mission instead of landing or going home. All are off until
you tick them, and **Protect the mission** turns on the lot.

| Countermeasure | Against | What it does | Where it fails |
|---|---|---|---|
| Frequency-hopping radio | Radio jamming | The jammer only gets through at half the distance | No help if it reaches everywhere |
| Reject position jumps | Spoofing | Ignores GPS that leaps | A slow pull passes |
| Check GPS against the camera | Spoofing | Compares GPS speed with the ground seen going by | A pull slower than about 0.3 m/s can pass |
| Navigate by camera without GPS | GPS jamming, caught spoofing | Carries on from the last trusted position | The position drifts, more the further it goes |
| Swarm shares position | GPS jamming, caught spoofing | A drone with GPS tells the others where they are | Needs the radio; a fooled drone fools the rest |

Once a spoofer is caught, that drone ignores GPS for the rest of the flight.

## Controls

| Action | Keyboard / mouse | PS5 gamepad |
|---|---|---|
| Orbit camera / zoom | Drag / scroll | |
| Climb and descend | W / S | Left stick up / down |
| Turn | A / D | Left stick left / right |
| Tilt to move | Arrow keys | Right stick |
| Reset | R | Options |
| Fail front-right motor, or repair all | F | Square |
| Switch camera | On-screen buttons | Triangle |
| Toggle altitude hold | On-screen checkbox | Circle |

Connect a PS5 controller with a USB cable or Bluetooth (hold Create + PS until the light
blinks). The **stick softness** slider makes the middle of the sticks less sensitive. Gamepad
support has been tested with simulated input only, so reports from real hardware are welcome.

## Things to try

1. **Feel the flight controller.** Fly, then untick **Flight controller** and try to hover.
2. **Break the tuning.** On **Tuning**, pick **Shaky** and watch the step response oscillate.
3. **Weigh it down.** Add the sensor box in Build and compare hover time and thrust-to-weight.
4. **Run it flat.** Set battery time to 20×, hover, and watch the voltage sag and then collapse.
5. **Lose a motor.** Hover and press F. Four motors control lift, pitch, roll and turn; with
   three there is no way to balance them all.
6. **Heat the motors.** On **Sensors**, pick **Bad** and watch the current. Then set Rate D to
   0 on **Tuning**: the D term amplifies gyro noise.
7. **Let the gyro drift.** Set drift to 4°/s and accelerometer trust to 0. The controller
   believes it is level while the drone tips over.
8. **Spoof a mission.** Load the example route, tick **Spoof it** and simulate. It reports
   "Route flown" and ends 20 m from home. Now press **Protect the mission** and simulate again.
9. **See tip vortices.** In the wind tunnel, choose spinning blades, the swirl view and the
   front slice.
10. **Find ground effect.** Lower the drone in the wind tunnel towards the floor.
11. **Jam half a swarm.** Fly a wide line, put a GPS jamming circle over one side, and compare
    with **Swarm shares position** on and off.

## How it works

Flight forces come from rotor formulas, **not** from the fluid simulation. The fluid is far too
slow and coarse to fly with, so it lives in the wind tunnel, where it shows the shape of the
flow.

```mermaid
flowchart LR
    P[Pilot sticks] --> C
    A[Autopilot] --> C[Flight controller]
    C -->|throttle| M[Motors, props, battery]
    M -->|forces| B[Rigid body]
    B --> S[Sensors and GPS]
    S --> C
    S --> A
```

### Flight

- **Rigid body** with six degrees of freedom, stepped 2000 times a second. World axes: +Y is
  up, and the drone starts facing -Z.
- **Mass properties** are summed from each part treated as a box, using the parallel axis
  theorem.
- **Propellers** use blade element momentum theory: the blade is cut into rings, and in each
  ring the lift of the blade is balanced against the momentum given to the air, with Prandtl
  tip loss. Thrust and torque are tabulated against climb speed.
- **Motors** are DC motors: back-EMF, winding resistance, idle current and spin-up inertia.
- **Battery** voltage follows a curve for LiPo or Li-ion cells and sags with current. Charge is
  current added up over time. The advice to land at 20 % is built in.
- **Also:** body drag, drag on the spinning rotors, gusting wind, spring-and-damper ground
  contact, and crashes above 3.5 m/s.

### Flight controller

Loops inside loops: stick → wanted tilt → wanted turn rate → wanted torque → four motor
throttles. An outer proportional loop sets the turn rate, and an inner PID loop achieves it,
with a gyro low-pass filter, anti-windup, and a mixer that puts staying level ahead of total
thrust. Altitude hold controls climb speed.

With imperfect sensors the controller no longer sees the truth. It adds up gyro readings to
estimate its tilt, and slowly corrects the result with the accelerometer (a complementary
filter).

### Navigation and attacks

A simple GPS receiver gives a slightly noisy position and velocity ten times a second. The
autopilot turns "go there" into stick movements, so the same flight controller does the flying.
Jamming removes the signal. Spoofing adds a false offset that grows at a chosen speed. The
camera countermeasure is modelled as the true ground speed with a small steady error, not as
image processing. A single drone is a swarm of one, and the simulate button runs the same code
as live flight, just without drawing it.

### Air

- **Lattice Boltzmann method** (D3Q19) on a 128³ grid with 7.8 mm cells, running as compute
  shaders. Each cell tracks how much air is moving towards each of its neighbours.
- Regularised collision, Smagorinsky turbulence model, Guo forcing, bounce-back on solid
  parts and a calming layer at the open edges.
- **Disks** spread each rotor's thrust over a flat circle (actuator disk). **Spinning blades**
  apply it along each blade where it is at that instant (actuator line), with a little sideways
  drag that makes the wake swirl.

## Project layout

```text
src/
  main.rs            app setup, the three screens, camera
  builder.rs         Build panel
  model.rs           3D meshes of the parts, generated in code
  fly.rs             Fly screen: input, physics loop, scene
  tune.rs            Instruments window: tuning, faults, sensors
  energy.rs          battery and efficiency tabs
  mission.rs         mission map, swarm and signals tabs
  chart.rs           small line charts drawn with egui
  tunnel.rs          Wind tunnel screen
  tunnel/solver.rs   GPU fluid solver
  physics/           plain Rust with no app code, unit tested
    parts.rs         part catalogue
    drone.rs         a build: mass, inertia, performance, warnings
    rotor.rs         propeller and motor models
    power.rs         battery, hover time, level flight
    flight.rs        rigid body, ground, wind
    pid.rs           flight controller and step test
    faults.rs        damage, noisy sensors, tilt estimate
    nav.rs           GPS, jamming, spoofing, countermeasures, autopilot
    swarm.rs         formations, collisions, route simulation
    tunnel.rs        what goes into the fluid grid
assets/shaders/      lbm.wgsl (solver), views.wgsl (slice and smoke movement),
                     smoke.wgsl (drawing), params.wgsl (shared)
```

Dependencies are deliberately few: `bevy`, `bevy_egui`, `serde` and `ron`.

## Tests and accuracy

```sh
cargo test --release
cargo clippy --release --all-targets
```

The solver tests run the real shaders, so they need a GPU.

| Check | Result on an Apple M1 Max |
|---|---|
| Flow between two plates against the exact parabola | within 0.06 % of peak speed |
| Disk rotor against momentum theory | 0.98× ideal at the disk, 2.00× far below (ideal: 1 and 2) |
| Spinning blades against a disk of the same thrust | 0.88× as much air moved just below |
| Hover current: formula against the flying drone | 3.70 A against 3.60 A |
| Level flight at 11.4 m/s: formula against the flying drone | 4.38 A against 4.27 A, same tilt |
| Fluid solver speed at 128³ | about 1 ms per step (2 billion cell updates per second) |

These checks show that the program agrees with theory and with itself. **It has not been
compared with measurements from a real drone.**

## Limitations

- The air flow is qualitative. A 5 inch blade spans only about 8 cells, so tip vortices come out
  blurry.
- Flight times and efficiency are likely optimistic compared with real drones.
- No translational lift (the power real rotors save at medium forward speed), and no vortex
  ring state: descending is treated like hovering.
- No ESC low-voltage cutoff, battery heating or ageing.
- The compass and height sensor are always perfect.
- Sensor noise is simple random noise.
- Jammers have a sharp edge instead of fading with distance, and the countermeasures are far
  simpler than real ones. The camera works at any height and over any ground.
- A swarm does not steer around its own drones; it only keeps in step.
- The autopilot does not avoid obstacles.

## How it was built

The project grew in stages, each one runnable before the next began:

1. App skeleton with an orbit camera and the three screens.
2. Drone builder with mass, inertia and thrust, and save/load.
3. Wind tunnel: the fluid solver, checked on known flows first, then rotors and views.
4. Free flight: rigid body, motors, wind and crashes.
5. PID flight controller with tuning charts, and gamepad support.
6. Battery model, discharge and efficiency charts.
7. Motor, propeller and weight faults, and imperfect sensors.
8. Mission planner with GPS and an autopilot.
9. Radio jamming, GPS jamming and GPS spoofing.
10. Spinning blades in the wind tunnel.
11. Swarm missions, and countermeasures against jamming and spoofing.

Some things learned on the way:

- **Making the solver fast.** Writing all 19 lattice directions out by hand, working out the
  wall flags once on the CPU, and saving velocity to a 3D texture once per frame took a solver
  step from 2.8 ms to 1.0 ms, and the wind tunnel from 40-48 to 120 frames per second.
- **Test against exact answers first.** A wrong weight in the forcing term was caught by the
  channel flow test before it could hide inside a pretty picture.
- **Blades need shorter time steps.** A blade tip moves much faster than the air. It has to
  stay well below the lattice's own speed of sound, so time runs about 2× slower with blades.
- **Noise costs power.** With bad sensors, the D term alone takes hover current from 3.4 A to
  7.8 A.
- **Landing is still flying.** The first autopilot stopped holding position while landing, and
  the wind carried it 20 m away.

## Contributing

Issues and pull requests are welcome.

- Keep physics in `src/physics/`, free of app code, and give new behaviour a test.
- Run the tests and Clippy (commands above) before opening a pull request.
- To add a part, add one line to `src/physics/parts.rs`. Keep specifications generic.
- Say in the pull request which platform you tried.

Ideas: Linux and Windows testing, saving missions, obstacle avoidance, translational lift,
a fading jammer, and comparison with real measurements.

Unless you state otherwise, any contribution you intentionally submit for inclusion in this
project, as defined in the Apache-2.0 license, shall be dual licensed as below, without any
additional terms or conditions.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.
