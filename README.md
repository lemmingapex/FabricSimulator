# FabricSimulator

Simulates cloth (and ropes and jelly) using the physics of springs.

By Scott Wiedemann. A headless, tested physics core; seven integrators including an
implicit solver; eleven scenes; mouse interaction, tearing, wind, collisions, OBJ export
and a benchmark tool.

![Scenario gallery](docs/images/gallery.png "Classic, curtain, flag, tablecloth, drape, tearing (strain view), trampoline, jelly (springs view), rope bridge")

## Features

- **Mass-spring cloth** with structural, shear and bend springs, spring damping, gravity, air drag and
  **aerodynamic wind** (smooth, seeded gusts).
- **7 integrators**: Forward Euler, Symplectic Euler, Trapezoidal, Velocity Verlet, RK4, **adaptive RK45**
  (Dormand–Prince) and **implicit Euler** (Baraff–Witkin with a conjugate-gradient solver) for stiff cloth
  and large time steps.
- **11 scenarios**: classic cloth with five pin styles, curtain with wrecking ball, flag, tablecloth, drape,
  tearing, trampoline, 3D jelly cube, rope and rope bridge, pendulum, random chain.
- **Collisions** with spheres (animated too), planes and boxes, with friction; optional **self-collision**.
- **Tearing**: springs snap past a strain limit and the mesh opens up.
- **Interaction**: grab and drag the cloth with the mouse, pause/step, change integrator, time step and resolution live.
- **Visualisation**: smooth surfaces (Loop subdivision + per-pixel fabric lighting), 4× anti-aliasing, floor shadows,
  springs and particles views, **strain heat-map**, HUD.
- **Headless `fabricsim` tool**: run any scene without a window, export **OBJ sequences** (e.g. for Blender),
  dump per-step **CSV** diagnostics, and **benchmark** the integrators.
- **Tests**: 88 unit tests (convergence order, energy behaviour, stability, collisions, tearing…), sanitizer
  build, CMake/CTest smoke tests, and GitHub Actions CI on Linux, macOS and Windows.

## Build

Requires a C++17 compiler and CMake 3.21+. The GUI also needs OpenGL + GLUT; the physics core, `fabricsim` and
the tests need nothing else. There are no third-party libraries: vector and matrix math live in `src/core`.

| Platform | GUI dependencies |
|---|---|
| Debian/Ubuntu | `sudo apt-get install cmake freeglut3-dev libglu1-mesa-dev mesa-common-dev` |
| macOS | `brew install cmake` (OpenGL and GLUT ship with the Xcode command-line tools) |
| Windows | freeglut (e.g. via vcpkg) for the GUI; core/CLI/tests build with MSVC out of the box |

The build uses CMake presets (`CMakePresets.json`), which IDEs such as VS Code, CLion and Visual Studio pick up
automatically.

```sh
cmake --preset release            # configure (once)
cmake --build --preset release    # build; binaries land in build/release/
ctest --preset release            # unit tests + a smoke run of every scenario
```

Use another preset by swapping its name into all three commands, e.g. `sanitize` to run the tests under
AddressSanitizer + UBSan.

| Preset | Output | Contents |
|---|---|---|
| `release` | `build/release` | GUI, CLI, tests (optimised) |
| `debug` | `build/debug` | same, with debug info and no optimisation |
| `sanitize` | `build/sanitize` | CLI and tests with ASan + UBSan |
| `headless` | `build/headless` | no OpenGL: core, CLI, tests (e.g. Windows without freeglut, CI) |

## Run it

```sh
build/release/FabricSimulator                                    # the classic scene
build/release/FabricSimulator .04 15 RungeKutta4                 # shorthand: [Step Size] [System Size] [Integrator]
build/release/FabricSimulator --scenario flag --variant 1        # a flag in a gale
build/release/FabricSimulator -s tear --view strain              # watch stress build up, then tear
build/release/FabricSimulator -s drape -n 50 -i implicit --dt 0.01 # high-res cloth with the implicit solver
build/release/FabricSimulator --help
```

| Option | Meaning |
|---|---|
| `-s, --scenario NAME` | scene to load (name or number, see below) |
| `-i, --integrator NAME` | `RungeKutta4`, `SymplecticEuler`, `Verlet`, `Trapezoidal`, `ForwardEuler`, `RK45`, `Implicit` (prefixes like `F`, `T`, `R`, `I` work) |
| `-n, --size N` | particles per side |
| `--variant K` | scene variant (e.g. classic pin style 0–4) |
| `--dt S` | time step in seconds (each scene has a stable default) |
| `--seed N` | random seed for wind gusts and the random chain |
| `--wind`, `--tear`, `--self-collision`, `--driver` | start with these toggled on |
| `--view shaded\|springs\|particles\|strain` | initial view (GUI) |
| `--smooth N` | surface smoothing, 0–3 subdivision levels (GUI, default 2) |
| `--screenshot F.bmp --steps N` | simulate N steps, save one frame and exit (GUI) |

### Controls

| Input | Action |
|---|---|
| Left-drag on cloth | grab and pull the cloth |
| Left-drag on background | rotate camera |
| Shift + left-drag, middle-drag | pan |
| Right-drag, Alt + left-drag, scroll wheel, trackpad scroll or pinch, `+` / `-` | zoom |
| `1`–`9`, `0` | choose a scenario (`c` random chain, `f` classic) |
| `r` | reset the scene |
| `t` | next variant (classic: next fixed-point style) |
| `↑` / `↓` | increase / decrease resolution (rebuilds the scene) |
| `p` / `n` | pause / single step |
| `i` / `I` | next / previous integrator |
| `[` / `]` | halve / double the time step |
| `←` / `→` | slower / faster playback |
| `w` | toggle wind |
| `s` | toggle sinusoidal movement of the pinned points |
| `x` | toggle tearing |
| `k` | toggle self-collision |
| `m` | render mode: shaded / springs / particles |
| `v` | strain colouring |
| `o` | surface smoothing level (0–3) |
| `g` | floor shadows |
| `e` | export the current frame as OBJ |
| `space` | reset camera |
| `h` / `` ` `` | help overlay / HUD |
| `Esc`, `q` | quit |

### Scenarios

| # | Key | Scene | Variants |
|---|---|---|---|
| 1 | `classic` | Cloth falling onto a ball | two corners, all edges, two edges, four corners, one corner |
| 2 | `curtain` | Curtain on a rod, wrecking ball swinging through it | rod, rings |
| 3 | `flag` | Flag on a pole in gusty wind (aerodynamic forces) | breeze, gale |
| 4 | `tablecloth` | Tablecloth settling over a table with friction | laid, dropped |
| 5 | `drape` | Cloth draping over a sphere onto the floor, self-collision on | centred, off-centre |
| 6 | `tear` | Tearing: a ball pushed through a framed sheet, or rip a curtain with the mouse | framed sheet, curtain |
| 7 | `trampoline` | Sheet pinned on all edges with a bouncing ball | — |
| 8 | `jelly` | 3D spring lattice ("wobbly gelatin") | drop, onto a sphere |
| 9 | `rope` | Rope with bending stiffness | swinging rope, rope bridge |
| 10 | `pendulum` | Spring pendulum | single, double |
| 11 | `chain` | Chain of randomly placed particles (seeded, reproducible) | — |

Every scene uses SI units: real gravity, masses in kilograms and a floor you can land on.

## Headless tool: `fabricsim`

```sh
build/release/fabricsim --list                                   # scenarios and variants
build/release/fabricsim -s flag --steps 1500                     # run and print a summary
build/release/fabricsim -s drape --steps 1500 --export out/drape.obj --export-every 10 # OBJ sequence for Blender
build/release/fabricsim -s tear --steps 3000 --csv tear.csv      # energy, strain, contacts, timing per step
build/release/fabricsim --benchmark                              # every integrator on 15², 30², 60² cloth
```

Exit status is 2 if the simulation becomes unstable, so it can be used in scripts and CI.

## Integrators at a glance

From `build/release/fabricsim --benchmark` (classic cloth, fixed dt = 5 ms, Apple M-series laptop):

| Integrator | Order | Force evals/step | 60×60 ms/step | Stable at 15² / 30² / 60²? |
|---|---|---|---|---|
| ForwardEuler | 1 | 1 | 0.11 | no / no / no |
| SymplecticEuler | 1 | 1 | 0.11 | yes / no / no |
| Trapezoidal | 2 | 2 | 0.21 | yes / no / no |
| Verlet | 2 | 2 | 0.21 | yes / no / no |
| RungeKutta4 | 4 | 4 | 0.43 | yes / yes / no |
| RK45 (adaptive) | 5(4) | ~8–26 | 3.1 | yes / yes / yes (subdivides itself) |
| Implicit | 1 | 1 + CG | 3.8 | yes / yes / yes, at almost any dt |

A finer cloth of the same size has lighter particles, so it is numerically stiffer: explicit methods need a
smaller step as resolution grows (each scene's default step already scales with resolution).

RK4 is the default. For large or stiff cloth, use **Implicit**; for cheap real-time runs at small steps, use
**SymplecticEuler**. See [docs/PHYSICS.md](docs/PHYSICS.md) for why.

## Project layout

```
src/core/   physics and math: Vec3, Mat4, ParticleSystem, Integrators, Colliders, Simulation, Builders,
            Scenarios, Options, MeshIO, Subdivision (smooth display mesh)
src/app/    GLUT viewer: main.cpp (input, HUD), Renderer, Camera
src/cli/    fabricsim headless runner
tests/      unit tests (tiny built-in harness, no dependencies)
docs/       PHYSICS.md, ARCHITECTURE.md, ROADMAP.md
```

## Documentation

- [docs/PHYSICS.md](docs/PHYSICS.md): the model, forces, integrators, stability and the implicit solver
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): how the code fits together and how to add scenes, forces, integrators
- [docs/ROADMAP.md](docs/ROADMAP.md): ideas for what to build next
- [CHANGELOG.md](CHANGELOG.md): release notes

## Credits

The implicit integrator follows Baraff & Witkin,
*Large Steps in Cloth Simulation* (SIGGRAPH 1998); the spring layout follows Provot, *Deformation Constraints in
a Mass-Spring Model to Describe Rigid Cloth Behavior* (1995).
