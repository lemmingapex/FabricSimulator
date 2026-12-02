# Fabric Simulator

Cloth, rope and jelly simulated with springs, running in your browser.

**[▶ Try it live](https://lemmingapex.github.io/FabricSimulator/)**

A tested C++ physics core compiled to WebAssembly, rendered with three.js: seven
integrators including an implicit solver, eleven scenes, mouse and touch interaction, tearing, wind,
collisions, shareable links and OBJ export.

![Scenario gallery](docs/images/gallery.png "Classic, curtain, flag, tablecloth, drape, tearing (strain view), trampoline, jelly (springs view), rope bridge")

## Features

- **Mass-spring cloth** with structural, shear and bend springs, spring damping, adjustable **spring
  stiffness**, gravity, air drag and **aerodynamic wind** (smooth, seeded gusts).
- **7 integrators**: Forward Euler, Symplectic Euler, Trapezoidal, Velocity Verlet, RK4, **adaptive RK45**
  (Dormand–Prince) and **implicit Euler** (Baraff–Witkin with a conjugate-gradient solver) for stiff cloth
  and large time steps.
- **11 scenarios**: classic cloth with five pin styles, curtain with wrecking ball, flag, tablecloth, drape,
  tearing, trampoline, 3D jelly cube, rope and rope bridge, pendulum, random chain.
- **Collisions** with spheres (animated too), planes and boxes, with friction; optional **self-collision**.
- **Tearing**: springs snap past a strain limit and the mesh opens up.
- **In the browser**: drag the cloth with mouse or finger, orbit/pan/zoom, live controls for every setting,
  **shareable links** that restore the scene, PNG and **OBJ download**, phone-friendly layout.
- **Rendering**: smooth surfaces (Loop subdivision in the core), physically based fabric with sheen, soft
  shadows, springs and particles views, **strain heat-map**.
- **Tests**: 86 native unit tests (convergence order, energy behaviour, stability, collisions, tearing…) with
  sanitizers, plus a Node smoke test of the WebAssembly module; GitHub Actions CI.

## Run it locally

Requires [Node.js](https://nodejs.org) 20+, [Emscripten](https://emscripten.org) and CMake 3.21+
(macOS: `brew install emscripten cmake`).

```sh
cd web
npm install
npm run dev        # compiles the C++ core to WebAssembly, then serves the app with hot reload
```

| Command (in `web/`) | What it does |
|---|---|
| `npm run dev` | build the WebAssembly module and start the dev server |
| `npm run build` | build the WebAssembly module, type-check, and bundle the static site into `web/dist/` |
| `npm run preview` | serve `web/dist/` locally |
| `npm run smoke` | run every scenario through the WebAssembly module in Node |
| `npm run wasm` | rebuild only the WebAssembly module (after changing C++) |

`web/dist/` is a static site (about 270 KB gzipped) that can be hosted anywhere, e.g. GitHub Pages.

### Native unit tests

The physics core is plain C++17 and is tested natively:

```sh
cmake --preset release && cmake --build --preset release && ctest --preset release
cmake --preset sanitize && cmake --build --preset sanitize && ctest --preset sanitize   # ASan + UBSan
```

## Using the app

| Input | Action |
|---|---|
| Drag on the cloth (mouse or touch) | grab and pull it |
| Drag elsewhere | orbit the camera |
| Right-drag, Shift + drag | pan |
| Scroll, pinch | zoom |
| `Space` | pause / resume |

Every other setting is in the side panel (a bottom sheet on phones). **Copy link** puts the scenario, variant,
resolution, integrator, seed, spring stiffness and view in the URL, so a link opens exactly that setup.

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

## Integrators at a glance

Classic cloth at a fixed 5 ms step:

| Integrator | Order | Force evals/step | Stable at 15² / 30² / 60²? |
|---|---|---|---|
| ForwardEuler | 1 | 1 | no / no / no |
| SymplecticEuler | 1 | 1 | yes / no / no |
| Trapezoidal | 2 | 2 | yes / no / no |
| Verlet | 2 | 2 | yes / no / no |
| RungeKutta4 | 4 | 4 | yes / yes / no |
| RK45 (adaptive) | 5(4) | ~8–26 | yes / yes / yes (subdivides itself) |
| Implicit | 1 | 1 + CG | yes / yes / yes, at almost any dt |

A finer cloth of the same size has lighter particles, so it is numerically stiffer: explicit methods need a
smaller step as resolution grows (each scene's default step already scales with resolution).

RK4 is the default. For large or stiff cloth, use **Implicit**; for cheap real-time runs at small steps, use
**SymplecticEuler**. See [docs/PHYSICS.md](docs/PHYSICS.md) for why.

## Project layout

```
src/core/   C++ physics and math: Vec3, ParticleSystem, Integrators, Colliders, Simulation, Builders,
            Scenarios, Subdivision, DisplayMesh (GPU-ready buffers), MeshIO (OBJ)
src/wasm/   JavaScript bindings (Emscripten embind)
web/        the web app: Vite + TypeScript + three.js
tests/      native unit tests (tiny built-in harness, no dependencies)
docs/       PHYSICS.md, ARCHITECTURE.md, ROADMAP.md
```

## Documentation

- [docs/PHYSICS.md](docs/PHYSICS.md): the model, forces, integrators, stability and the implicit solver
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): how the code fits together and how to add scenes, forces, integrators
- [docs/ROADMAP.md](docs/ROADMAP.md): ideas for what to build next
- [CHANGELOG.md](CHANGELOG.md): release notes

## Credits

The implicit integrator follows Baraff & Witkin, *Large Steps in Cloth Simulation* (SIGGRAPH 1998); the spring
layout follows Provot, *Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior* (1995).
Rendering uses [three.js](https://threejs.org).
