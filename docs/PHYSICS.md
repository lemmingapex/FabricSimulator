# Physics notes

This document describes the model implemented in `src/core/`. Notation: particle *i* has position
**x**ᵢ, velocity **v**ᵢ and mass *m*ᵢ; *h* is the time step.

## 1. State and equations of motion

The system is the first-order ODE

```
d/dt [x]   [   v    ]
     [v] = [ M⁻¹ F(x, v, t) ]
```

`State` stores `x` and `v` as two flat arrays (one entry per particle). The same struct holds derivatives,
so explicit integrators are written once for any system. `ParticleSystem::computeAccelerations` evaluates
**F**/m for every particle, and `evalDerivative` wraps it in the first-order form above.

### Kinematic particles

Pinned particles and the particle grabbed with the mouse are **kinematic**: their inverse mass is zero, so
forces never accelerate them. Before each step, `Simulation` gives each one the velocity that carries it to
its target over the step (`v = (target − x)/h`). Every integrator then moves it in a straight line, and after the
step it is snapped exactly onto the target. This one mechanism drives the pins, the sinusoidal "flapping"
driver and mouse dragging, and it behaves the same with every integrator.

The driver is a function of simulated time, `offset(t) = A·sin(φ + ω(t − t₀))`, so its speed does not depend
on how many force evaluations an integrator makes. Switching it off freezes the phase φ, which keeps the motion
centred on the anchors however often it is toggled.

## 2. Forces

| Force | Formula | Notes |
|---|---|---|
| Gravity | **F** = m**g** | g = 9.81 m/s² |
| Air drag | **F** = −c (**v** − **v**_air) | linear; drags towards the wind velocity when wind is on |
| Spring | **F**ₐ = −[k(ℓ − L) + k_d (**v**ₐ − **v**_b)·**n**] **n**, **F**_b = −**F**ₐ | ℓ = ‖**x**ₐ − **x**_b‖, **n** = (**x**ₐ − **x**_b)/ℓ |
| Aerodynamic | **F** = −c_aero · area · ((**v̄** − **v**_air)·**n̂**) **n̂**, split over the 3 vertices | per triangle; only the normal component |

**Springs** come in three kinds (Provot 1995): *structural* (grid neighbours) resist stretching, *shear*
(diagonals) resist in-plane shearing, and *bend* (two apart) resist folding. The dashpot term `k_d` damps
oscillation along the spring axis only, so it does not slow rigid motion. Coincident particles (ℓ ≈ 0) are
skipped instead of dividing by zero.

**Wind** is a smooth, deterministic field: a mean direction with travelling sine-wave gusts and a slow cross-swirl,
phase-shifted by the seed. Because it is smooth and deterministic, every stage of a multi-stage integrator sees
consistent forcing (random noise drawn per evaluation would destroy their accuracy), and runs are reproducible.

The **aerodynamic** term pushes a face only along its normal, so a sheet edge-on to the wind feels nothing.
That orientation dependence is what makes a flag flutter.

## 3. Integrators

| Integrator | Update | Order | Notes |
|---|---|---|---|
| Forward Euler | y ← y + h f(y) | 1 | unconditionally unstable for undamped oscillators (gains energy) |
| Symplectic Euler | v ← v + h a(x, v); x ← x + h v_new | 1 | symplectic: energy error stays bounded |
| Trapezoidal (Heun) | y ← y + h/2 [f(y) + f(y + h f(y))] | 2 | explicit predictor-corrector |
| Velocity Verlet | x ← x + hv + h²a₀/2; v ← v + h(a₀ + a₁)/2 | 2 | second-order, near-symplectic |
| RK4 | classic four-stage Runge–Kutta | 4 | the default |
| RK45 | Dormand–Prince 5(4) with embedded error estimate, FSAL | 5 | splits each step into adaptive substeps |
| Implicit | linearised backward Euler (Baraff–Witkin) | 1 | stable for any h on springs and drag |

The orders above are verified numerically by `Integrators.ConvergenceOrders`: the error is measured at h and h/2
on a harmonic oscillator, and the order is log₂ of the ratio.

### Stability

A spring of stiffness *k* between particles of mass *m* oscillates at ω ≈ √(k/m). A particle in a cloth grid has
about 12 springs, so the stiffest mode is around ω_max ≈ √(2 Σk / m). Explicit methods are stable only while
h·ω_max stays inside their stability region on the imaginary axis:

| Method | Limit on h·ω |
|---|---|
| Forward Euler, Trapezoidal | none: they grow without damping |
| Symplectic Euler, Verlet | about 2 |
| RK4 | about 2.8 |

**Refining a cloth of fixed size makes it stiffer numerically.** Each particle gets lighter (m ∝ 1/N²) while the
springs keep their stiffness, so ω_max ∝ N. The physical scenes therefore scale their default time step with
1/N, and the app picks a new step automatically when you change resolution. The implicit solver does not have
this limit.

The same reasoning applies to the **spring stiffness** slider: ω_max ∝ √k, so scaling every spring by *s* > 1
shrinks the step by √*s* (`Simulation::setStiffnessScale`) and keeps h·ω_max where the scene was tuned. Softer
springs (*s* < 1) would allow a longer step, but the step is left alone so collisions stay as accurate as before.

### Implicit Euler (Baraff & Witkin 1998)

Backward Euler, `v₁ = v₀ + h M⁻¹ F(x₁, v₁)`, linearised around the current state, gives a linear system for Δv:

```
(M − h ∂F/∂v − h² ∂F/∂x) Δv = h (F₀ + h ∂F/∂x · v₀)
```

For a spring with direction **n**, length ℓ and rest length L, the stiffness block is

```
K = k [ n nᵀ + max(0, 1 − L/ℓ) (I − n nᵀ) ]        (∂F_a/∂x_a = −K, ∂F_a/∂x_b = +K)
```

The `max(0, ·)` clamp drops the transverse term of compressed springs, which would otherwise make the matrix
indefinite (the standard fix of Choi & Ko). The spring dashpot contributes `k_d n nᵀ` to the damping block, and
linear drag contributes `c I`. The resulting matrix is symmetric positive definite, so it is solved with
**Jacobi-preconditioned conjugate gradient**. The solver is matrix-free: each spring stores one symmetric 3×3
block, `h k_d nnᵀ + h² K`. It is warm-started from the previous step's Δv. Kinematic particles are constrained to
Δv = 0 by zeroing their rows in every product (the "filter" of Baraff & Witkin). Aerodynamic and wind forces are
treated explicitly.

Implicit Euler damps motion numerically (`Integrators.EnergyBehaviour` checks this). That damping is the price
of stability: large steps look calmer than they physically should.

### Adaptive RK45

Each outer step of size h is split into substeps. A substep is accepted when the embedded 4th/5th-order error,
scaled by `atol + rtol·|y|` (both 10⁻⁴), is at most 1. The next substep size is multiplied by
`0.9·err^(−1/5)`, clamped to [0.2, 5]. The last accepted size is remembered between calls. Because of FSAL
(first same as last), an accepted substep costs six force evaluations, not seven.

## 4. Collisions

Collisions are resolved after integration, independent of rendering. For every dynamic
particle and every collider, `resolveCollisions` does the following:

1. If the particle is closer than `margin` to the surface (or inside it), project it to the surface plus
   `margin`. The margin stops the rendered triangles from cutting into the object between vertices.
2. Remove any velocity component into the surface, relative to the surface's own velocity (animated spheres
   carry the cloth with them).
3. Apply Coulomb-style friction: reduce the tangential speed by μ times the removed normal speed, without
   reversing its direction.

Colliders are a `std::variant` of sphere (optionally animated along a path; its velocity comes from finite
differences), plane and axis-aligned box. A box pushes the particle out through its nearest face.

**Self-collision** (optional) is particle-based. Particles are counting-sorted into a hashed uniform grid with
cell size equal to the contact radius (by default half the shortest structural rest length). Overlapping pairs
are separated in proportion to their inverse masses, and their approaching normal velocity is removed. This
stops folded cloth from passing through itself at vertices. It does not detect edges crossing triangles.

## 5. Tearing

With tearing on, any spring stretched beyond `(1 + tearStrain)·L` breaks after the collision pass. A broken spring
applies no force. Every triangle that has the spring's two particles as an edge is marked torn, which removes it
from rendering, from the aerodynamic forces and from OBJ export. Edges are found through a sorted
(edge-key → triangle) table that is built the first time a spring breaks. `topologyVersion()` increments whenever
triangles tear.

## 6. Units and constants

Everything is in SI units: metres, kilograms, seconds, g = 9.81 m/s². Cloth scenes spread a total mass (about
1 kg for a 2 m sheet) over their particles and use springs of roughly 20–120 N/m. Their default time step is
1/500 s, scaled by (reference resolution / actual resolution) so finer meshes stay stable. The pendulum uses 1 kg
bobs on 1 m springs; the chain uses 0.1 kg links.

## References

- D. Baraff, A. Witkin. *Large Steps in Cloth Simulation*. SIGGRAPH 1998.
- X. Provot. *Deformation Constraints in a Mass-Spring Model to Describe Rigid Cloth Behavior*. Graphics Interface 1995.
- K.-J. Choi, H.-S. Ko. *Stable but Responsive Cloth*. SIGGRAPH 2002.
- J. R. Dormand, P. J. Prince. *A family of embedded Runge–Kutta formulae*. J. Comp. Appl. Math. 1980.
