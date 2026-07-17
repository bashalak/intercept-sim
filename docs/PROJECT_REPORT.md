# intercept-sim — Project Report & Build Guide

How a C++ missile-interception simulator with a synthetic infrared seeker image
generator was built from an empty folder, milestone by milestone. This document
is both a narrative of *how* it was done and a guide to reproduce it.

- **Repository:** https://github.com/bashalak/intercept-sim
- **Theory & derivations:** [`proportional_navigation.tex`](proportional_navigation.tex) (compiles to PDF)
- **Language / tools:** C++17, CMake, matplotlib (plots), Catch2 (tests), GitHub Actions (CI), raylib (interactive demo)

---

## 1. Motivation

The target was the skill set in a defence-industry job profile: a C++ engineer
who can (a) **simulate missiles and their interception** and (b) build the
**image generator** that produces the synthetic infrared imagery used to test a
seeker. The project builds both, end to end:

```
optics -> IR image -> centroid detection -> line-of-sight angle
        -> tracking filter -> proportional-navigation guidance -> autopilot -> intercept
```

## 2. Guiding principles

1. **Validate everything.** Every phase ends with a plot and a number that can
   be defended — either against a closed-form result or measured statistically.
2. **Separate physics from method.** The dynamics live in a `derivative()`
   function; the numerical integrator (RK4) never changes. Swapping the physics
   never touches the solver.
3. **Header-only engine.** The core (`vec3`, `state`, `engagement`,
   `integrator`, `camera`, `seeker`) is header-only, so any program — the
   batch sim, the tests, the interactive demo — reuses it by `#include`.
4. **Build up in milestones (M0–M7)**, each independently runnable.

---

## 3. The build, milestone by milestone

### M0 — Toolchain & RK4 skeleton

**Goal:** a C++ project that builds with CMake and integrates an ODE.

- Wrote `vec3.hpp` by hand (operator overloading, `dot`, `cross`, `norm`) — the
  exercise teaches const-correctness and header-only design.
- A generic, **templated RK4 integrator** (`integrator.hpp`) that works on any
  state type supporting `+` and scalar `*`.
- Integrated a projectile, wrote CSV, plotted with matplotlib.

**Validation:** launched at 100 m/s / 45° and recovered the analytic range
`v² sin(2θ)/g ≈ 1019 m` and flight time ≈ 14.4 s.

**Concepts:** CMake configure-vs-build, templates, operator overloading, RAII.

### M1 — 3-DOF kinematics

**Goal:** point-mass target and interceptor flying in 3D.

- Added quadratic **drag** with an **exponential atmosphere** `ρ = ρ₀e^(−h/H)`;
  the trajectory shortened and became asymmetric — the visible signature of drag.
- A **weaving target** via a time-augmented state (add `t` as a state variable
  whose derivative is 1), so time-dependent forces get full RK4 accuracy.
- A two-body `Engagement` state (target + interceptor). The templated RK4
  integrated it unchanged — the payoff of the generic design.

**Insight found:** a sinusoidal *acceleration* from rest produces a drifting,
not oscillating, path (double integral of a sine plus an initial-condition
offset).

### M2 — Guidance: Proportional Navigation

**Goal:** make the interceptor actually hit.

- A naive straight shot at the target's current position missed by ~1400 m.
- Implemented **Proportional Navigation**: `a_cmd = N·V_c·λ̇`, in vector form
  `a_cmd = N·V_c·(Ω × û)` with `Ω = (r×v)/(r·r)`, `V_c = −(r·v)/|r|`.
- The miss collapsed to sub-metre.

**Study & validation:** swept the navigation constant N. First-pass scatter
turned out to be a **timestep artifact** — the miss floor was set by `dt`. With
`dt = 0.001` the misses dropped ~10× and the physics separated from the numeric
noise. This "separate artifact from effect" judgment is central to trustworthy
simulation.

### M3 — Realism: limits, lag, noise

Took away the interceptor's "superpowers" one at a time.

- **Acceleration (g) limit.** Clamping the command produced a sharp
  **miss-distance cliff** — the interceptor must out-accelerate the target's
  maneuver by a margin (measured knee ≈ 1.1× for an otherwise-ideal interceptor;
  the textbook 3–5× margin appears once lag/noise are added).
- **Autopilot lag** (first-order, time constant τ): achieved acceleration chases
  the command. Miss grows with τ — the classic result.
- **Measurement noise** on the seeker, plus a **digital guidance loop**: guidance
  runs at 100 Hz with a zero-order hold over a 1000 Hz plant (multi-rate).

**Key finding (Augmented PN):** APN adds a target-acceleration feed-forward. It
helps at small lag but, against an *oscillating* maneuver under large lag, the
feed-forward arrives out of phase (by `arctan(ωτ)`) and can perform **worse**
than plain PN. Guidance quality and airframe dynamics are coupled.

### M4 — State estimation (the "stop cheating" milestone)

The interceptor only measures noisy *position* and must estimate velocity (and,
for APN, acceleration).

- Naive differencing amplifies noise by `1/Δt` — useless.
- Built a **predict–correct** estimator: first an **α-β** filter (constant-
  velocity model), then an **α-β-γ** filter (constant-acceleration model) that
  estimates position, velocity, and acceleration, controlled by one memory knob
  θ.
- Guidance then runs entirely on **estimated** quantities.

**Key finding:** estimating acceleration (two derivatives of noisy position) is
brutally noise-sensitive. A θ sweep gives a **U-shaped bandwidth-vs-noise
trade-off** (optimum ≈ 0.97). And crucially, feeding an estimated acceleration
into APN often does **net harm** — the injected noise costs more than the
anticipation buys.

### M5 — Monte Carlo evaluation

Single noisy runs are unreliable (a lucky seed beats an unlucky one), so
performance is measured over many runs.

- Refactored the engagement into `runEngagement(seed)`; ran 1000 trials per
  configuration; reported **mean miss, CEP (median), and hit probability**.
- **Result:** under σ = 20 m noise, plain **PN beats honest APN decisively**
  (27.7% vs 11.8% hit probability at a 3 m kill radius) — now a defensible,
  reproducible conclusion, not a lucky draw.
- Added an engagement-envelope script (hit probability vs seeker noise).

### M6 — The IR seeker image generator

The seeker no longer receives a position; it receives an **image** and must find
the target in it.

- **Pinhole camera** (`camera.hpp`): world point → camera frame → perspective
  divide `u = f·x_c/z_c`, with `f = (N/2)/tan(FOV/2)`.
- **Radiometry + PSF:** target = 1/R² point source blurred by a Gaussian
  point-spread function (diffraction).
- **Sensor noise:** Poisson **shot noise** (σ = √S), Gaussian **read noise**,
  plus background gradient and **clutter** blobs.
- **Centroid detection:** intensity-weighted centroid (sub-pixel), inverted back
  to a line-of-sight angle.
- **Closed the loop:** every guidance update renders a frame, detects the
  target, and guides on the recovered LOS.

**Findings:**
- A **detection cliff** — below a brightness threshold the target sinks into the
  clutter and the seeker locks onto a cloud.
- The rendered seeker is **range-adaptive**: error = angle × range, and both
  shrink as the interceptor closes (brightness ∝ 1/R²). The image-guided
  intercept (6.7 m) **beat** a fixed 20 m position-noise model.
- **Debug story — strapdown vs gimballed:** a camera fixed to the airframe loses
  a *leading* interceptor's target out of the field of view (a 248 m miss). Real
  seekers **gimbal** to the tracked estimate; doing so recovered the 6.7 m miss.

### M7 — Tests & CI

- **Catch2** unit tests: Vec3 algebra, RK4 vs the analytic projectile, camera
  centering, zero LOS rate on a collision course.
- **GitHub Actions** CI builds and runs the tests on every push (green badge).
- Developed on a branch, merged via **pull request** — the professional workflow.

### Interactive demo (raylib)

A real-time desktop app that turns the engine into an application:

- **3D orbit view** of the intercept, **live IR seeker panel** (the M6 generator
  rendering every frame), a **range-vs-time plot**, and **raygui sliders**
  (target/interceptor speed, N, target maneuver) with a Launch/Reset button.
- Built in phases D0 (window) → D1 (live sim) → D2 (3D) → D3 (IR panel) → D4
  (range plot) → D5 (controls).

---

## 4. Headline results

| Result | Value |
|---|---|
| PN vs naive straight shot | ~1400 m → sub-metre |
| Effective navigation constant | N ≈ 3–5 (reproduced) |
| Interceptor agility cliff (10 g weaver) | knee ≈ 110 m/s² |
| APN under autopilot lag | degrades by phase `arctan(ωτ)`; can lose to PN |
| Filter bandwidth–noise optimum | θ ≈ 0.97 (U-shaped) |
| PN vs APN under noise (1000-run MC) | 27.7% vs 11.8% hit probability |
| Image-guided intercept (gimballed) | 6.7 m (beats a fixed 20 m noise model) |

---

## 5. Software engineering

- **CMake** with multiple targets: `sim`, `seeker`, `tests`, and an *optional*
  `demo` (built only if `find_package(raylib)` succeeds, so CI without raylib
  still passes).
- **Header-only core** — one engine, reused by every program.
- **Catch2 + CTest + GitHub Actions** — automated tests on every push.
- **Git hygiene** — `build/`, data CSVs, and generated root images are ignored;
  portfolio images live in a tracked `assets/`. Feature work on branches, merged
  by PR.

---

## 6. Reproduce it

```bash
# core simulator + tests
git clone https://github.com/bashalak/intercept-sim && cd intercept-sim
cmake -B build && cmake --build build
ctest --test-dir build                 # run the unit tests

# a single engagement (writes engage.csv), then plot it
./build/sim 4 150 0.3 0 20 1 0.97 1
python scripts/plot.py

# Monte Carlo (mean / CEP / hit probability over 1000 runs)
./build/sim 4 150 0.3 0 20 1 0.97 1000

# closed-loop, image-guided engagement
./build/sim 4 150 0.3 0 20 1 0.97 1 1 1e10

# a standalone rendered seeker frame
./build/seeker 1e10 && python scripts/show_image.py
```

`sim` arguments: `N a_max tau apn sigma filter theta ntrials use_image img_scale`.

The interactive demo requires raylib — see the "Interactive demo" section of the
[README](../README.md) for the source build and run commands.

---

## 7. Debugging stories (the useful part)

Real engineering is the bugs. The instructive ones here:

- **Timestep artifact (M2).** The N-sweep scatter was numerical, not physical —
  the miss floor scaled with `dt`. Lesson: know your measurement's noise floor
  before ranking effects.
- **APN can hurt (M3/M4).** A "better" guidance law is worse when it feeds
  forward a delayed or noisy quantity. Theory that assumes perfect information
  doesn't survive real lag and noise.
- **Strapdown vs gimballed seeker (M6).** A leading interceptor doesn't point at
  its target; the camera must gimbal to track it (248 m → 6.7 m).
- **Detector saturation (demo).** A near-perfect intercept made the target's
  1/R² brightness overflow the Poisson mean and froze the app; clamping the
  pixel mean (physical well-capacity saturation) fixed it.
- **Environment gotchas.** WSLg's D3D12 GL bridge crashes on buffer swap (forced
  software rendering); raylib's master branch mis-links on CMake 3.22 (used the
  5.0 release tag); raylib's `Camera` typedef clashed with our struct (renamed to
  `PinholeCamera`).
- **Git workflow.** Pushing a branch is not the same as merging it — the pull
  request is the gate. And pushing CI workflow files needs a token with the
  `workflow` scope.

---

## 8. Possible extensions

- A "look through the seeker" camera mode in the 3D demo.
- A two-stage interceptor with a boost phase.
- An evasive, decision-making target (game-theoretic).
- A full Kalman filter (optimal, self-tuning gains) in place of α-β-γ.
- GPU-accelerated batch Monte Carlo.

---

*Every result in this report was produced by the simulator and can be
reproduced with the commands above.*
