# intercept-sim — Missile Interception + IR Seeker Image Generation (C++)

A learning project modeled on the DGA-style job profile: C++ engineer who can
simulate missile/interceptor engagements AND generate the synthetic seeker
imagery used to test them. You write all the code; Claude explains each step.

**Reference books (both classics, both used by everyone in this field):**
- Zarchan, *Tactical and Strategic Missile Guidance* — THE book for Phases 2–4
- Zarchan & Musoff, *Fundamentals of Kalman Filtering* — Phase 4
- Ben Dickinson's YouTube series "Missile Guidance" follows Zarchan step by step (free)

**Rule of the project:** every phase ends with a plot and a number you can defend
(miss distance, hit probability, tracking error). Physics-style validation, always.

---

## M0 — Toolchain & skeleton (1 evening)

Goal: a C++ project that builds with CMake, runs, and dumps CSV you plot with matplotlib.

- Install: `sudo apt install build-essential cmake gdb`
- Layout:
  ```
  intercept-sim/
  ├── CMakeLists.txt
  ├── src/main.cpp
  ├── src/vec3.hpp        # your own 3D vector (operator overloading practice)
  └── scripts/plot.py     # matplotlib, you already know this
  ```
- Write `vec3.hpp` by hand: +, -, scalar *, dot, cross, norm. No Eigen yet —
  writing it teaches operator overloading, const-correctness, header-only design.
- Deliverable: program integrates projectile motion with RK4, writes `traj.csv`,
  Python plots the parabola. You've done this in Python 100 times — the point is
  doing it in C++ with a clean build system.

C++ skills: CMake, headers vs translation units, structs/classes, operator
overloading, `std::ofstream`, compiling with `-O2 -Wall -Wextra`.

## M1 — 3DOF target & interceptor kinematics (~1 week)

Goal: point-mass ballistic target + point-mass interceptor flying in 3D.

- Generic RK4 integrator templated on state size (your first template).
- Target models: (a) ballistic arc with quadratic drag + exponential atmosphere
  ρ(h) = ρ₀·exp(−h/H), (b) constant-velocity cruise target, (c) weaving target
  (sinusoidal lateral acceleration) — you'll need (c) later to stress guidance.
- Interceptor: point mass with commanded lateral acceleration (capped at n_max·g).
- Deliverable: 3D trajectory plots of target flyouts; interceptor flying straight.

C++ skills: templates, `std::array`, separating physics (models) from math
(integrator), a `SimConfig` struct read from a simple text/JSON config.

## M2 — Guidance laws: the heart of interception (~1–2 weeks)

Goal: make the interceptor actually hit. This is Zarchan chapters 2–6.

- Implement, in order:
  1. **Pure pursuit** (aim at where the target IS) — watch it lag and lose.
  2. **Proportional Navigation (PN)**: a_cmd = N·V_c·λ̇ — accel command
     proportional to line-of-sight rotation rate. The single most important
     equation in this domain. Derive λ̇ from relative position/velocity.
  3. **Augmented PN** (adds target-acceleration term) — beats the weaving target.
- Compute **miss distance** properly: interpolate closest approach between
  timesteps, don't just take the min of sampled distances.
- Studies to run (each one is a plot):
  - miss distance vs navigation constant N (classic result: N ≈ 3–5)
  - miss distance vs interceptor g-limit
  - PN vs pursuit vs APN against the weaving target
- Deliverable: engagement plots (both trajectories + intercept point), miss
  distance study plots. This is the moment it starts looking like the job ad.

C++ skills: polymorphism done right — `GuidanceLaw` abstract base class with
`PurePursuit`, `ProNav`, `AugmentedProNav` implementations; smart pointers;
enum class for scenario selection.

## M3 — Realism: autopilot lag, seeker limits, noise (~1 week)

Goal: the interceptor stops being a perfect math object.

- First-order autopilot lag: achieved accel follows commanded accel with time
  constant τ (a single extra ODE). Watch miss distance grow with τ — Zarchan's
  famous result.
- Seeker constraints: field-of-view cone, gimbal limit, minimum closing range
  (blind range). If target leaves FOV → guidance goes open-loop → often a miss.
- Measurement noise on LOS angle (angular glint/receiver noise) — first taste
  of stochastic simulation, `std::mt19937` + `std::normal_distribution`.
- Deliverable: miss distance vs autopilot τ; miss vs noise level (single runs —
  Monte Carlo comes in M5).

## M4 — Tracking filter (Kalman) (~1–2 weeks)

Goal: stop cheating. The interceptor no longer reads the target's true state;
it estimates it from noisy measurements.

- Start with an α-β filter (2 lines of code, builds intuition).
- Then a linear Kalman filter per axis (constant-velocity model), then
  constant-acceleration model for the weaving target.
- Feed the FILTERED state to PN instead of truth. Compare miss distances:
  truth vs raw noisy measurements vs Kalman output.
- Deliverable: tracking-error plots (estimate vs truth ± covariance envelope),
  miss distance comparison table.

This phase is pure gold for you: Kalman filtering is 100% linear algebra +
Gaussian statistics, and it also shows up in quant finance and every serious
engineering shop.

## M5 — Monte Carlo campaigns (~1 week)

Goal: single runs prove nothing with noise in the loop. Run 1000.

- Seed management, batched runs, one CSV row per engagement.
- **Hit probability vs launch range** → the "engagement envelope" plot.
- Miss-distance histograms & CEP (circular error probable).
- Parallelize with `std::thread` or OpenMP — measure the speedup.
- Deliverable: envelope plot + a short written analysis (portfolio piece).

C++ skills: RAII, threading, avoiding shared mutable state, timing/profiling.

## M6 — The image generator: synthetic IR seeker (~2–4 weeks, the differentiator)

Goal: the "générateur d'images" part of the job ad. The seeker no longer gets
angles for free — it gets an IMAGE, and must extract the target from it.
This is where your optics/physics background is a genuine unfair advantage.

- **Step 1 — pinhole camera model:** seeker-mounted camera; project target's
  3D position into pixel coordinates (rotation matrices / quaternions — you
  know this math cold from crystallography).
- **Step 2 — radiometry-lite:** target = hot point source, intensity ∝ 1/R².
  Render onto an N×N sensor grid through a Gaussian PSF (diffraction blur).
  You have literally already done PSF + grid physics in your BSE work.
- **Step 3 — sensor noise:** shot noise (Poisson), read noise (Gaussian),
  background clutter (sky gradient + random warm blobs).
- **Step 4 — close the loop:** centroid detection on the image → LOS angle
  estimate → PN guidance. Now image quality directly drives miss distance.
  Study: miss distance vs SNR, vs pixel count, vs blur.
- Deliverable: PNG frames of what the seeker "sees" during an engagement
  (write PPM from C++ or pipe to Python), plus the closed-loop study.

Stretch: render the target as an extended object (heated body + plume) with
OpenGL offscreen rendering — that's the actual tech stack of industrial image
generators (OKTAL-SE etc. used by DGA).

## M7 — Stretch goals (pick what's fun)

- Real-time 3D visualization with raylib or OpenGL.
- Interceptor vs MANEUVERING evasive target with simple evasion logic (game theory flavor).
- Two-stage interceptor with boost phase.
- Unit tests with Catch2; CI with GitHub Actions.
- Rewrite hot loops and compare `-O0` vs `-O2` vs `-march=native` (profiling story for interviews).

---

## Working agreement

- Baker writes the code and runs the commands; Claude explains concepts,
  reviews code, and unblocks — same mode as the DFT project.
- One git commit per working milestone, message says what was validated.
- Every phase: validate against something analytic first (e.g. PN against
  Zarchan's closed-form linearized miss distance formulas).
