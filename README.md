# intercept-sim

![CI](https://github.com/bashalak/intercept-sim/actions/workflows/ci.yml/badge.svg)

A C++ simulation of **missile interception** with a **synthetic infrared seeker
image generator** — modelling the full chain from optics to intercept:

```
optics → IR image → centroid detection → line-of-sight angle
       → tracking filter → proportional-navigation guidance → autopilot → intercept
```

Built from scratch to explore tactical guidance and seeker-image generation. Every
result is validated against analytic theory or measured statistically; the
accompanying document [`docs/proportional_navigation.tex`](docs/proportional_navigation.tex)
derives all of it from first principles.

### What the seeker sees during an intercept

![Seeker frames, early to late](assets/frames.png)

Frames from the onboard IR seeker during a closed-loop engagement (early → late).
The gimballed seeker keeps the target centred; as the interceptor closes, the
target brightens (∝ 1/R²) and the lock sharpens — the seeker is most accurate
exactly when it matters.

### The engagement, and the key results

![Engagement trajectory](assets/engagement.png)

![Headline studies](assets/results.png)

*Left:* miss distance falls off a cliff once the interceptor can no longer
out-accelerate a 10 g weaving target. *Middle:* the filter's bandwidth–noise
trade-off — too little smoothing is noisy, too much lags the maneuver.
*Right:* under realistic seeker noise, plain PN beats augmented PN, because
estimating target acceleration well enough for APN is hard.

## Interactive demo

An interactive **scenario editor and air-defense sandbox** (raylib). Place the
radar, the interceptor site, and the ballistic threat's launch and aim points
anywhere on 3D terrain, set speeds and altitudes, and fire — then watch the
engagement play out live across four views: a **3D scene** (terrain,
trajectories, radar-coverage shading), the **IR seeker image**, a **PPI radar
scope** (both tracks), and a **threat range-to-target plot**.

Behaviours modelled:
- **Ballistic threat** — gravity + drag, unguided; choose a **lofted or
  depressed** launch (the two angles that reach the same aim point).
- **Detection-triggered defense** — the interceptor launches *only* when the
  radar actually detects the threat, so a low attacker can slip through by
  hiding in terrain until it's too late.
- **Radar-midcourse → IR-terminal handover**, with a **terrain-aware**
  interceptor that climbs over ridges.
- **Line-of-sight masking** — hills block the seeker *and* the (elevated) radar;
  everything (including ground impacts) is geometry-consistent.

![Interactive demo](assets/demo.png)

The demo requires [raylib](https://www.raylib.com/) (5.0). On Ubuntu 22.04, build it from source:

```bash
sudo apt install -y build-essential git cmake libasound2-dev libx11-dev \
  libxrandr-dev libxi-dev libgl1-mesa-dev libglu1-mesa-dev libxcursor-dev libxinerama-dev
git clone https://github.com/raysan5/raylib.git && cd raylib && git checkout 5.0
mkdir build && cd build && cmake -DBUILD_SHARED_LIBS=ON .. && make -j$(nproc)
sudo make install && sudo ldconfig
```

Then build and run (raygui is vendored in `demo/`):

```bash
cmake -B build && cmake --build build
./build/demo
```

Controls: **keys 1–4** select radar / site / threat / aim then **click the
terrain** to place it; **SPACE** launches the threat; **T** toggles
lofted/depressed trajectory; **right-drag** orbits, **wheel** zooms; **C**
toggles the radar-coverage overlay; **F12** screenshots; **R** re-arms; **ESC** quits.

CMake only builds the demo if raylib is found, so `sim`, `seeker`, and the tests
still build (and CI still passes) without it.

> **WSL note:** WSLg routes OpenGL through a D3D12 bridge that can crash on
> buffer swap. The demo forces Mesa's software renderer
> (`LIBGL_ALWAYS_SOFTWARE=1`) from within the program, so it runs out of the box.

## What it does

- **3-DOF engagement simulation** — target and interceptor as point masses in 3D,
  integrated with a generic RK4 stepper. Targets can fly ballistically (with drag
  and an exponential atmosphere) or **weave** to evade.
- **Guidance laws** — pure geometry through **Proportional Navigation (PN)** and
  **Augmented PN (APN)**.
- **Realistic interceptor** — acceleration (g) limits and first-order **autopilot
  lag**.
- **Sensor model** — noisy line-of-sight measurements, a **100 Hz digital guidance
  loop** (zero-order hold) over a 1000 Hz plant.
- **Target state estimation** — an **α-β-γ tracker** estimating target position,
  velocity, and acceleration from noisy measurements (no cheating with truth).
- **Monte Carlo evaluation** — mean miss, CEP, and hit probability over many runs.
- **IR seeker image generator** — a **pinhole camera**, 1/R² point source blurred
  by a **Gaussian PSF**, with **Poisson shot noise**, Gaussian read noise, and
  clutter; **centroid detection** recovers the line of sight, closing the loop on
  a rendered image.

## Build

```bash
cmake -B build
cmake --build build
```

Produces two executables: `build/sim` (the engagement) and `build/seeker` (the
standalone image generator).

## Run

```bash
# Engagement. Args: N a_max tau apn sigma filter theta ntrials use_image img_scale
./build/sim 4 150 0.3 0 20 1 0.97 1          # single run, PN + filter, writes engage.csv
./build/sim 4 150 0.3 0 20 1 0.97 1000       # 1000-run Monte Carlo (mean / CEP / hit prob)
./build/sim 4 150 0.3 0 20 1 0.97 1 1 1e10   # closed loop on a rendered seeker image

python scripts/plot.py                        # plot the engagement trajectory
python scripts/envelope.py                    # hit-probability envelope vs seeker noise

# Standalone seeker image
./build/seeker 1e10                           # render a frame -> seeker.csv
python scripts/show_image.py                  # view it
```

## Selected results

All produced by the simulator and defended in the theory document.

- **Proportional Navigation** drives a ~1400 m straight-shot miss to sub-metre; the
  effective navigation constant is **N ≈ 3–5**, matching theory.
- **Interceptor agility:** against a 10 g weaving target there is a sharp
  miss-distance cliff at an acceleration limit ~1.1× the target's maneuver
  (idealised interceptor).
- **Autopilot lag** grows the miss monotonically; naive APN, feeding forward an
  *oscillating* target maneuver, degrades under lag by the phase angle
  arctan(ωτ) — and can do worse than plain PN.
- **Under realistic measurement noise**, PN on a filtered velocity beats honest
  APN decisively (Monte Carlo: 27.7% vs 11.8% hit probability at σ = 20 m),
  because estimating target acceleration well enough for APN is hard.
- **Image-guided intercept** (rendered seeker in the loop, gimballed) achieves a
  6.7 m miss and *beats* a fixed 20 m position-noise model — the seeker is
  range-adaptive, sharpening as the interceptor closes.

## Layout

```
src/vec3.hpp          3D vector math (operator overloading)
src/state.hpp         projectile state + RK4 operators
src/engagement.hpp    two-body target/interceptor state
src/integrator.hpp    generic templated RK4
src/main.cpp          engagement sim: guidance, realism, estimation, Monte Carlo
src/camera.hpp        pinhole camera model (projection)
src/seeker_image.cpp  standalone IR image generator
src/seeker.hpp        render + centroid detection -> LOS (used in the closed loop)
scripts/              matplotlib plotting and the Monte Carlo envelope
docs/                 full theory & derivations (LaTeX -> PDF)
```

## Theory

[`docs/proportional_navigation.tex`](docs/proportional_navigation.tex) is a
self-contained derivation of the whole project: engagement geometry, the
collision condition, PN and APN, realistic effects (saturation, autopilot lag),
state estimation (α-β / α-β-γ, the bandwidth–noise trade-off), Monte Carlo
statistics, and the seeker/image-formation model — with figures and the measured
results above. Compile with `pdflatex` (needs `texlive-pictures` and
`texlive-latex-extra` for the diagrams).
