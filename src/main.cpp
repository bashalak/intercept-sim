#include <iostream>
#include <fstream>
#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <random>
#include <vector>
#include <string>
#include "vec3.hpp"
#include "engagement.hpp"
#include "integrator.hpp"
#include "seeker.hpp"

// ---- Tunable parameters (set from the command line in main) ----
double N       = 4.0;    // navigation constant
double a_max   = 150.0;  // interceptor acceleration limit, m/s^2
double tau     = 0.3;    // autopilot time constant, s
bool   use_apn = false;  // false = plain PN, true = Augmented PN
double sigma   = 0.0;    // seeker measurement noise std-dev, metres
bool   use_image = false; // true = measure target from a rendered seeker image (M6)
double img_scale = 1.0e10;// target brightness for the seeker image (SNR knob)
bool   dump_frames = false; // dump a few seeker frames during a single image run
int    g_gstep = 0;         // guidance-call counter (for frame dumping)
int    g_frames_saved = 0;

// ---- Random number generator for measurement noise ----
// Fixed seed => reproducible runs (varying the seed per run comes in M5).
std::mt19937 rng(12345);
std::normal_distribution<double> gauss(0.0, 1.0);

// The HELD guidance command (zero-order hold): computed by the discrete
// guidance loop in main(), applied continuously by the plant in derivative().
Vec3 g_cmd{0.0, 0.0, 0.0};

// Target's weave acceleration at time t (perpendicular to its +y motion).
Vec3 targetAccel(double t) {
    double A_t = 100.0;   // amplitude, m/s^2 (~10 g)
    double w_t = 2.0;     // frequency, rad/s
    return {A_t * std::sin(w_t * t), 0.0, 0.0};
}

// ---- M4: target state estimator (alpha-beta-gamma tracker) ----
bool   use_filter = false;  // false = cheat with true target state; true = estimate it
double theta = 0.95;        // filter memory (0..1): higher = smoother but laggier

// Alpha-beta-gamma tracker: estimates the target's position, velocity AND
// acceleration from the stream of noisy position measurements, assuming a
// constant-acceleration model. The three correction gains are derived from a
// single "memory" parameter theta (critically damped design).
struct Tracker { Vec3 pos, vel, acc; bool started = false; };
Tracker trk;

void trackerUpdate(const Vec3& meas, double dt) {
    if (!trk.started) {                        // first measurement: seed position
        trk.pos = meas; trk.vel = {0,0,0}; trk.acc = {0,0,0};
        trk.started = true;
        return;
    }
    // Gains from one knob: higher theta -> smaller gains -> smoother, laggier.
    double a = 1.0 - theta*theta*theta;
    double b = 1.5 * (1.0 - theta*theta) * (1.0 - theta);
    double g = (1.0 - theta) * (1.0 - theta) * (1.0 - theta);

    // PREDICT using the constant-acceleration model.
    Vec3 pos_pred = trk.pos + dt*trk.vel + 0.5*dt*dt*trk.acc;
    Vec3 vel_pred = trk.vel + dt*trk.acc;
    Vec3 acc_pred = trk.acc;

    Vec3 resid = meas - pos_pred;              // how wrong was the prediction?

    // CORRECT all three states from the one residual.
    trk.pos = pos_pred + a * resid;
    trk.vel = vel_pred + (b / dt) * resid;
    trk.acc = acc_pred + (2.0*g / (dt*dt)) * resid;
}

// -------- GUIDANCE (discrete, sensor-based) --------
// Runs once per guidance update. Takes a NOISY measurement of the target,
// computes the PN/APN command, applies the g-limit, and returns it.
Vec3 guidance(const Engagement& s, double dt) {
    // Measure the target: either a simple Gaussian-noise model, or a full
    // rendered seeker image + centroid detection (M6 Step 4b).
    Vec3 tgt_meas;
    if (use_image) {
        // Gimballed seeker: aim the camera at the TRACKED target (fall back to
        // the heading until the tracker has started) so the target stays in the
        // field of view — real seekers gimbal to follow, they aren't strapped
        // to the airframe.
        Vec3 boresight = trk.started ? (trk.pos - s.int_pos) : s.int_vel;
        boresight = boresight / boresight.norm();
        std::string dumpPath;
        if (dump_frames && (g_gstep % 80 == 0) && g_frames_saved < 6)
            dumpPath = "frame_" + std::to_string(g_frames_saved++) + ".csv";
        ++g_gstep;
        bool ok;
        Vec3 los = measureLOS(s.int_pos, boresight, s.tgt_pos, img_scale, rng, ok, dumpPath);
        double range = (s.tgt_pos - s.int_pos).norm();     // range assumed known
        tgt_meas = s.int_pos + range * los;                // image-derived position
    } else {
        Vec3 noise{sigma * gauss(rng), sigma * gauss(rng), 0.0};
        tgt_meas = s.tgt_pos + noise;
    }

    Vec3 tgt_p, tgt_v;
    if (use_filter) {
        trackerUpdate(tgt_meas, dt);   // ESTIMATE target state from noisy measurement
        tgt_p = trk.pos;
        tgt_v = trk.vel;               // estimated velocity -- no longer cheating
    } else {
        tgt_p = tgt_meas;              // noisy position...
        tgt_v = s.tgt_vel;             // ...but TRUE velocity (the cheat)
    }

    // Interceptor knows its OWN state exactly; form the relative quantities.
    Vec3 r = tgt_p - s.int_pos;
    Vec3 v = tgt_v - s.int_vel;
    double range = r.norm();

    Vec3 u     = r / range;
    Vec3 Omega = cross(r, v) / dot(r, r);
    double Vc  = -dot(r, v) / range;

    Vec3 a_cmd = N * Vc * cross(Omega, u);      // plain PN
    if (use_apn) {
        // APN feed-forward: use the ESTIMATED target accel when filtering
        // (honest), or the true accel when cheating.
        Vec3 aT      = use_filter ? trk.acc : targetAccel(s.t);
        Vec3 aT_perp = aT - dot(aT, u) * u;
        a_cmd = a_cmd + 0.5 * N * aT_perp;
    }

    double a_mag = a_cmd.norm();
    if (a_mag > a_max) a_cmd = (a_max / a_mag) * a_cmd;   // g-limit
    return a_cmd;
}

// -------- PLANT (continuous dynamics) --------
// No guidance math here anymore: it flies the target and applies the HELD
// command g_cmd to the interceptor through the first-order autopilot lag.
Engagement derivative(const Engagement& s) {
    Vec3 tgt_acc = targetAccel(s.t);
    Vec3 dacc    = (g_cmd - s.int_acc) / tau;   // achieved accel chases held command
    return { s.tgt_vel, tgt_acc,
             s.int_vel, s.int_acc,
             dacc,
             1.0 };
}

// One full engagement with a given noise seed. Returns the miss distance.
// writeCsv=true dumps the trajectory to engage.csv (for a single run / plotting).
double runEngagement(unsigned seed, bool writeCsv) {
    rng.seed(seed);        // this run's noise realization
    gauss.reset();         // clear any cached normal draw
    trk.started = false;   // reset the estimator
    g_gstep = 0; g_frames_saved = 0;   // reset frame-dump counters

    Engagement s;
    s.tgt_pos = {5000.0, 0.0, 0.0};
    s.tgt_vel = {0.0, 300.0, 0.0};        // target crosses upward at 300 m/s
    s.int_pos = {0.0, 0.0, 0.0};
    double int_speed = 1000.0;
    Vec3 los0 = s.tgt_pos - s.int_pos;
    s.int_vel = int_speed * (los0 / los0.norm());

    double dt   = 0.001, t = 0.0;     // physics step (1000 Hz)
    int    sub  = 10;                 // physics steps per guidance update
    double dt_g = sub * dt;           // seeker/guidance period = 0.01 s (100 Hz)
    long   step = 0;
    double miss = 1e9, prev_range = 1e18;

    std::ofstream out;
    if (writeCsv) { out.open("engage.csv"); out << "t,tx,ty,ix,iy,range\n"; }

    while (t < 20.0) {
        Vec3 rel = s.tgt_pos - s.int_pos;   // TRUE range (noise only affects the seeker)
        double range = rel.norm();

        if (writeCsv)
            out << t << "," << s.tgt_pos.x << "," << s.tgt_pos.y << ","
                << s.int_pos.x << "," << s.int_pos.y << "," << range << "\n";

        if (range > prev_range) break;
        prev_range = range;
        miss = std::min(miss, range);

        if (step % sub == 0)                 // seeker/guidance fires at 100 Hz...
            g_cmd = guidance(s, dt_g);       // ...compute command, then HOLD
        s = rk4_step(s, dt, derivative);     // plant integrates at 1000 Hz
        t += dt; step++;
    }
    return miss;
}

int main(int argc, char** argv) {
    if (argc > 1) N       = std::atof(argv[1]);
    if (argc > 2) a_max   = std::atof(argv[2]);
    if (argc > 3) tau     = std::atof(argv[3]);
    if (argc > 4) use_apn = (std::atoi(argv[4]) != 0);
    if (argc > 5) sigma      = std::atof(argv[5]);
    if (argc > 6) use_filter = (std::atoi(argv[6]) != 0);
    if (argc > 7) theta      = std::atof(argv[7]);
    int ntrials = 1;
    if (argc > 8)  ntrials   = std::atoi(argv[8]);
    if (argc > 9)  use_image = (std::atoi(argv[9]) != 0);
    if (argc > 10) img_scale = std::atof(argv[10]);

    std::cout << (use_apn ? "APN " : "PN  ")
              << (use_filter ? "[filter] " : "[cheat]  ")
              << (use_image ? "[IMAGE] " : "")
              << "N = " << N << "  a_max = " << a_max << " m/s^2  "
              << "tau = " << tau << " s  sigma = " << sigma << " m  ";
    if (use_filter) std::cout << "theta = " << theta << "  ";

    if (ntrials <= 1) {
        // Single run (fixed seed); writes CSV so you can still plot the trajectory.
        dump_frames = use_image;    // capture seeker frames on a single image run
        double miss = runEngagement(12345, true);
        std::cout << "Miss distance: " << miss << " m\n";
    } else {
        // Monte Carlo: many runs, each with a different noise seed.
        std::vector<double> misses;
        misses.reserve(ntrials);
        for (int i = 0; i < ntrials; ++i)
            misses.push_back(runEngagement(i + 1, false));

        double sum = 0.0;
        for (double m : misses) sum += m;
        double mean = sum / ntrials;

        std::sort(misses.begin(), misses.end());
        double cep = misses[ntrials / 2];             // median miss (CEP)

        double R_kill = 3.0;                          // proximity-fuze kill radius, m
        int hits = 0;
        for (double m : misses) if (m < R_kill) ++hits;
        double pHit = 100.0 * hits / ntrials;

        std::cout << ntrials << " runs:  mean = " << mean << " m   "
                  << "CEP = " << cep << " m   "
                  << "P(hit<" << R_kill << "m) = " << pHit << "%\n";
    }
    return 0;
}
