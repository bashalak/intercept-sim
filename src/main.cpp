#include <iostream>
#include <fstream>
#include <algorithm>
#include "vec3.hpp"
#include "engagement.hpp"
#include "integrator.hpp"
#include <cstdlib>
#include <cmath>

double N = 4.0;   // navigation constant (set from command line in main)
double a_max = 150.0;   // interceptor accel limit, m/s^2 (set from command line)
double tau = 0.3;   // autopilot time constant, s (set from command line)
bool use_apn = false;   // false = plain PN, true = Augmented PN (set from command line)

Engagement derivative(const Engagement& s) {
    //Vec3 tgt_acc{0.0, 0.0, 0.0};      // target still flies constant-velocity
    // Target WEAVES: sinusoidal acceleration perpendicular to its +y motion.
    double A_t = 100.0;    // maneuver amplitude, m/s^2 (~10 g target)
    double w_t = 2.0;      // weave frequency, rad/s
    Vec3 tgt_acc{A_t * std::sin(w_t * s.t), 0.0, 0.0};
    // --- Proportional Navigation for the interceptor ---
    Vec3 r = s.tgt_pos - s.int_pos;   // line-of-sight vector
    Vec3 v = s.tgt_vel - s.int_vel;   // relative velocity
    double range = r.norm();

    Vec3 u     = r / range;                 // LOS unit direction
    Vec3 Omega = cross(r, v) / dot(r, r);   // LOS rotation-rate vector (lambda-dot)
    double Vc  = -dot(r, v) / range;        // closing velocity (+ = closing)

    Vec3 a_cmd = N * Vc * cross(Omega, u);   // plain PN command

    if (use_apn) {
        // Augmented PN: feed-forward the target's lateral acceleration so the
        // interceptor anticipates the weave instead of chasing it.
        Vec3 aT_perp = tgt_acc - dot(tgt_acc, u) * u;   // target accel perpendicular to LOS
        a_cmd = a_cmd + 0.5 * N * aT_perp;
    }

    double a_mag = a_cmd.norm();
    if (a_mag > a_max) a_cmd = (a_max / a_mag) * a_cmd;   // g-limit on the command

    // Autopilot lag: achieved acceleration chases the command.
    Vec3 dacc = (a_cmd - s.int_acc) / tau;

    return { s.tgt_vel, tgt_acc,
             s.int_vel, s.int_acc,   // velocity driven by ACHIEVED accel (s.int_acc)
             dacc,                    // rate of change of achieved accel
             1.0 };
}


int main(int argc, char** argv) {
    N = 4.0;                       // default
    a_max = 150.0;                 // default
    if (argc > 1) N     = std::atof(argv[1]);
    if (argc > 2) a_max = std::atof(argv[2]);
    if (argc > 3) tau   = std::atof(argv[3]);
    if (argc > 4) use_apn = (std::atoi(argv[4]) != 0);
    std::cout << (use_apn ? "APN " : "PN  ")
              << "N = " << N << "  a_max = " << a_max << " m/s^2  " << "tau = " << tau << " s ";

    Engagement s;

    // Planar engagement in the x-y plane (z stays 0 throughout).
    s.tgt_pos = {5000.0, 0.0, 0.0};
    s.tgt_vel = {0.0, 300.0, 0.0};        // target crosses upward at 300 m/s

    s.int_pos = {0.0, 0.0, 0.0};
    // NAIVE aim: point straight at where the target IS right now, fly at 1000 m/s.
    double int_speed = 1000.0;
    Vec3 los0 = s.tgt_pos - s.int_pos;
    s.int_vel = int_speed * (los0 / los0.norm());   // unit vector * speed

    double dt = 0.001, t = 0.0;
    double miss = 1e9;

    std::ofstream out("engage.csv");
    out << "t,tx,ty,ix,iy,range\n";

    double prev_range = 1e18;
    while (t < 20.0) {
        Vec3 rel = s.tgt_pos - s.int_pos;
        double range = rel.norm();

        out << t << "," << s.tgt_pos.x << "," << s.tgt_pos.y << ","
            << s.int_pos.x << "," << s.int_pos.y << "," << range << "\n";

        if (range > prev_range) break;   // range just started growing -> passed closest approach
        prev_range = range;
        miss = std::min(miss, range);

        s = rk4_step(s, dt, derivative);
        t += dt;
    }

    std::cout << "Miss distance: " << miss << " m\n";
    return 0;
}
