#include <iostream>
#include <fstream>
#include "vec3.hpp"
#include "state.hpp"
#include "integrator.hpp"     // add near your other includes

// The physics: given a state, what are its rates of change?
State derivative(const State& s) {
    Vec3 gravity{0.0, 0.0, -9.81};   // m/s^2, pointing down (−z)
    return { s.vel,      // d(pos)/dt = velocity
             gravity };  // d(vel)/dt = gravity
}

// One RK4 step: sample the slope 4 times across dt and average them.
State rk4_step(const State& s, double dt) {
    State k1 = derivative(s);
    State k2 = derivative(s + (dt / 2.0) * k1);
    State k3 = derivative(s + (dt / 2.0) * k2);
    State k4 = derivative(s + dt * k3);
    return s + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

int main() {
    // Launch: 100 m/s at 45°, in the x–z plane.
    double speed = 100.0;
    double angle = 45.0 * M_PI / 180.0;   // degrees -> radians
    State s;
    s.pos = {0.0, 0.0, 0.0};
    s.vel = {speed * std::cos(angle), 0.0, speed * std::sin(angle)};

    double dt = 0.01;   // time step, seconds
    double t  = 0.0;

    std::ofstream out("traj.csv");
    out << "t,x,y,z\n";                 // header row

    // Integrate until the projectile falls back to the ground (z < 0).
    while (s.pos.z >= 0.0) {
        out << t << "," << s.pos.x << "," << s.pos.y << "," << s.pos.z << "\n";
        s = rk4_step(s, dt, derivative);    // was: rk4_step(s, dt)
        t += dt;
    }

    std::cout << "Done. Wrote traj.csv, flight time approx " << t << " s\n";
    return 0;
}

