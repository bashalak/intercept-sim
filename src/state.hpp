#pragma once

#include "vec3.hpp"

struct State {
    Vec3 pos;
    Vec3 vel;
    double t = 0.0;      // NEW: current time, carried in the state
};

inline State operator+(const State& a, const State& b) {
    return {a.pos + b.pos, a.vel + b.vel, a.t + b.t};   // + a.t + b.t
}

inline State operator*(double s, const State& a) {
    return {s * a.pos, s * a.vel, s * a.t};             // + s * a.t
}