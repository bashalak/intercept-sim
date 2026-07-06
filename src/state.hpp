#pragma once

#include "vec3.hpp"

struct State {
    Vec3 pos;
    Vec3 vel;
};

// State needs its own + and * so the RK4 formula below reads like math.
// These just delegate to the Vec3 operators you already wrote.
inline State operator+(const State& a, const State& b) {
    return {a.pos + b.pos, a.vel + b.vel};
}

inline State operator*(double s, const State& a) {
    return {s * a.pos, s * a.vel};
}
