#pragma once

#include "vec3.hpp"

// The full engagement: target AND interceptor, in one state.
struct Engagement {
    Vec3 tgt_pos, tgt_vel;
    Vec3 int_pos, int_vel;
    Vec3 int_acc;          // NEW: achieved (lagged) interceptor acceleration
    double t = 0.0;
};

inline Engagement operator+(const Engagement& a, const Engagement& b) {
    return { a.tgt_pos + b.tgt_pos, a.tgt_vel + b.tgt_vel,
             a.int_pos + b.int_pos, a.int_vel + b.int_vel,
             a.int_acc + b.int_acc,       // <-- new
             a.t + b.t };
}

inline Engagement operator*(double s, const Engagement& a) {
    return { s * a.tgt_pos, s * a.tgt_vel,
             s * a.int_pos, s * a.int_vel,
             s * a.int_acc,               // <-- new
             s * a.t };
}