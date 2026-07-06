#pragma once

// Generic RK4 stepper.
//   State     — any type with operator+ and scalar operator* (your State qualifies)
//   DerivFunc — anything callable as derivative(state) that returns a State
template <typename State, typename DerivFunc>
State rk4_step(const State& s, double dt, DerivFunc derivative) {
    State k1 = derivative(s);
    State k2 = derivative(s + (dt / 2.0) * k1);
    State k3 = derivative(s + (dt / 2.0) * k2);
    State k4 = derivative(s + dt * k3);
    return s + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}
