#define CATCH_CONFIG_MAIN
#include "catch.hpp"

#include <cmath>
#include "vec3.hpp"
#include "state.hpp"
#include "integrator.hpp"
#include "camera.hpp"

// ---- Vec3: check the operations against hand-computed answers ----
TEST_CASE("Vec3 dot, cross, norm, operators") {
    Vec3 a{1, 2, 3}, b{4, 5, 6};

    REQUIRE(dot(a, b) == Approx(32.0));

    Vec3 c = cross(a, b);
    REQUIRE(c.x == Approx(-3.0));
    REQUIRE(c.y == Approx(6.0));
    REQUIRE(c.z == Approx(-3.0));

    REQUIRE(a.norm() == Approx(std::sqrt(14.0)));

    Vec3 d = a + 2.0 * b;          // (9, 12, 15)
    REQUIRE(d.x == Approx(9.0));
    REQUIRE(d.y == Approx(12.0));
    REQUIRE(d.z == Approx(15.0));
}

// gravity-only projectile, for validating the integrator against theory
static State gravityOnly(const State& s) {
    return { s.vel, Vec3{0.0, 0.0, -9.81}, 1.0 };
}

// ---- RK4: reproduce the analytic projectile range ----
TEST_CASE("RK4 matches the closed-form projectile range") {
    double speed = 100.0, ang = 45.0 * M_PI / 180.0;
    State s;
    s.pos = {0.0, 0.0, 0.0};
    s.vel = {speed * std::cos(ang), 0.0, speed * std::sin(ang)};

    double dt = 0.001;
    while (s.pos.z >= 0.0) s = rk4_step(s, dt, gravityOnly);

    double analytic = speed * speed * std::sin(2 * ang) / 9.81;   // ~1019 m
    REQUIRE(s.pos.x == Approx(analytic).epsilon(0.01));           // within 1%
}

// ---- Camera: an on-axis point projects to the sensor centre ----
TEST_CASE("Camera projects an on-axis target to the sensor centre") {
    PinholeCamera cam;
    cam.setup(Vec3{0, 0, 0}, Vec3{1, 0, 0}, 128, 10.0 * M_PI / 180.0);

    double px, py;
    bool visible = cam.project(Vec3{5000, 0, 0}, px, py);

    REQUIRE(visible);
    REQUIRE(px == Approx(64.0));
    REQUIRE(py == Approx(64.0));
}

// ---- Guidance geometry: a pure closing course has zero LOS rotation ----
TEST_CASE("LOS rate is zero on a collision course") {
    Vec3 r{5000, 0, 0};      // line of sight along +x
    Vec3 v{-1000, 0, 0};     // relative velocity purely closing (no sideways part)
    Vec3 Omega = cross(r, v) / dot(r, r);
    REQUIRE(Omega.norm() == Approx(0.0).margin(1e-9));
}
