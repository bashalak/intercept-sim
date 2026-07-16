#pragma once

#include <cmath>
#include "vec3.hpp"

// A simple pinhole IR camera (seeker) mounted on the interceptor.
//
// The camera has an orthonormal frame: ez is the boresight (optical axis it
// looks along), ex points right in the image, ey points up. Projecting a world
// point means expressing it in this frame, then dividing by depth (perspective).
struct PinholeCamera {
    Vec3 pos;              // camera position, world frame
    Vec3 ex, ey, ez;       // camera axes in world frame (ez = optical axis)
    int  N = 128;          // sensor is N x N pixels
    double f = 0.0;        // focal length, in pixels

    // Place the camera at 'position', looking along 'boresight', with an N x N
    // sensor and a full field of view 'fov' (radians).
    void setup(const Vec3& position, const Vec3& boresight, int Npix, double fov) {
        pos = position;
        ez  = boresight / boresight.norm();          // optical axis (forward)

        // Build the two image-plane axes from a world "up" reference.
        Vec3 worldUp{0.0, 0.0, 1.0};
        Vec3 right = cross(worldUp, ez);             // right = up x forward
        if (right.norm() < 1e-6) right = Vec3{1.0, 0.0, 0.0};  // boresight ~ vertical
        ex = right / right.norm();
        ey = cross(ez, ex);                          // camera up = forward x right

        N = Npix;
        f = (N / 2.0) / std::tan(fov / 2.0);         // pixels per unit tan(angle)
    }

    // Project a world point onto the sensor. Fills pixel coords (px, py) and
    // returns true if the point is in front of the camera AND lands on the sensor.
    bool project(const Vec3& world, double& px, double& py) const {
        Vec3 d = world - pos;                        // camera-to-point (world frame)

        double xc = dot(d, ex);                      // express in camera frame
        double yc = dot(d, ey);
        double zc = dot(d, ez);                      // depth along optical axis
        if (zc <= 0.0) return false;                 // behind the camera

        double u = f * xc / zc;                      // perspective divide
        double v = f * yc / zc;

        px = N / 2.0 + u;                            // column: +x is to the right
        py = N / 2.0 - v;                            // row: image y grows downward
        return (px >= 0.0 && px < N && py >= 0.0 && py < N);
    }
};
