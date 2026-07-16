#pragma once

#include <vector>
#include <cmath>
#include <random>
#include <algorithm>
#include <string>
#include <fstream>
#include "vec3.hpp"
#include "camera.hpp"

// Render a seeker image of the target and detect its line of sight.
// Returns the MEASURED LOS unit vector (world frame) from centroid detection.
// Sets ok=false if the target projects outside the field of view (open-loop).
//   scale : target brightness (SNR knob), same meaning as in seeker_image.cpp
//   rng   : shared RNG (advances it — keeps runs reproducible per seed)
inline Vec3 measureLOS(const Vec3& int_pos, const Vec3& boresight,
                       const Vec3& tgt_pos, double scale,
                       std::mt19937& rng, bool& ok,
                       const std::string& dumpPath = "") {
    const int    N   = 64;                     // smaller sensor: fast enough for the loop
    const double fov = 10.0 * M_PI / 180.0;
    Camera cam; cam.setup(int_pos, boresight, N, fov);

    double px, py;
    ok = cam.project(tgt_pos, px, py);
    if (!ok) return boresight / boresight.norm();   // out of FOV: fall back to boresight

    std::normal_distribution<double>       readNoise(0.0, 3.0);
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    // --- Mean scene: background gradient + a few clutter blobs + target PSF ---
    std::vector<double> mean(N * N, 0.0);
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c)
            mean[r * N + c] = 30.0 + 15.0 * double(N - r) / N;

    for (int k = 0; k < 3; ++k) {
        double bx = uni(rng) * N, by = uni(rng) * N;
        double amp = 40.0 + 60.0 * uni(rng), w = 5.0 + 8.0 * uni(rng);
        for (int r = 0; r < N; ++r)
            for (int c = 0; c < N; ++c) {
                double dx = c - bx, dy = r - by;
                mean[r * N + c] += amp * std::exp(-(dx*dx + dy*dy) / (2.0 * w * w));
            }
    }

    double range     = (tgt_pos - int_pos).norm();
    double intensity = scale / (range * range);
    double psf       = 1.5;
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c) {
            double dx = c - px, dy = r - py;
            mean[r * N + c] += intensity * std::exp(-(dx*dx + dy*dy) / (2.0 * psf * psf));
        }

    // --- Sample noisy image (shot + read) and track the brightest pixel ---
    std::vector<double> img(N * N);
    int br = 0, bc = 0; double bmax = -1e30;
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c) {
            std::poisson_distribution<int> shot(mean[r * N + c]);
            double val = shot(rng) + readNoise(rng);
            img[r * N + c] = val;
            if (val > bmax) { bmax = val; br = r; bc = c; }
        }

    // --- Optionally dump this frame to CSV (for the seeker-view visual) ---
    if (!dumpPath.empty()) {
        std::ofstream f(dumpPath);
        for (int r = 0; r < N; ++r) {
            for (int c = 0; c < N; ++c) {
                f << img[r * N + c];
                if (c < N - 1) f << ",";
            }
            f << "\n";
        }
    }

    // --- Weighted centroid in a window around the brightest pixel ---
    double bg = 0.0; for (double v : img) bg += v; bg /= (N * N);
    int win = 5; double sI = 0, sX = 0, sY = 0;
    for (int r = std::max(0, br - win); r <= std::min(N - 1, br + win); ++r)
        for (int c = std::max(0, bc - win); c <= std::min(N - 1, bc + win); ++c) {
            double s = img[r * N + c] - bg; if (s < 0) s = 0;
            sI += s; sX += s * c; sY += s * r;
        }
    double cx = sX / sI, cy = sY / sI;

    // --- Pixel offset -> world-frame LOS unit vector ---
    double u = cx - N / 2.0, v = N / 2.0 - cy;
    Vec3 los = u * cam.ex + v * cam.ey + cam.f * cam.ez;
    return los / los.norm();
}
