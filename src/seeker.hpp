#pragma once

#include <vector>
#include <cmath>
#include <random>
#include <algorithm>
#include <string>
#include <fstream>
#include "vec3.hpp"
#include "camera.hpp"

// A rendered seeker frame: the pixel grid, the detected centroid, and the
// measured line-of-sight direction derived from it.
struct SeekerFrame {
    int N = 64;
    std::vector<double> img;   // N*N noisy pixel intensities (row-major)
    double cx = 0.0, cy = 0.0; // detected centroid (pixels)
    Vec3 los{0, 0, 0};         // measured LOS unit vector (world frame)
    bool ok = false;           // target within field of view
};

// Render the seeker image of the target and detect it. Returns the full frame.
// rng is advanced (keeps per-seed runs reproducible).
inline SeekerFrame renderSeeker(const Vec3& int_pos, const Vec3& boresight,
                                const Vec3& tgt_pos, double scale,
                                std::mt19937& rng) {
    const int    N   = 64;
    const double fov = 10.0 * M_PI / 180.0;
    PinholeCamera cam; cam.setup(int_pos, boresight, N, fov);

    SeekerFrame f;
    f.N = N;
    f.img.assign(N * N, 0.0);

    double px, py;
    f.ok = cam.project(tgt_pos, px, py);
    if (!f.ok) { f.los = boresight / boresight.norm(); return f; }

    std::normal_distribution<double>       readNoise(0.0, 3.0);
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    // mean scene: background gradient + clutter blobs + target PSF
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

    // sample noisy image (shot + read), track the brightest pixel
    int br = 0, bc = 0; double bmax = -1e30;
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c) {
            double m = std::min(mean[r * N + c], 60000.0);   // detector saturation (well capacity)
            std::poisson_distribution<int> shot(m);
            double val = shot(rng) + readNoise(rng);
            f.img[r * N + c] = val;
            if (val > bmax) { bmax = val; br = r; bc = c; }
        }

    // intensity-weighted centroid in a window around the brightest pixel
    double bg = 0.0; for (double v : f.img) bg += v; bg /= (N * N);
    int win = 5; double sI = 0, sX = 0, sY = 0;
    for (int r = std::max(0, br - win); r <= std::min(N - 1, br + win); ++r)
        for (int c = std::max(0, bc - win); c <= std::min(N - 1, bc + win); ++c) {
            double sv = f.img[r * N + c] - bg; if (sv < 0) sv = 0;
            sI += sv; sX += sv * c; sY += sv * r;
        }
    f.cx = sX / sI; f.cy = sY / sI;

    double u = f.cx - N / 2.0, v = N / 2.0 - f.cy;
    Vec3 los = u * cam.ex + v * cam.ey + cam.f * cam.ez;
    f.los = los / los.norm();
    return f;
}

// Convenience wrapper used by the engagement sim: returns just the LOS, sets
// ok, and optionally dumps the frame to CSV. Behaviour identical to before.
inline Vec3 measureLOS(const Vec3& int_pos, const Vec3& boresight,
                       const Vec3& tgt_pos, double scale,
                       std::mt19937& rng, bool& ok,
                       const std::string& dumpPath = "") {
    SeekerFrame f = renderSeeker(int_pos, boresight, tgt_pos, scale, rng);
    ok = f.ok;
    if (!dumpPath.empty()) {
        std::ofstream out(dumpPath);
        for (int r = 0; r < f.N; ++r) {
            for (int c = 0; c < f.N; ++c) {
                out << f.img[r * f.N + c];
                if (c < f.N - 1) out << ",";
            }
            out << "\n";
        }
    }
    return f.los;
}
