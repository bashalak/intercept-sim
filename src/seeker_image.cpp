#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <random>
#include <algorithm>
#include <cstdlib>
#include "vec3.hpp"
#include "camera.hpp"

int main(int argc, char** argv) {
    double scale = 1.0e10;                 // target brightness (SNR knob)
    if (argc > 1) scale = std::atof(argv[1]);

    // --- Geometry: interceptor at origin, target ahead and off to the side ---
    Vec3 int_pos{0.0, 0.0, 0.0};
    Vec3 tgt_pos{5000.0, 400.0, 200.0};   // ahead (+x), right (+y), up (+z)
    Vec3 boresight{1.0, 0.0, 0.0};        // camera looks along the interceptor heading (+x)

    // --- Build the seeker camera ---
    int    N   = 128;                     // 128 x 128 pixel sensor
    double fov = 10.0 * M_PI / 180.0;     // 10 degree full field of view
    PinholeCamera cam;
    cam.setup(int_pos, boresight, N, fov);

    double px, py;
    bool visible = cam.project(tgt_pos, px, py);
    std::cout << "target pixel = (" << px << ", " << py << ")   visible = "
              << (visible ? "yes" : "no") << "\n";

    // --- Random number generator (fixed seed = reproducible frame) ---
    std::mt19937 rng(2025);
    std::normal_distribution<double>       readNoise(0.0, 3.0);  // read noise std, counts
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    // ================= MEAN SIGNAL (noise-free scene) =================
    std::vector<std::vector<double>> mean(N, std::vector<double>(N, 0.0));

    // (a) Background: a baseline plus a smooth sky gradient (brighter near top).
    double bg_base = 30.0;
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c)
            mean[r][c] = bg_base + 15.0 * double(N - r) / N;

    // (b) Warm clutter blobs (clouds / terrain) at random positions.
    int nblobs = 5;
    for (int k = 0; k < nblobs; ++k) {
        double bx = uni(rng) * N, by = uni(rng) * N;
        double amp = 40.0 + 60.0 * uni(rng);
        double w   = 6.0 + 10.0 * uni(rng);
        for (int r = 0; r < N; ++r)
            for (int c = 0; c < N; ++c) {
                double dx = c - bx, dy = r - by;
                mean[r][c] += amp * std::exp(-(dx*dx + dy*dy) / (2.0 * w * w));
            }
    }

    // (c) The target: hot point source, brightness ~ 1/R^2, blurred by the PSF.
    double range     = (tgt_pos - int_pos).norm();
    double intensity = scale / (range * range);    // peak counts (SNR set by 'scale')
    double psf_sigma = 1.5;                         // PSF blur radius, pixels
    if (visible) {
        for (int r = 0; r < N; ++r)
            for (int c = 0; c < N; ++c) {
                double dx = c - px, dy = r - py;
                mean[r][c] += intensity *
                    std::exp(-(dx*dx + dy*dy) / (2.0 * psf_sigma * psf_sigma));
            }
    }

    // ================= SAMPLE NOISY IMAGE =================
    // Each pixel: Poisson(mean) [shot noise] + Gaussian read noise.
    std::vector<std::vector<double>> img(N, std::vector<double>(N, 0.0));
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c) {
            std::poisson_distribution<int> shot(mean[r][c]);   // shot noise: std = sqrt(mean)
            img[r][c] = shot(rng) + readNoise(rng);            // + read noise
        }

    // ================= DETECT THE TARGET =================
    // Background estimate = image mean (target + clutter are a small fraction
    // of the pixels, so the mean is close to the background level).
    double bg_est = 0.0;
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c) bg_est += img[r][c];
    bg_est /= (N * N);

    // Brightest pixel (assume the target is the brightest thing in the frame).
    int br = 0, bc = 0; double bmax = -1e30;
    for (int r = 0; r < N; ++r)
        for (int c = 0; c < N; ++c)
            if (img[r][c] > bmax) { bmax = img[r][c]; br = r; bc = c; }

    // Intensity-weighted centroid in a small window around the brightest pixel.
    int win = 5;
    double sumI = 0, sumX = 0, sumY = 0;
    for (int r = std::max(0, br - win); r <= std::min(N - 1, br + win); ++r)
        for (int c = std::max(0, bc - win); c <= std::min(N - 1, bc + win); ++c) {
            double s = img[r][c] - bg_est;      // background-subtracted signal
            if (s < 0) s = 0;
            sumI += s; sumX += s * c; sumY += s * r;
        }
    double cx = sumX / sumI, cy = sumY / sumI;  // detected target pixel (sub-pixel)

    // Invert the projection: pixel offset -> line-of-sight angle off boresight.
    double u = cx - N / 2.0, v = N / 2.0 - cy;
    double angx = std::atan2(u, cam.f);
    double angy = std::atan2(v, cam.f);

    double pix_err   = std::sqrt((cx - px) * (cx - px) + (cy - py) * (cy - py));
    double pixel_ifov = fov / N;                // angular size of one pixel (rad)

    std::cout << "detected centroid = (" << cx << ", " << cy << ")\n";
    std::cout << "true centroid     = (" << px << ", " << py << ")\n";
    std::cout << "scale = " << scale << "   centroid error = " << pix_err << " px  ("
              << pix_err * pixel_ifov * 1e3 << " mrad)\n";
    std::cout << "LOS angle off boresight = (" << angx * 1e3 << ", "
              << angy * 1e3 << ") mrad\n";

    // --- Write the image as CSV for matplotlib ---
    std::ofstream out("seeker.csv");
    for (int r = 0; r < N; ++r) {
        for (int c = 0; c < N; ++c) {
            out << img[r][c];
            if (c < N - 1) out << ",";
        }
        out << "\n";
    }
    std::cout << "wrote seeker.csv (" << N << "x" << N << ")\n";
    return 0;
}
