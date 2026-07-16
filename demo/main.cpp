#include <cstdlib>
#include <vector>
#include <algorithm>
#include <random>
#include <cmath>
#include "raylib.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"
#include "vec3.hpp"
#include "engagement.hpp"
#include "integrator.hpp"
#include "seeker.hpp"

static const int SCREEN_W = 1000, SCREEN_H = 640;
static const int VIEW_W   = 700;                 // 3D view width; IR panel is the rest

static Vector3 w3(const Vec3& p) {
    const double k = 0.01;
    return { (float)(p.x * k), (float)(p.z * k), (float)(p.y * k) };
}

// IR "hot" colormap: black -> red -> yellow -> white
static Color hot(double t) {
    double r = std::min(1.0, std::max(0.0, t * 3.0));
    double g = std::min(1.0, std::max(0.0, t * 3.0 - 1.0));
    double b = std::min(1.0, std::max(0.0, t * 3.0 - 2.0));
    return (Color){ (unsigned char)(r*255), (unsigned char)(g*255), (unsigned char)(b*255), 255 };
}

static double N_nav   = 4.0;
static double g_weave = 0.0;    // target maneuver amplitude (m/s^2)
static Engagement deriv(const Engagement& s) {
    Vec3 tgt_acc{ g_weave * std::sin(2.0 * s.t), 0, 0 };   // sinusoidal weave
    Vec3 r = s.tgt_pos - s.int_pos;
    Vec3 v = s.tgt_vel - s.int_vel;
    double range = r.norm();
    Vec3 u     = r / range;
    Vec3 Omega = cross(r, v) / dot(r, r);
    double Vc  = -dot(r, v) / range;
    Vec3 a_cmd = N_nav * Vc * cross(Omega, u);
    return { s.tgt_vel, tgt_acc, s.int_vel, a_cmd, Vec3{0,0,0}, 1.0 };
}

static Engagement makeInitial(double tgtSpeed, double intSpeed) {
    Engagement s;
    s.tgt_pos = {5000, 0, 0};
    s.tgt_vel = {0, tgtSpeed, 0};
    s.int_pos = {0, 0, 0};
    Vec3 los  = s.tgt_pos - s.int_pos;
    s.int_vel = intSpeed * (los / los.norm());
    return s;
}

int main() {
    setenv("LIBGL_ALWAYS_SOFTWARE", "1", 1);
    InitWindow(SCREEN_W, SCREEN_H, "intercept-sim - 3D + IR seeker (D3)");
    SetTargetFPS(60);

    Camera3D camera = { };
    camera.position   = { 60.0f, 50.0f, 85.0f };
    camera.target     = { 25.0f, 3.0f, 7.0f };
    camera.up         = { 0.0f, 1.0f, 0.0f };
    camera.fovy       = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    // seeker image texture (updated every frame)
    const int SN = 64;
    Image blank = GenImageColor(SN, SN, BLACK);
    Texture2D seekerTex = LoadTextureFromImage(blank);
    UnloadImage(blank);
    std::vector<Color> pix(SN * SN);

    std::mt19937 rng(1234);
    const double IMG_SCALE = 1.0e10;

    float pTgtSpeed = 300.0f, pIntSpeed = 1000.0f, pN = 4.0f, pWeave = 0.0f;
    N_nav = pN; g_weave = pWeave;

    Engagement s = makeInitial(pTgtSpeed, pIntSpeed);
    std::vector<Vector3> tTrail, iTrail;
    std::vector<float> rangeHist;
    bool running = true;
    double miss = 1e9, prevRange = 1e18;
    const int NSUB = 4; const double DT = 0.002;
    SeekerFrame f;         // persists between frames (seeker re-rendered every 3rd frame)
    int frame = 0;

    auto reset = [&]() {
        N_nav = pN; g_weave = pWeave;
        s = makeInitial(pTgtSpeed, pIntSpeed);
        tTrail.clear(); iTrail.clear(); rangeHist.clear();
        running = true; miss = 1e9; prevRange = 1e18;
    };

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_R)) reset();
        UpdateCamera(&camera, CAMERA_ORBITAL);

        if (running) {
            for (int k = 0; k < NSUB; ++k) {
                double range = (s.tgt_pos - s.int_pos).norm();
                if (range > prevRange) { running = false; break; }
                prevRange = range; miss = std::min(miss, range);
                s = rk4_step(s, DT, deriv);
            }
            tTrail.push_back(w3(s.tgt_pos));
            iTrail.push_back(w3(s.int_pos));
            rangeHist.push_back((float)(s.tgt_pos - s.int_pos).norm());
        }

        // --- render the live seeker image (gimballed at the target), every 3rd frame ---
        if (frame % 3 == 0) {
            Vec3 bore = (s.tgt_pos - s.int_pos);
            f = renderSeeker(s.int_pos, bore / bore.norm(), s.tgt_pos, IMG_SCALE, rng);
            double mx = 1e-9; for (double v : f.img) mx = std::max(mx, v);
            for (int i = 0; i < SN * SN; ++i) pix[i] = hot(f.img[i] / mx);
            UpdateTexture(seekerTex, pix.data());
        }
        ++frame;

        BeginDrawing();
        ClearBackground(RAYWHITE);

        // left: 3D engagement (clipped to the view region)
        BeginScissorMode(0, 0, VIEW_W, SCREEN_H);
            BeginMode3D(camera);
                DrawGrid(24, 5.0f);
                for (size_t k = 1; k < tTrail.size(); ++k) DrawLine3D(tTrail[k-1], tTrail[k], RED);
                for (size_t k = 1; k < iTrail.size(); ++k) DrawLine3D(iTrail[k-1], iTrail[k], BLUE);
                DrawLine3D(w3(s.int_pos), w3(s.tgt_pos), Fade(GRAY, 0.5f));
                DrawSphere(w3(s.tgt_pos), 0.9f, RED);
                DrawSphere(w3(s.int_pos), 0.9f, BLUE);
            EndMode3D();
        EndScissorMode();

        // right: IR seeker panel
        DrawRectangle(VIEW_W, 0, SCREEN_W - VIEW_W, SCREEN_H, (Color){18,18,28,255});
        DrawText("SEEKER IR VIEW", VIEW_W + 20, 40, 18, RAYWHITE);
        const float zoom = 4.0f, ix = VIEW_W + 22, iy = 78;   // 64*4 = 256 px
        DrawTextureEx(seekerTex, {ix, iy}, 0.0f, zoom, WHITE);
        DrawRectangleLines((int)ix, (int)iy, SN*(int)zoom, SN*(int)zoom, GRAY);
        if (f.ok) {                                            // detected-target crosshair
            float ccx = ix + (float)f.cx * zoom, ccy = iy + (float)f.cy * zoom;
            DrawCircleLines((int)ccx, (int)ccy, 9, GREEN);
        }
        DrawText("green = detected centroid", VIEW_W + 20, 78 + 256 + 12, 14, LIGHTGRAY);

        // --- range-vs-time plot (lower right) ---
        const int rx = VIEW_W + 22, ry = 392, rw = 256, rh = 196;
        const float range0 = 5200.0f;                       // full-scale range for the y-axis
        DrawText("range vs time", rx, ry - 20, 16, RAYWHITE);
        DrawRectangleLines(rx, ry, rw, rh, GRAY);
        for (size_t k = 1; k < rangeHist.size(); ++k) {
            float x0 = rx + rw * (float)(k - 1) / (float)(rangeHist.size() - 1);
            float x1 = rx + rw * (float)(k)     / (float)(rangeHist.size() - 1);
            float y0 = ry + rh * (1.0f - rangeHist[k-1] / range0);
            float y1 = ry + rh * (1.0f - rangeHist[k]   / range0);
            DrawLineV({x0, y0}, {x1, y1}, LIME);
        }
        DrawText(TextFormat("%.0f m", (s.tgt_pos - s.int_pos).norm()), rx + rw - 66, ry + 4, 14, LIME);
        DrawText("0", rx - 12, ry + rh - 8, 12, GRAY);
        DrawText(TextFormat("%.0f", range0), rx - 30, ry - 2, 12, GRAY);

        // HUD (left)
        DrawText(TextFormat("t = %.2f s", s.t), 20, 20, 20, DARKGRAY);
        DrawText(TextFormat("range = %.0f m", (s.tgt_pos - s.int_pos).norm()), 20, 44, 20, DARKGRAY);
        if (!running)
            DrawText(TextFormat("INTERCEPT  -  miss = %.2f m   (press R)", miss), 20, 80, 22, MAROON);

        // --- controls panel (raygui sliders + launch button) ---
        {
            int cx = 15, cy = 120, cw = 220;
            DrawRectangle(cx - 8, cy - 8, cw + 16, 216, Fade(RAYWHITE, 0.88f));
            GuiLabel((Rectangle){(float)cx, (float)cy, (float)cw, 18}, "CONTROLS");
            GuiLabel((Rectangle){(float)cx, (float)(cy+24), (float)cw, 16}, TextFormat("target speed: %.0f m/s", pTgtSpeed));
            GuiSliderBar((Rectangle){(float)cx, (float)(cy+42), (float)cw, 14}, "", "", &pTgtSpeed, 100, 500);
            GuiLabel((Rectangle){(float)cx, (float)(cy+62), (float)cw, 16}, TextFormat("interceptor speed: %.0f m/s", pIntSpeed));
            GuiSliderBar((Rectangle){(float)cx, (float)(cy+80), (float)cw, 14}, "", "", &pIntSpeed, 400, 1500);
            GuiLabel((Rectangle){(float)cx, (float)(cy+100), (float)cw, 16}, TextFormat("nav constant N: %.1f", pN));
            GuiSliderBar((Rectangle){(float)cx, (float)(cy+118), (float)cw, 14}, "", "", &pN, 2, 6);
            GuiLabel((Rectangle){(float)cx, (float)(cy+138), (float)cw, 16}, TextFormat("target weave: %.0f m/s^2", pWeave));
            GuiSliderBar((Rectangle){(float)cx, (float)(cy+156), (float)cw, 14}, "", "", &pWeave, 0, 150);
            if (GuiButton((Rectangle){(float)cx, (float)(cy+180), (float)cw, 24}, "LAUNCH / RESET")) reset();
        }

        DrawText("drag sliders, click LAUNCH; R = reset, ESC = quit", 20, SCREEN_H - 54, 14, GRAY);
        DrawFPS(SCREEN_W - 90, 10);

        EndDrawing();
    }

    UnloadTexture(seekerTex);
    CloseWindow();
    return 0;
}
