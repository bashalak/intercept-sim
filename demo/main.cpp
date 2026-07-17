#include <cstdlib>
#include <vector>
#include <algorithm>
#include <random>
#include <cmath>
#include "raylib.h"
#include "raymath.h"
#define RAYGUI_IMPLEMENTATION
#include "raygui.h"
#include "vec3.hpp"
#include "engagement.hpp"
#include "integrator.hpp"
#include "seeker.hpp"

static const int SCREEN_W = 1000, SCREEN_H = 640, VIEW_W = 700;
static const double DETECT_RANGE = 12000.0;

static Vector3 w3(const Vec3& p) {
    const double k = 0.01;
    return { (float)(p.x*k), (float)(p.z*k), (float)(p.y*k) };
}
static Color hot(double t) {
    double r=std::min(1.0,std::max(0.0,t*3.0)), g=std::min(1.0,std::max(0.0,t*3.0-1.0)), b=std::min(1.0,std::max(0.0,t*3.0-2.0));
    return (Color){(unsigned char)(r*255),(unsigned char)(g*255),(unsigned char)(b*255),255};
}

static const Image* g_hm = nullptr;
static const float TERR_SX=70.0f, TERR_SY=10.0f, TERR_SZ=40.0f;
static double terrainAlt(double simx, double simy) {
    if (!g_hm) return 0.0;
    double X=simx*0.01, Z=simy*0.01;
    int W=g_hm->width, H=g_hm->height;
    int px=std::max(0,std::min(W-1,(int)(X/TERR_SX*(W-1)+0.5)));
    int pz=std::max(0,std::min(H-1,(int)(Z/TERR_SZ*(H-1)+0.5)));
    Color c=GetImageColor(*g_hm,px,pz);
    return (c.r/255.0)*(TERR_SY/0.01);
}
static bool losBlocked(const Vec3& a, const Vec3& b) {
    const int steps=64;
    for (int i=1;i<steps;++i){double t=(double)i/steps;
        if (a.z+t*(b.z-a.z) < terrainAlt(a.x+t*(b.x-a.x), a.y+t*(b.y-a.y))) return true;}
    return false;
}

static double N_nav=4.0, g_weave=0.0;
static bool g_threatLaunched=false, g_intLaunched=false;

static Engagement deriv(const Engagement& s) {
    // Threat: ballistic once launched - gravity + quadratic drag, unguided.
    Vec3 tPosR = g_threatLaunched ? s.tgt_vel : Vec3{0,0,0};
    Vec3 tVelR{0,0,0};
    if (g_threatLaunched) {
        double rho = 1.225 * std::exp(-s.tgt_pos.z / 8500.0);    // exponential atmosphere
        double sp  = s.tgt_vel.norm();
        double kd  = 1.0e-5;                                     // lumped drag coefficient
        tVelR = Vec3{0,0,-9.81} + (-kd*rho*sp) * s.tgt_vel;      // gravity + drag (opposes motion)
    }
    // Interceptor: PN homing + reactive terrain avoidance.
    Vec3 iPosR = g_intLaunched ? s.int_vel : Vec3{0,0,0};
    Vec3 iVelR{0,0,0};
    if (g_intLaunched) {
        Vec3 r=s.tgt_pos-s.int_pos, v=s.tgt_vel-s.int_vel;
        double range=r.norm();
        Vec3 u=r/range, Om=cross(r,v)/dot(r,r);
        double Vc=-dot(r,v)/range;
        iVelR = N_nav*Vc*cross(Om,u);
        // terrain avoidance (midcourse only, so terminal dive onto low targets still works):
        // sample many points along the path ahead and react to the WORST clearance.
        if (range > 800.0) {
            double worst = 0.0;
            for (double lt = 0.15; lt <= 2.2; lt += 0.15) {
                double ax = s.int_pos.x + lt*s.int_vel.x, ay = s.int_pos.y + lt*s.int_vel.y;
                double clr = (s.int_pos.z + lt*s.int_vel.z) - terrainAlt(ax, ay);
                if (200.0 - clr > worst) worst = 200.0 - clr;
            }
            if (worst > 0.0) iVelR.z += 18.0*worst;   // pull up, proportional to worst deficit
        }
    }
    return { tPosR, tVelR, iPosR, iVelR, Vec3{0,0,0}, 1.0 };
}

int main() {
    setenv("LIBGL_ALWAYS_SOFTWARE", "1", 1);
    InitWindow(SCREEN_W, SCREEN_H, "intercept-sim - scenario editor");
    SetTargetFPS(60);

    Camera3D camera = { };
    camera.up = {0,1,0}; camera.fovy = 45.0f; camera.projection = CAMERA_PERSPECTIVE;
    Vector3 camTarget = {35,6,18};
    float camDist=130.0f, camAzim=-0.5f, camElev=0.5f;

    const int SN=64;
    Image blank = GenImageColor(SN,SN,BLACK);
    Texture2D seekerTex = LoadTextureFromImage(blank); UnloadImage(blank);
    std::vector<Color> pix(SN*SN);
    std::mt19937 rng(1234);
    const double IMG_SCALE=1.0e10;

    const int TW=48;
    Image heightImg = GenImageColor(TW,TW,BLACK);
    for (int r=0;r<TW;++r) for(int c=0;c<TW;++c){
        float ridge=expf(-powf((c-15.0f)/3.0f,2.0f));
        float hills=0.10f*(sinf(c*0.5f)+cosf(r*0.6f));
        float h=0.82f*ridge+0.15f+hills; if(h<0)h=0; if(h>1)h=1;
        unsigned char g=(unsigned char)(h*255);
        ImageDrawPixel(&heightImg,c,r,(Color){g,g,g,255});
    }
    g_hm=&heightImg;
    Model terrain = LoadModelFromMesh(GenMeshHeightmap(heightImg,(Vector3){TERR_SX,TERR_SY,TERR_SZ}));

    // ---- editable scenario objects (place by clicking the terrain) ----
    double radarX=300, radarY=0;               // radar ground position
    double siteX=0,   siteY=0;                 // interceptor / defended site
    double thrLX=7000, thrLY=0;                // threat launch point
    double thrAimX=0, thrAimY=0;               // threat aim / impact point
    int placeMode=0;                           // 1=radar 2=site 3=threat 4=aim
    float pThreatSpeed=350, pThreatAGL=80, pRadarAlt=800, pIntSpeed=1000, pIntAGL=80, pN=4.0f;
    bool lofted = true;    // ballistic trajectory: true = high/lofted arc, false = low/depressed
    Vec3 radarPos = {radarX, radarY, pRadarAlt};

    std::vector<Vector3> covVis;
    Vec3 covFor = {-1,-1,-1};
    auto recomputeCoverage = [&]() {
        covVis.clear();
        for (int i=0;i<30;++i) for(int j=0;j<16;++j){
            double cx=6500.0*(i+0.5)/30.0, cy=4000.0*(j+0.5)/16.0, h=terrainAlt(cx,cy);
            if (!losBlocked(radarPos, Vec3{cx,cy,h+5.0})) covVis.push_back(w3(Vec3{cx,cy,h+8.0}));
        }
    };
    bool showCoverage=true;

    Engagement s;
    std::vector<Vector3> tTrail, iTrail;
    std::vector<float> rangeHist;
    bool running=true, intercepted=false, impacted=false, threatCrashed=false, intCrashed=false;
    double miss=1e9, prevIntRange=1e18;
    SeekerFrame f; int frame=0; float radarSweep=0.0f;
    const int NSUB=4; const double DT=0.002;

    auto makeScenario = [&]() {
        Engagement st;
        // ballistic lob from the launch site toward the aim point
        double lz = terrainAlt(thrLX, thrLY) + (double)pThreatAGL;   // launch altitude
        double az = terrainAlt(thrAimX, thrAimY);                    // impact (ground) altitude
        double Rh = sqrt((thrAimX-thrLX)*(thrAimX-thrLX) + (thrAimY-thrLY)*(thrAimY-thrLY));
        if (Rh < 1.0) Rh = 1.0;
        double v0 = pThreatSpeed, g = 9.81, dh = az - lz;
        double k = g*Rh*Rh/(2.0*v0*v0);
        double D = Rh*Rh - 4.0*k*(dh + k);                           // discriminant in tan(theta)
        double th;
        if (D < 0.0) {
            th = PI/4.0;                                             // out of range -> max-range shot (falls short)
        } else {
            double sq = sqrt(D);
            double Tlow = (Rh - sq)/(2.0*k), Thigh = (Rh + sq)/(2.0*k);
            th = atan(lofted ? Thigh : Tlow);                        // both roots hit the aim point
        }
        double hx = (thrAimX-thrLX)/Rh, hy = (thrAimY-thrLY)/Rh;
        st.tgt_pos = {thrLX, thrLY, lz};
        st.tgt_vel = { v0*cos(th)*hx, v0*cos(th)*hy, v0*sin(th) };
        st.int_pos = {siteX, siteY, terrainAlt(siteX,siteY) + (double)pIntAGL};
        st.int_vel = {0,0,0};
        return st;
    };
    auto reset = [&]() {
        N_nav=pN; g_threatLaunched=false; g_intLaunched=false;
        intercepted=false; impacted=false; threatCrashed=false; intCrashed=false; running=true;
        s = makeScenario();
        tTrail.clear(); iTrail.clear(); rangeHist.clear();
        miss=1e9; prevIntRange=1e18;
    };
    reset();

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_R)) reset();
        if (IsKeyPressed(KEY_SPACE)) g_threatLaunched=true;
        if (IsKeyPressed(KEY_C)) showCoverage=!showCoverage;
        if (IsKeyPressed(KEY_F12)) TakeScreenshot("demo.png");
        if (IsKeyPressed(KEY_ONE)) placeMode=1;
        if (IsKeyPressed(KEY_TWO)) placeMode=2;
        if (IsKeyPressed(KEY_THREE)) placeMode=3;
        if (IsKeyPressed(KEY_FOUR)) placeMode=4;
        if (IsKeyPressed(KEY_ZERO)) placeMode=0;
        if (IsKeyPressed(KEY_T)) { lofted=!lofted; reset(); }

        // orbit
        if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            Vector2 md=GetMouseDelta();
            camAzim-=md.x*0.005f; camElev+=md.y*0.005f;
            if(camElev<0.05f)camElev=0.05f; if(camElev>1.5f)camElev=1.5f;
        }
        camDist-=GetMouseWheelMove()*6.0f; if(camDist<20)camDist=20; if(camDist>340)camDist=340;
        camera.position=(Vector3){camTarget.x+camDist*cosf(camElev)*sinf(camAzim),
                                  camTarget.y+camDist*sinf(camElev),
                                  camTarget.z+camDist*cosf(camElev)*cosf(camAzim)};
        camera.target=camTarget;

        // click-to-place on the terrain (armed only; not over the control panel)
        if (placeMode && !g_threatLaunched && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            Vector2 m=GetMousePosition();
            bool overPanel = (m.x<250 && m.y>108 && m.y<430);
            if (m.x<VIEW_W && !overPanel) {
                Ray ray=GetMouseRay(m,camera);
                RayCollision col=GetRayCollisionMesh(ray, terrain.meshes[0], MatrixIdentity());
                if (col.hit) {
                    double sx=col.point.x/0.01, sy=col.point.z/0.01;
                    if(placeMode==1){radarX=sx;radarY=sy;}
                    else if(placeMode==2){siteX=sx;siteY=sy;}
                    else if(placeMode==3){thrLX=sx;thrLY=sy;}
                    else if(placeMode==4){thrAimX=sx;thrAimY=sy;}
                    reset();
                }
            }
        }

        radarPos = {radarX, radarY, terrainAlt(radarX,radarY) + (double)pRadarAlt};
        if (radarPos.x!=covFor.x || radarPos.y!=covFor.y || radarPos.z!=covFor.z) {
            recomputeCoverage(); covFor=radarPos;
        }

        double radarRng=(s.tgt_pos-radarPos).norm();
        bool radarSees = g_threatLaunched && radarRng<DETECT_RANGE && !losBlocked(radarPos,s.tgt_pos);

        if (running) {
            for (int k=0;k<NSUB;++k) {
                if (radarSees && !g_intLaunched) {
                    g_intLaunched=true;
                    Vec3 aim=s.tgt_pos-s.int_pos; s.int_vel=pIntSpeed*(aim/aim.norm());
                }
                // interceptor closest approach (checked first so a kill counts)
                if (g_intLaunched) {
                    double ir=(s.tgt_pos-s.int_pos).norm();
                    if (ir>prevIntRange) { running=false; intercepted=true; break; }
                    prevIntRange=ir; miss=std::min(miss,ir);
                }
                // threat hits the ground -> impact (near its aim) or crashes short
                if (g_threatLaunched && s.tgt_pos.z <= terrainAlt(s.tgt_pos.x,s.tgt_pos.y)) {
                    double da=sqrt((s.tgt_pos.x-thrAimX)*(s.tgt_pos.x-thrAimX)+(s.tgt_pos.y-thrAimY)*(s.tgt_pos.y-thrAimY));
                    running=false; if (da<450.0) impacted=true; else threatCrashed=true; break;
                }
                // interceptor flies into terrain -> destroyed
                if (g_intLaunched && s.int_pos.z <= terrainAlt(s.int_pos.x,s.int_pos.y)) {
                    running=false; intCrashed=true; break;
                }
                s=rk4_step(s,DT,deriv);
            }
            if (g_threatLaunched) { tTrail.push_back(w3(s.tgt_pos));
                rangeHist.push_back((float)sqrt((s.tgt_pos.x-thrAimX)*(s.tgt_pos.x-thrAimX)+(s.tgt_pos.y-thrAimY)*(s.tgt_pos.y-thrAimY))); }
            if (g_intLaunched) iTrail.push_back(w3(s.int_pos));
        }

        if (frame%3==0) {
            Vec3 bore=s.tgt_pos-s.int_pos;
            f=renderSeeker(s.int_pos, bore/bore.norm(), s.tgt_pos, IMG_SCALE, rng);
            double mx=1e-9; for(double v:f.img) mx=std::max(mx,v);
            for(int i=0;i<SN*SN;++i) pix[i]=hot(f.img[i]/mx);
            UpdateTexture(seekerTex,pix.data());
        }
        bool seekerLock = g_intLaunched && !losBlocked(s.int_pos,s.tgt_pos);
        ++frame; radarSweep+=GetFrameTime()*2.5f;

        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginScissorMode(0,0,VIEW_W,SCREEN_H);
            BeginMode3D(camera);
                DrawModel(terrain,(Vector3){0,0,0},1.0f,(Color){95,120,80,255});
                DrawModelWires(terrain,(Vector3){0,0,0},1.0f,Fade(DARKGREEN,0.35f));
                if (showCoverage) for(const Vector3& cp:covVis) DrawCube(cp,2.0f,0.1f,2.4f,Fade(GREEN,0.20f));
                // planned threat path (armed)
                if (!g_threatLaunched)
                    DrawLine3D(w3(Vec3{thrLX,thrLY,terrainAlt(thrLX,thrLY)+10}),
                               w3(Vec3{thrAimX,thrAimY,terrainAlt(thrAimX,thrAimY)+10}), Fade(RED,0.4f));
                for(size_t k=1;k<tTrail.size();++k) DrawLine3D(tTrail[k-1],tTrail[k],RED);
                for(size_t k=1;k<iTrail.size();++k) DrawLine3D(iTrail[k-1],iTrail[k],BLUE);
                if (g_intLaunched) DrawLine3D(w3(s.int_pos),w3(s.tgt_pos), seekerLock?Fade(GREEN,0.8f):Fade(ORANGE,0.8f));
                DrawSphere(w3(s.tgt_pos),0.9f,RED);
                DrawSphere(w3(s.int_pos),0.9f,BLUE);
                DrawLine3D(w3(Vec3{radarX,radarY,0.0}),w3(radarPos),YELLOW);
                DrawSphere(w3(radarPos),0.7f,YELLOW);
                DrawSphere(w3(Vec3{thrAimX,thrAimY,terrainAlt(thrAimX,thrAimY)+10}),0.6f,MAROON);   // aim point
            EndMode3D();
        EndScissorMode();

        // IR panel
        DrawRectangle(VIEW_W,0,SCREEN_W-VIEW_W,SCREEN_H,(Color){18,18,28,255});
        DrawText("SEEKER IR VIEW",VIEW_W+20,12,18,RAYWHITE);
        const float zoom=4.0f, ix=VIEW_W+22, iy=40;
        DrawTextureEx(seekerTex,{ix,iy},0.0f,zoom,WHITE);
        DrawRectangleLines((int)ix,(int)iy,SN*(int)zoom,SN*(int)zoom,GRAY);
        if (seekerLock) DrawCircleLines((int)(ix+f.cx*zoom),(int)(iy+f.cy*zoom),9,GREEN);
        else { DrawRectangle((int)ix,(int)iy,SN*(int)zoom,SN*(int)zoom,Fade(BLACK,0.55f));
               DrawText(g_intLaunched?"NO SEEKER LOCK":"SEEKER OFFLINE",(int)ix+20,(int)iy+116,16,ORANGE); }

        // PPI scope
        {
            Vector2 sc={VIEW_W+150.0f,380.0f}; float R=70.0f;
            DrawCircle((int)sc.x,(int)sc.y,R+6,Fade(BLACK,0.7f));
            DrawCircleLines((int)sc.x,(int)sc.y,R,DARKGREEN);
            DrawCircleLines((int)sc.x,(int)sc.y,R*0.66f,Fade(DARKGREEN,0.6f));
            DrawCircleLines((int)sc.x,(int)sc.y,R*0.33f,Fade(DARKGREEN,0.6f));
            DrawLineEx(sc,{sc.x+R*cosf(radarSweep),sc.y-R*sinf(radarSweep)},2.0f,Fade(GREEN,0.85f));
            if (radarSees) {
                double tdx=s.tgt_pos.x-radarPos.x, tdy=s.tgt_pos.y-radarPos.y;
                double brg=atan2(tdy,tdx), rr=sqrt(tdx*tdx+tdy*tdy);
                float bd=(float)(std::min(rr/DETECT_RANGE,1.0)*R);
                float diff=(float)brg-radarSweep; while(diff>PI)diff-=2*PI; while(diff<-PI)diff+=2*PI;
                float br=expf(-(diff*diff)/(2*0.25f*0.25f));
                DrawCircleV({sc.x+bd*cosf((float)brg),sc.y-bd*sinf((float)brg)},4.0f,(Color){0,(unsigned char)(100+155*br),0,255});
            } else if (g_threatLaunched) DrawText("NO CONTACT",(int)(sc.x-34),(int)(sc.y-6),12,RED);
            if (g_intLaunched) {
                double idx=s.int_pos.x-radarPos.x, idy=s.int_pos.y-radarPos.y;
                double ib=atan2(idy,idx), irr=sqrt(idx*idx+idy*idy);
                float ibd=(float)(std::min(irr/DETECT_RANGE,1.0)*R);
                DrawCircleV({sc.x+ibd*cosf((float)ib),sc.y-ibd*sinf((float)ib)},4.0f,SKYBLUE);
            }
            DrawText("RADAR  grn=threat blu=int",(int)(sc.x-66),(int)(sc.y+R+6),10,DARKGREEN);
        }

        // controls
        {
            int cx=15, cy=118, cw=220, y=cy+22;
            DrawRectangle(cx-8,cy-8,cw+16,332,Fade(RAYWHITE,0.9f));
            GuiLabel((Rectangle){(float)cx,(float)cy,(float)cw,18},"CONTROLS");
            GuiLabel((Rectangle){(float)cx,(float)y,(float)cw,16},TextFormat("threat speed: %.0f m/s",pThreatSpeed));
            GuiSliderBar((Rectangle){(float)cx,(float)(y+18),(float)cw,14},"","",&pThreatSpeed,100,600); y+=36;
            GuiLabel((Rectangle){(float)cx,(float)y,(float)cw,16},TextFormat("threat launch height: %.0f m",pThreatAGL));
            GuiSliderBar((Rectangle){(float)cx,(float)(y+18),(float)cw,14},"","",&pThreatAGL,20,600); y+=36;
            GuiLabel((Rectangle){(float)cx,(float)y,(float)cw,16},TextFormat("radar height (AGL): %.0f m",pRadarAlt));
            GuiSliderBar((Rectangle){(float)cx,(float)(y+18),(float)cw,14},"","",&pRadarAlt,50,1500); y+=36;
            GuiLabel((Rectangle){(float)cx,(float)y,(float)cw,16},TextFormat("interceptor speed: %.0f m/s",pIntSpeed));
            GuiSliderBar((Rectangle){(float)cx,(float)(y+18),(float)cw,14},"","",&pIntSpeed,500,1500); y+=36;
            GuiLabel((Rectangle){(float)cx,(float)y,(float)cw,16},TextFormat("interceptor launch height: %.0f m",pIntAGL));
            GuiSliderBar((Rectangle){(float)cx,(float)(y+18),(float)cw,14},"","",&pIntAGL,20,600); y+=36;
            GuiLabel((Rectangle){(float)cx,(float)y,(float)cw,16},TextFormat("nav constant N: %.1f",pN));
            GuiSliderBar((Rectangle){(float)cx,(float)(y+18),(float)cw,14},"","",&pN,2,6); y+=36;
            if (GuiButton((Rectangle){(float)cx,(float)y,(float)cw,22}, lofted?"TRAJECTORY: LOFTED (high)":"TRAJECTORY: DEPRESSED (low)")) { lofted=!lofted; reset(); }
            y+=28;
            if (GuiButton((Rectangle){(float)cx,(float)y,(float)(cw/2-4),24},"LAUNCH")) g_threatLaunched=true;
            if (GuiButton((Rectangle){(float)(cx+cw/2+4),(float)y,(float)(cw/2-4),24},"RESET")) reset();
        }

        // range & minimum-speed readout (from launch to aim)
        {
            double lz0 = terrainAlt(thrLX,thrLY) + (double)pThreatAGL;
            double az0 = terrainAlt(thrAimX,thrAimY);
            double Rh0 = sqrt((thrAimX-thrLX)*(thrAimX-thrLX) + (thrAimY-thrLY)*(thrAimY-thrLY));
            double dh0 = az0 - lz0;
            double vmin = sqrt(9.81*(dh0 + sqrt(dh0*dh0 + Rh0*Rh0)));
            DrawText(TextFormat("launch -> target: %.0f m  (%.2f km)", Rh0, Rh0/1000.0), 15, 456, 14, DARKGRAY);
            DrawText(TextFormat("min speed to reach: %.0f m/s", vmin), 15, 474, 14,
                     (pThreatSpeed < vmin) ? RED : DARKGREEN);
        }

        // status
        const char* st; Color scol;
        if (intCrashed)            { st="INTERCEPTOR CRASHED into terrain"; scol=RED; }
        else if (threatCrashed)    { st="THREAT CRASHED into terrain (fell short)"; scol=DARKGRAY; }
        else if (impacted)         { st="THREAT IMPACT - defense failed"; scol=RED; }
        else if (intercepted)      { st=TextFormat("INTERCEPT - miss %.1f m",miss); scol=DARKGREEN; }
        else if (!g_threatLaunched){ st="ARMED - place objects (keys 1-4 + click), then SPACE/LAUNCH"; scol=DARKGRAY; }
        else if (!g_intLaunched)   { st=radarSees?"THREAT DETECTED - launching":"THREAT INBOUND - not detected"; scol=ORANGE; }
        else                       { st=seekerLock?"TERMINAL - seeker lock":"MIDCOURSE - radar guidance"; scol=seekerLock?DARKGREEN:ORANGE; }
        DrawText(st,20,20,20,scol);

        const char* pm[5]={"none","RADAR","SITE","THREAT","AIM"};
        DrawText(TextFormat("PLACE (keys 1-4, click terrain): %s",pm[placeMode]),20,SCREEN_H-44,14,DARKBLUE);
        DrawText("SPACE launch | right-drag orbit | wheel zoom | C coverage | R reset | ESC quit",20,SCREEN_H-24,12,GRAY);
        EndDrawing();
    }

    UnloadTexture(seekerTex); UnloadModel(terrain); UnloadImage(heightImg);
    CloseWindow();
    return 0;
}
