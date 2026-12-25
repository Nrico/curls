#include "puppet.h"
#include "raster.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <new>
#include <utility>
#include <initializer_list>

#include <stddef.h>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
static void* fastAlloc(size_t n) { void* p = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); return p ? p : malloc(n); }
#else
static void* fastAlloc(size_t n) { return malloc(n); }
#endif
#ifndef PUP_ASSETS_IN_RAM
#define PUP_ASSETS_IN_RAM 1   // copy the baked textures from flash into internal RAM at boot (~124 KB) to avoid flash-cache stalls
#endif

namespace pup {

uint16_t* g_fb = nullptr;
#ifdef PUP_STATS
unsigned long g_stat_tris = 0, g_stat_frags = 0;
#endif

// ============================================================ math
static const float TAU = 6.2831853f, DEG = 0.0174532925f, PIf = 3.14159265f;
static inline float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static inline float sstep(float a, float b, float x) { float t = clampf((x - a) / (b - a), 0.f, 1.f); return t * t * (3.f - 2.f * t); }
static inline float easeT(float t) { return t < .5f ? 4 * t * t * t : 1 - powf(-2 * t + 2, 3.f) / 2; }
static inline float crit(float cur, float goal, float speed, float dt) { return lerpf(cur, goal, 1.f - expf(-speed * dt)); }
static float wrapA(float a) { while (a > PIf) a -= TAU; while (a < -PIf) a += TAU; return a; }

static uint32_t rngS = 1;
static float rnd01() { rngS ^= rngS << 13; rngS ^= rngS >> 17; rngS ^= rngS << 5; return (rngS & 0xFFFFFF) / 16777216.f; }
static float rnd(float a, float b) { return a + rnd01() * (b - a); }
static float hnoise(int n, int seed) { uint32_t h = (uint32_t)n * 374761393u + (uint32_t)seed * 668265263u; h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16; return (h & 0xFFFFFF) / 16777216.f; }
static float noise1(float x, int seed) { int i = (int)floorf(x); float f = x - i, u = f * f * (3 - 2 * f); return lerpf(hnoise(i, seed), hnoise(i + 1, seed), u) * 2 - 1; }
static float fbm(float x, int s) { return noise1(x, s) * .65f + noise1(x * 2.13f, s + 3) * .35f; }

struct Mat { float a, b, c, d, e, f; };
static inline Mat mmul(const Mat& A, const Mat& B) {
  return {A.a * B.a + A.c * B.b, A.b * B.a + A.d * B.b, A.a * B.c + A.c * B.d, A.b * B.c + A.d * B.d,
          A.a * B.e + A.c * B.f + A.e, A.b * B.e + A.d * B.f + A.f};
}
static inline void mapply(const Mat& m, float x, float y, float& ox, float& oy) { ox = m.a * x + m.c * y + m.e; oy = m.b * x + m.d * y + m.f; }
static inline float mang(const Mat& m) { return atan2f(m.b, m.a); }
static Mat localMat(float px, float py, float ox, float oy, float rot, float sx, float sy, float sh) {
  float c = cosf(rot), s = sinf(rot);
  float a = c * sx, b = s * sx, cc = (c * sh - s) * sy, d = (s * sh + c) * sy;
  return {a, b, cc, d, px + ox - (a * px + cc * py), py + oy - (b * px + d * py)};
}

// ============================================================ skeleton
enum { B_ROOT, B_HIPS, B_SPINE, B_NECK, B_HEAD, B_UPL, B_FOL, B_HAL, B_UPR, B_FOR, B_HAR, B_THL, B_SHL, B_FTL, B_THR, B_SHR, B_FTR, NBONE };
struct Bone { int parent; float x, y, ox, oy, rot, sx, sy, sh; Mat world; };
static Bone bn[NBONE];
static void mkBone(int id, int parent, float x, float y) { bn[id] = {parent, x, y, 0, 0, 0, 1, 1, 0, {1, 0, 0, 1, 0, 0}}; }
static void updBone(Bone& b) {
  Mat L = localMat(b.x, b.y, b.ox, b.oy, b.rot, b.sx, b.sy, b.sh);
  b.world = b.parent >= 0 ? mmul(bn[b.parent].world, L) : L;
}
static void posed(int i, float& x, float& y) { mapply(bn[i].world, bn[i].x, bn[i].y, x, y); }

static void solveIK(int iu, int ifo, int iha, float tx, float ty, float bend) {
  Bone &up = bn[iu], &fo = bn[ifo], &ha = bn[iha];
  updBone(up);
  float Sx, Sy; mapply(up.world, up.x, up.y, Sx, Sy);
  float L1 = hypotf(fo.x - up.x, fo.y - up.y), L2 = hypotf(ha.x - fo.x, ha.y - fo.y);
  float dx = tx - Sx, dy = ty - Sy, d = hypotf(dx, dy);
  d = clampf(d, fabsf(L1 - L2) + 1.f, L1 + L2 - .25f);
  float a = atan2f(dy, dx);
  float ca = clampf((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1.f, 1.f);
  float th1 = a + bend * acosf(ca);
  float Ex = Sx + L1 * cosf(th1), Ey = Sy + L1 * sinf(th1);
  float Wx = Sx + d * cosf(a), Wy = Sy + d * sinf(a);
  float th2 = atan2f(Wy - Ey, Wx - Ex);
  float phiP = mang(bn[up.parent].world);
  float u0 = atan2f(fo.y - up.y, fo.x - up.x), v0 = atan2f(ha.y - fo.y, ha.x - fo.x);
  up.rot = wrapA(th1 - u0 - phiP);
  fo.rot = wrapA(th2 - v0 - phiP - up.rot);
  updBone(up); updBone(fo);
}

// ============================================================ state
struct Body {
  float rootX, rootY, hipX, hipY, spineRot, spineSY, spineSX, spineSh, neckRot, headRot, headSX, headSY, yaw, pitch,
        hLx, hLy, hRx, hRy, hLr, hRr, hLabs, hLabsW, hRabs, hRabsW, frontL, frontR, fLx, fLy, fRx, fRy, fLa, fRa, feetFollow;
};
constexpr int NBODY = sizeof(Body) / sizeof(float);
static_assert(NBODY == 33, "Body layout");
static const bool BODY_FAST[NBODY] = {0,1,0,1,0,1,1,1,0,0,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,0};
static inline float* arr(Body& b) { return &b.rootX; }

enum { B_RAISE, B_TILT, B_ARCH, B_STRETCH, B_THICK, B_SQUEEZE, B_TWIST, B_INNER, NBP };
enum { FK_UPL = 16, FK_UPR, FK_LOWL, FK_LOWR, FK_LIDTILT, FK_ARCH, FK_EYESCALE, FK_MOPEN, FK_MWIDTH, FK_MSMILE, FK_MASYM, FK_MOFFY, FK_CHEEK, NF };
constexpr int FK_BL = 0, FK_BR = 8;
constexpr int SYMB = 100, SYM_UP = 200, SYM_LOW = 201;

struct ExprDef { float v[NF]; int mouth; const char* name; uint8_t r, g, b; };
static ExprDef EX[E_COUNT];
static void defExpr(int id, const char* name, int mouth, uint8_t r, uint8_t g, uint8_t b, std::initializer_list<std::pair<int, float>> l) {
  ExprDef& e = EX[id]; memset(e.v, 0, sizeof(e.v)); e.mouth = mouth; e.name = name; e.r = r; e.g = g; e.b = b;
  for (auto& kv : l) {
    int k = kv.first; float v = kv.second;
    if (k >= SYMB && k < SYMB + NBP) { e.v[FK_BL + k - SYMB] = v; e.v[FK_BR + k - SYMB] = v; }
    else if (k == SYM_UP) { e.v[FK_UPL] = v; e.v[FK_UPR] = v; }
    else if (k == SYM_LOW) { e.v[FK_LOWL] = v; e.v[FK_LOWR] = v; }
    else e.v[k] = v;
  }
}
struct MicroDef { float v[NF]; float d; };
static MicroDef MIC[MICRO_COUNT];
static void defMicro(int id, float d, std::initializer_list<std::pair<int, float>> l) {
  MicroDef& m = MIC[id]; memset(m.v, 0, sizeof(m.v)); m.d = d;
  for (auto& kv : l) {
    int k = kv.first; float v = kv.second;
    if (k >= SYMB && k < SYMB + NBP) { m.v[FK_BL + k - SYMB] = v; m.v[FK_BR + k - SYMB] = v; }
    else if (k == SYM_UP) { m.v[FK_UPL] = v; m.v[FK_UPR] = v; }
    else if (k == SYM_LOW) { m.v[FK_LOWL] = v; m.v[FK_LOWR] = v; }
    else m.v[k] = v;
  }
}
#define BL(n) (FK_BL + B_##n)
#define BR(n) (FK_BR + B_##n)
#define BS(n) (SYMB + B_##n)

static void buildTables() {
  defExpr(E_NEUTRAL, "neutral", T_M_FLAT, 120, 120, 140, {{FK_MSMILE, .15f}});
  defExpr(E_HAPPY, "happy", T_M_SMILE, 255, 190, 60, {{BS(RAISE), 3}, {BS(ARCH), .35f}, {SYM_LOW, .22f}, {FK_MSMILE, .35f}, {FK_CHEEK, 1}});
  defExpr(E_JOY, "laughing", T_M_LAUGH, 255, 150, 40, {{BS(RAISE), 6}, {BS(ARCH), .5f}, {BS(TILT), .15f}, {SYM_UP, .28f}, {SYM_LOW, .62f}, {FK_ARCH, .55f}, {FK_MOPEN, .12f}, {FK_MSMILE, .3f}, {FK_CHEEK, 1}});
  defExpr(E_GRIN, "grin", T_M_GRIN, 255, 210, 60, {{BS(RAISE), 2}, {BS(ARCH), .25f}, {SYM_LOW, .3f}, {FK_MSMILE, .25f}, {FK_MWIDTH, .06f}, {FK_CHEEK, 1}});
  defExpr(E_SURPRISED, "surprised", T_M_O, 80, 200, 255, {{BS(RAISE), 15}, {BS(ARCH), .7f}, {BS(STRETCH), .06f}, {BS(THICK), -.08f}, {SYM_UP, -.06f}, {FK_EYESCALE, .12f}, {FK_MOPEN, .3f}});
  defExpr(E_ANGRY, "angry", T_M_FLAT, 255, 40, 30, {{BS(RAISE), -5}, {BS(TILT), -1.0f}, {BS(SQUEEZE), 5}, {BS(THICK), .18f}, {BS(TWIST), .45f}, {BS(ARCH), -.15f}, {SYM_UP, .32f}, {FK_LIDTILT, .45f}, {FK_MSMILE, -.7f}, {FK_MWIDTH, -.12f}});
  defExpr(E_SAD, "sad", T_M_FLAT, 60, 90, 230, {{BS(RAISE), 1}, {BS(TILT), .95f}, {BS(INNER), .5f}, {BS(ARCH), -.25f}, {SYM_UP, .34f}, {FK_LIDTILT, -.35f}, {FK_MSMILE, -.85f}, {FK_MOFFY, 2}, {FK_MWIDTH, -.08f}});
  defExpr(E_SCARED, "scared", T_M_O, 170, 80, 255, {{BS(RAISE), 9}, {BS(TILT), .9f}, {BS(INNER), .6f}, {BS(SQUEEZE), 3}, {BS(TWIST), -.3f}, {FK_EYESCALE, -.08f}, {SYM_UP, -.05f}, {FK_MOPEN, -.35f}, {FK_MWIDTH, -.2f}});
  defExpr(E_SKEPTICAL, "skeptical", T_M_FLAT, 200, 200, 90, {{BL(RAISE), 11}, {BL(ARCH), .65f}, {BL(TILT), .2f}, {BR(RAISE), -3}, {BR(TILT), -.55f}, {BR(SQUEEZE), 2}, {FK_UPR, .38f}, {FK_LOWR, .12f}, {FK_MASYM, .55f}, {FK_MSMILE, -.05f}});
  defExpr(E_SMUG, "smug", T_M_SMILE, 255, 120, 200, {{BL(RAISE), 1}, {BR(RAISE), 5}, {BR(ARCH), .4f}, {BL(TILT), -.2f}, {FK_UPL, .42f}, {FK_UPR, .38f}, {FK_LOWL, .1f}, {FK_LOWR, .1f}, {FK_MASYM, -.7f}, {FK_MSMILE, .15f}, {FK_MWIDTH, -.12f}});
  defExpr(E_DISGUST, "disgusted", T_M_FLAT, 120, 200, 40, {{BL(RAISE), -4}, {BR(RAISE), -2}, {BL(TILT), -.6f}, {BR(TILT), -.3f}, {BL(SQUEEZE), 5}, {BR(SQUEEZE), 4}, {BL(TWIST), .4f}, {FK_LOWL, .38f}, {FK_LOWR, .2f}, {FK_UPL, .2f}, {FK_MASYM, .9f}, {FK_MSMILE, -.4f}, {FK_MOFFY, -1}});
  defExpr(E_SLEEPY, "sleepy", T_M_FLAT, 90, 90, 160, {{BS(RAISE), -2}, {BS(TILT), .3f}, {SYM_UP, .62f}, {FK_MSMILE, .05f}, {FK_MOFFY, 1}});
  defExpr(E_MISCHIEF, "mischief", T_M_GRIN, 255, 90, 160, {{BL(RAISE), 7}, {BL(TILT), -.7f}, {BL(ARCH), .5f}, {BR(RAISE), 4}, {BR(TILT), -.9f}, {BR(SQUEEZE), 3}, {FK_UPL, .3f}, {FK_UPR, .36f}, {FK_LOWL, .22f}, {FK_LOWR, .22f}, {FK_MASYM, -.4f}, {FK_MSMILE, .3f}, {FK_MWIDTH, -.05f}});
  defExpr(E_THINKING, "thinking", T_M_FLAT, 60, 170, 170, {{BL(RAISE), 6}, {BL(ARCH), .4f}, {BR(RAISE), -2}, {BR(TILT), -.4f}, {BR(SQUEEZE), 2}, {FK_UPL, .1f}, {FK_UPR, .22f}, {FK_MASYM, -.6f}, {FK_MSMILE, -.15f}, {FK_MWIDTH, -.15f}});
  defExpr(E_YAWN, "yawn", T_M_O, 140, 120, 200, {{BS(RAISE), 7}, {BS(TILT), .5f}, {BS(INNER), .3f}, {SYM_UP, .75f}, {SYM_LOW, .3f}, {FK_MOPEN, .9f}, {FK_MWIDTH, .1f}});

  defMicro(0, .32f, {{BS(RAISE), 7}, {BS(ARCH), .3f}});
  defMicro(1, .45f, {{BL(RAISE), 6}, {BL(TILT), .35f}, {BL(ARCH), .3f}});
  defMicro(2, .45f, {{BR(RAISE), 6}, {BR(TILT), .35f}, {BR(ARCH), .3f}});
  defMicro(3, .4f, {{BS(SQUEEZE), 3.5f}, {BS(TILT), -.45f}, {BS(RAISE), -2}, {BS(TWIST), .3f}});
  defMicro(4, .5f, {{FK_MASYM, .55f}, {FK_MSMILE, .25f}});
  defMicro(5, .5f, {{FK_MASYM, -.55f}, {FK_MSMILE, .25f}});
  defMicro(6, .45f, {{FK_MWIDTH, -.14f}, {FK_MOPEN, -.3f}, {FK_MSMILE, -.15f}});
  defMicro(7, .38f, {{SYM_LOW, .3f}, {SYM_UP, .2f}});
  defMicro(8, .3f, {{FK_EYESCALE, .07f}, {SYM_UP, -.08f}, {BS(RAISE), 3}});
  defMicro(9, .42f, {{BL(RAISE), -3}, {BL(TILT), -.5f}, {BL(SQUEEZE), 3}, {FK_LOWL, .25f}, {FK_MASYM, .6f}, {FK_MSMILE, -.2f}});
  defMicro(10, .55f, {{BS(TILT), .6f}, {BS(INNER), .35f}, {FK_MSMILE, -.35f}});
  defMicro(11, .5f, {{BL(TWIST), .6f}, {BR(TWIST), -.6f}, {BL(ARCH), .4f}, {BR(ARCH), -.3f}});
}

struct MicroActive { int id; float t, d, s; };
static const int MAXMIC = 8;

static struct State {
  float t = 0, energy = 1, intensity = 1;
  Body body, goal;
  float face[NF], fgoal[NF], mic[NF];
  float gaze[2] = {0, 0}, gazeGoal[2] = {0, 0}, gazeTimer = 0;
  float blink = 0, blinkT = -1, nextBlink = 1.5f; bool blinkOn = true;
  float handOpen = 0;
  int mouthA = T_M_FLAT, mouthB = T_M_FLAT; float mouthFade = 1;
  bool talk = false; float talkT = 0, talkOpen = 0, mtimer = 0;
  float hT[2][2]; bool hTinit[2] = {false, false}; float hV[2][2] = {{0, 0}, {0, 0}};
  float headPx = 0, headPy = 0; bool headInit = false; float headVx = 0, headVy = 0, headAng = 0, yawPrev = 0; bool yawInit = false;
  int curExpr = E_NEUTRAL;
  float zoom = .168f, camX = 250, camY = 358, zoomGoal = .168f, camXGoal = 250, camYGoal = 358;
  bool closeup = false;
} S;

static MicroActive micAct[MAXMIC]; static int nMic = 0;
static bool autoOn = true, microOn = true; static float nextAuto = 3, nextAutoFace = 6, nextMicro = 2;
enum CameraShot { C_WIDE, C_FACE, C_HAIR, C_HAND, C_FEET, C_MOUTH, C_EYE, C_CURL };
static struct Camera {
  bool automatic=true, waggleKick=false;
  int shot=C_WIDE, side=0, curl=0, lastExpr=E_NEUTRAL;
  float remaining=7, age=0, manual=0, cooldown=0, detailCooldown=60, shakeFocus=0;
  uint32_t rng=0x9e3779b9;
} camera;
static float cameraRandom() {
  camera.rng^=camera.rng<<13; camera.rng^=camera.rng>>17; camera.rng^=camera.rng<<5;
  return (camera.rng&0xffffff)/16777216.f;
}
static void chooseShot(int shot, float seconds) {
  camera.shot=shot; camera.remaining=seconds; camera.age=0;
  camera.side=cameraRandom()<.5f?0:1; camera.curl=int(cameraRandom()*11)%11;
  S.closeup=shot!=C_WIDE;
  if(shot>=C_HAIR) camera.detailCooldown=60+cameraRandom()*60;
}
void setCameraAuto(bool on) { camera.automatic=on; camera.manual=0; chooseShot(C_WIDE,6); }
void setCameraShot(int shot) { if(shot<0 || shot>C_CURL) return; chooseShot(shot,5); camera.manual=12; }
int currentCameraShot() { return camera.shot; }
static void updateCamera(float dt);
static uint16_t bgTop = 0xCE59, bgBot = 0xA4F4;
static struct Background {
  bool automatic=true; int lastMood=0, palette=-1;
  float remaining=25, blend=1;
  uint16_t from[2]={0xCE59,0xA4F4}, to[2]={0xCE59,0xA4F4};
  uint32_t rng=1;
} background;
static float backgroundRandom() {
  background.rng^=background.rng<<13; background.rng^=background.rng>>17; background.rng^=background.rng<<5;
  return (background.rng&0xffffff)/16777216.f;
}
static uint16_t rgb565(int r,int g,int b) { return ((r>>3)<<11)|((g>>2)<<5)|(b>>3); }
static uint16_t blend565(uint16_t a,uint16_t b,float t) {
  int r=int(lerpf((a>>11)&31,(b>>11)&31,t)+.5f);
  int g=int(lerpf((a>>5)&63,(b>>5)&63,t)+.5f);
  int bl=int(lerpf(a&31,b&31,t)+.5f);
  return (r<<11)|(g<<5)|bl;
}

// ============================================================ actions
struct Out { Body b; float handOpen; float gazeX, gazeY; bool hasGaze; };
typedef std::initializer_list<std::pair<float, float>> Keys;
static float trk(Keys k, float u) {
  auto it = k.begin(); if (u <= it->first) return it->second;
  for (;;) { auto n = it + 1; if (n == k.end()) return it->second; if (u <= n->first) return lerpf(it->second, n->second, easeT((u - it->first) / (n->first - it->first))); it = n; }
}
static float env(float u, float a = .12f, float b = .15f) { return sstep(0, a, u) * (1 - sstep(1 - b, 1, u)); }

static void act_sway(float u, Out& o) { float s = sinf(u * TAU); o.b.hipX = 7 * s; o.b.spineRot = -2.2f * s; o.b.headRot = 2.5f * s; o.b.hipY = 2 * fabsf(s); o.b.neckRot = s; }
static void act_look(float u, Out& o) {
  float y = trk({{0, 0}, {.12f, -1}, {.4f, -1}, {.52f, 1}, {.8f, 1}, {.92f, 0}}, u);
  o.b.yaw = y * .9f; o.b.headRot = y * 4; o.b.spineSh = y * .03f; o.hasGaze = true;
  o.gazeX = trk({{0, 0}, {.08f, -1}, {.4f, -1}, {.47f, 1}, {.8f, 1}, {.88f, 0}}, u) * 2.6f;
  o.b.pitch = trk({{0, 0}, {.3f, -.3f}, {.6f, .2f}, {1, 0}}, u); o.b.hipX = y * -2;
}
static void act_wave(float u, Out& o) {
  float w = env(u, .16f, .2f), osc = sinf(u * TAU * 5.5f) * sstep(.15f, .25f, u) * (1 - sstep(.78f, .86f, u));
  o.b.hLx = -36 * w + 10 * osc; o.b.hLy = -50 * w + 3 * fabsf(osc); o.b.hLabs = -105 + 24 * osc; o.b.hLabsW = sstep(.05f, .2f, u) * (1 - sstep(.84f, .97f, u));
  o.handOpen = sstep(.08f, .18f, u) * (1 - sstep(.86f, .95f, u));
  o.b.spineRot = 3 * w; o.b.headRot = -5 * w + 2 * osc; o.b.hipX = 4 * w; o.b.yaw = -.25f * w;
}
static void act_stretch(float u, Out& o) {
  float w = trk({{0, 0}, {.18f, 1}, {.62f, 1}, {.82f, 0}}, u), q = sinf(u * TAU * 1.4f) * w;
  o.b.hLx = -80 * w; o.b.hLy = -110 * w; o.b.hRx = 80 * w; o.b.hRy = -110 * w; o.b.hLr = 70 * w; o.b.hRr = -70 * w;
  o.b.spineSY = .05f * w; o.b.spineSX = -.02f * w; o.b.headSY = .05f * w; o.b.headSX = -.03f * w; o.b.rootY = -5 * w;
  o.b.headRot = 6 * q; o.b.spineRot = 2.5f * q; o.b.pitch = -.35f * w; o.b.hipY = -2 * w;
}
static void act_shrug(float u, Out& o) {
  float w = trk({{0, 0}, {.2f, 1}, {.55f, 1}, {.75f, 0}}, u);
  o.b.hLx = -30 * w; o.b.hLy = -26 * w; o.b.hRx = 30 * w; o.b.hRy = -26 * w; o.b.hLr = 70 * w; o.b.hRr = -70 * w;
  o.b.spineSY = .03f * w; o.b.headRot = 8 * w; o.b.neckRot = 2 * w; o.b.headSY = -.02f * w; o.b.yaw = .15f * w;
}
static void act_hop(float u, Out& o) {
  float air = fmaxf(0, sinf(clampf((u - .3f) / .32f, 0, 1) * PIf));
  float squat = trk({{0, 0}, {.22f, 1}, {.3f, -.3f}, {.62f, -.2f}, {.7f, 1.1f}, {.85f, -.1f}, {1, 0}}, u);
  o.b.rootY = -95 * air; o.b.hipY = 16 * squat; o.b.feetFollow = 1; o.b.fLa = -10 * air; o.b.fRa = 10 * air;
  o.b.spineSY = -.06f * squat + .05f * air; o.b.spineSX = .03f * squat; o.b.headSY = -.07f * squat + .06f * air; o.b.headSX = .05f * squat - .03f * air;
  o.b.hLx = -30 * air + 6 * squat; o.b.hLy = -35 * air + 4 * squat; o.b.hRx = 30 * air - 6 * squat; o.b.hRy = -35 * air + 4 * squat;
  o.b.hLr = 40 * air; o.b.hRr = -40 * air; o.b.pitch = .3f * squat - .3f * air;
}
static void act_cheer(float u, Out& o) {
  float w = env(u, .1f, .15f), beat = fmaxf(0, sinf(u * TAU * 4)), b2 = sinf(u * TAU * 4);
  o.b.hLx = -70 * w; o.b.hLy = (-95 + 14 * b2) * w; o.b.hRx = 70 * w; o.b.hRy = (-95 - 14 * b2) * w; o.b.hLr = 60 * w; o.b.hRr = -60 * w;
  o.b.rootY = -22 * beat * w; o.b.feetFollow = 1; o.b.hipY = 6 * (1 - beat) * w; o.b.headSY = .05f * beat * w - .03f * (1 - beat) * w;
  o.b.headRot = 6 * b2 * w; o.b.spineRot = 2 * b2 * w; o.b.fLa = -6 * beat; o.b.fRa = 6 * beat;
}
static void act_startle(float u, Out& o) {
  float k = trk({{0, 0}, {.06f, 1}, {.3f, .85f}, {.7f, .3f}, {1, 0}}, u), j = sinf(clampf(u / .18f, 0, 1) * PIf);
  o.b.rootY = -28 * j; o.b.feetFollow = 1; o.b.hipY = 4 * k; o.b.hipX = -6 * k;
  o.b.hLx = -55 * k; o.b.hLy = -40 * k; o.b.hRx = 55 * k; o.b.hRy = -40 * k; o.b.hLr = 80 * k; o.b.hRr = -80 * k;
  o.b.headSY = .09f * j - .02f * k; o.b.headSX = -.05f * j; o.b.spineRot = -4 * k; o.b.pitch = -.4f * k; o.b.headRot = -5 * k;
}
static void act_sulk(float u, Out& o) {
  float w = trk({{0, 0}, {.18f, 1}, {.75f, 1}, {.95f, 0}}, u), s = sinf(u * TAU * 1.5f);
  o.b.spineSY = -.04f * w; o.b.spineSX = .015f * w; o.b.pitch = .7f * w; o.b.headRot = 7 * w + 2 * s * w; o.b.hipY = 5 * w; o.b.neckRot = 3 * w;
  o.b.hLx = 6 * w; o.b.hRx = -6 * w; o.b.hLy = 4 * w; o.b.hRy = 4 * w; o.b.fRx = -6 * w; o.b.fRa = -12 * w * (s > 0 ? s : 0);
}
static void act_tap(float u, Out& o) {
  float w = env(u, .1f, .12f), tap = fmaxf(0, sinf(u * TAU * 9)) * w;
  o.b.fRa = -18 * tap; o.b.fRy = -4 * tap; o.b.hipX = -5 * w; o.b.spineRot = 2 * w; o.b.headRot = -4 * w + 1.5f * tap;
  o.b.hLx = 14 * w; o.b.hLy = -16 * w; o.b.hRx = -14 * w; o.b.hRy = -16 * w; o.b.hLr = -30 * w; o.b.hRr = 30 * w;
}
static void act_think(float u, Out& o) {
  float w = trk({{0, 0}, {.18f, 1}, {.78f, 1}, {.95f, 0}}, u), tap = sinf(u * TAU * 3) * w;
  o.b.hRx = -33 * w; o.b.hRy = -56 * w; o.b.hRabs = -118 + 6 * tap; o.b.hRabsW = w; o.b.frontR = w > .35f ? 1.f : 0.f;
  o.b.headRot = -6 * w; o.b.yaw = .35f * w; o.b.pitch = -.2f * w; o.hasGaze = true; o.gazeX = 2 * w; o.gazeY = -2.2f * w; o.b.hipX = 3 * w;
}
static void act_dance(float u, Out& o) {
  float w = env(u, .08f, .12f), bt = u * TAU * 8, b = sinf(bt);
  float h1 = sinf(bt / 2);
  o.b.hipX = 10 * h1 * w; o.b.hipY = (4 + 8 * fabsf(b)) * w; o.b.spineRot = -4 * h1 * w; o.b.spineSh = .05f * h1 * w;
  o.b.headRot = 7 * sinf(bt / 2 + .6f) * w; o.b.headSY = .04f * fabsf(b) * w; o.b.yaw = .4f * sinf(bt / 4) * w;
  o.b.hLx = (-40 + 20 * b) * w; o.b.hLy = (-50 - 25 * fmaxf(0, b)) * w; o.b.hRx = (40 + 20 * b) * w; o.b.hRy = (-50 - 25 * fmaxf(0, -b)) * w;
  o.b.hLr = 50 * w; o.b.hRr = -50 * w;
  o.b.fLy = -8 * fmaxf(0, h1) * w; o.b.fRy = -8 * fmaxf(0, -h1) * w; o.b.fLa = -10 * fmaxf(0, h1) * w; o.b.fRa = 10 * fmaxf(0, -h1) * w;
}
struct FaceKey { float t; int e; };
struct ActionDef { const char* name; float dur; void (*f)(float, Out&); const FaceKey* faces; int nf; };
static const FaceKey fk_look[] = {{0, E_THINKING}, {.45f, E_SKEPTICAL}, {.85f, E_NEUTRAL}};
static const FaceKey fk_wave[] = {{0, E_HAPPY}, {.25f, E_JOY}, {.8f, E_HAPPY}};
static const FaceKey fk_stretch[] = {{0, E_NEUTRAL}, {.12f, E_YAWN}, {.7f, E_HAPPY}, {.9f, E_NEUTRAL}};
static const FaceKey fk_shrug[] = {{0, E_SKEPTICAL}, {.85f, E_NEUTRAL}};
static const FaceKey fk_hop[] = {{0, E_GRIN}, {.3f, E_JOY}, {.8f, E_HAPPY}};
static const FaceKey fk_cheer[] = {{0, E_JOY}, {.9f, E_HAPPY}};
static const FaceKey fk_startle[] = {{0, E_SURPRISED}, {.35f, E_SCARED}, {.8f, E_NEUTRAL}};
static const FaceKey fk_sulk[] = {{0, E_SAD}, {.85f, E_NEUTRAL}};
static const FaceKey fk_tap[] = {{0, E_SKEPTICAL}, {.5f, E_ANGRY}, {.85f, E_NEUTRAL}};
static const FaceKey fk_think[] = {{0, E_THINKING}, {.6f, E_SKEPTICAL}, {.9f, E_NEUTRAL}};
static const FaceKey fk_dance[] = {{0, E_GRIN}, {.3f, E_MISCHIEF}, {.6f, E_JOY}, {.9f, E_HAPPY}};
static const ActionDef ACT[A_COUNT] = {
  {"sway", 6, act_sway, nullptr, 0}, {"look around", 5.2f, act_look, fk_look, 3}, {"wave", 4.2f, act_wave, fk_wave, 3},
  {"stretch", 5.4f, act_stretch, fk_stretch, 4}, {"shrug", 2.6f, act_shrug, fk_shrug, 2}, {"hop", 1.9f, act_hop, fk_hop, 3},
  {"cheer", 3.6f, act_cheer, fk_cheer, 2}, {"startle", 2.4f, act_startle, fk_startle, 3}, {"sulk", 5, act_sulk, fk_sulk, 2},
  {"foot tap", 3.8f, act_tap, fk_tap, 3}, {"think", 4.6f, act_think, fk_think, 3}, {"dance", 6.4f, act_dance, fk_dance, 4}};
static struct { int id; float t, dur; int faceIdx; bool moodDriven; } act = {-1, 0, 1, -1};

enum Mood { M_RELAXED, M_CHEERFUL, M_NEUTRAL, M_GRUMPY };
static struct MoodState { int id=M_RELAXED; float remaining=180, bigCooldown=25; } mood;
int currentMood() { return mood.id; }
const char* moodName() { static const char* names[]={"relaxed","cheerful","neutral","angry/suspicious"}; return names[mood.id]; }

// ============================================================ API (state changes)
static void setMouth(int m) { if (m == S.mouthB) return; S.mouthA = S.mouthB; S.mouthB = m; S.mouthFade = 0; }
void setExpr(int e) {
  if (e < 0 || e >= E_COUNT) return;
  S.curExpr = e; memcpy(S.fgoal, EX[e].v, sizeof(S.fgoal)); setMouth(EX[e].mouth);
}
void play(int a) { if (a < 0 || a >= A_COUNT) return; act.id = a; act.t = 0; act.dur = ACT[a].dur / fmaxf(.5f, S.energy); act.faceIdx = -1; act.moodDriven=false; }
void micro(int i) {
  if (i < 0 || i >= MICRO_COUNT) i = (int)(rnd01() * MICRO_COUNT) % MICRO_COUNT;
  if (nMic >= MAXMIC) return;
  micAct[nMic++] = {i, 0, MIC[i].d * rnd(.8f, 1.3f), rnd(.6f, 1.1f)};
}
void poke() { S.headVx += 900; micro(rnd01() < .5f ? 0 : 8); play(rnd01() < .5f ? A_STARTLE : A_HOP); }
void setAuto(bool on) { autoOn = on; if (on) { nextAuto = 1; nextAutoFace = 2; } }
void setMicroAuto(bool on) { microOn = on; }
void setCloseup(bool on) { setCameraShot(on ? C_FACE : C_WIDE); }
void setTalking(bool on) { S.talk = on; }
void setEnergy(float e) { S.energy = e; }
void setIntensity(float i) { S.intensity = i; }
void setBlink(bool on) { S.blinkOn = on; }
void setBackground(uint16_t top, uint16_t bottom) { background.automatic=false; bgTop = top; bgBot = bottom; }
int currentAction() { return act.id; }
int currentExpr() { return S.curExpr; }
bool closeup() { return S.closeup; }
bool autopilot() { return autoOn; }
const char* actionName(int a) { return (a >= 0 && a < A_COUNT) ? ACT[a].name : "idle"; }
const char* exprName(int e) { return (e >= 0 && e < E_COUNT) ? EX[e].name : "?"; }
void exprColor(int e, uint8_t& r, uint8_t& g, uint8_t& b) { if (e < 0 || e >= E_COUNT) e = 0; r = EX[e].r; g = EX[e].g; b = EX[e].b; }

// ============================================================ hair springs
struct Curl { float rx, ry, dx, dy, th, vel, k, c, len; int seed; };
static Curl curls[11];
static void hairImpulse(float strength, float direction) {
  strength=clampf(strength,0,2.2f); direction=direction<0?-1.f:1.f;
  for(int i=0;i<11;++i) {
    Curl& c=curls[i];
    // Different curl lengths and spring constants make the bounce settle naturally.
    float sign=c.dx<0?-1.f:1.f;
    float kick=(4.5f+strength*3.5f)*(0.75f+float(i%4)*.1f);
    c.vel=clampf(c.vel+direction*sign*kick,-16.f,16.f);
  }
}

void shakeHair(float strength, float direction) {
  if(camera.shakeFocus<=0 || camera.shot!=C_HAIR) chooseShot(C_HAIR,4.5f);
  camera.remaining=4.5f; camera.manual=4.5f; camera.shakeFocus=4.5f;
  camera.waggleKick=false;
  hairImpulse(strength,direction);
}

// ============================================================ update
static int moodFace() {
  float r=rnd01();
  switch(mood.id) {
    case M_CHEERFUL: return r<.65f?E_HAPPY:(r<.94f?E_GRIN:E_JOY);
    case M_GRUMPY: return r<.55f?E_SKEPTICAL:(r<.88f?E_ANGRY:E_THINKING);
    case M_NEUTRAL: return r<.85f?E_NEUTRAL:E_THINKING;
    default: return r<.78f?E_NEUTRAL:E_HAPPY;
  }
}
static bool moodAllowsFace(int e) {
  switch(mood.id) {
    case M_CHEERFUL: return e==E_HAPPY || e==E_GRIN || e==E_JOY;
    case M_GRUMPY: return e==E_ANGRY || e==E_SKEPTICAL || e==E_THINKING;
    case M_NEUTRAL: return e==E_NEUTRAL || e==E_THINKING;
    default: return e==E_NEUTRAL || e==E_HAPPY;
  }
}
static int moodAction() {
  float r=rnd01();
  if(mood.id==M_CHEERFUL) {
    if(mood.bigCooldown<=0 && r<.25f) {
      mood.bigCooldown=rnd(25,45);
      const int big[]={A_CHEER,A_HOP,A_DANCE}; return big[int(rnd01()*3)%3];
    }
    return r<.65f?A_SWAY:(r<.85f?A_LOOK:A_WAVE);
  }
  if(mood.id==M_GRUMPY) return r<.35f?A_LOOK:(r<.65f?A_THINK:(r<.88f?A_TAP:A_SHRUG));
  return r<.60f?A_SWAY:(r<.90f?A_LOOK:A_STRETCH);
}
static void enterMood(int id) {
  mood.id=id;
  switch(id) {
    case M_CHEERFUL: mood.remaining=rnd(60,120); break;
    case M_GRUMPY: mood.remaining=rnd(30,60); break;
    case M_NEUTRAL: mood.remaining=rnd(45,90); break;
    default: mood.remaining=rnd(120,240); break;
  }
  mood.bigCooldown=rnd(15,30); nMic=0;
  setExpr(moodFace()); nextAutoFace=rnd(9,16);
}

static void updateBackground(float dt) {
  if(!background.automatic) return;
  background.remaining-=dt;
  if(background.lastMood!=mood.id || background.remaining<=0) {
    bool newMood=background.lastMood!=mood.id;
    background.lastMood=mood.id;
    background.from[0]=bgTop; background.from[1]=bgBot;
    // A white period is occasional and shorter than a colored period.
    bool white=backgroundRandom()<.10f && background.palette!=99;
    uint16_t top=0xCE59,bottom=0xA4F4; int selected=-1;
    if(white) {top=bottom=0xFFFF;selected=99;}
    else if(mood.id==M_CHEERFUL || mood.id==M_GRUMPY) {
      static const uint8_t happy[5][6]={
        {255,102,110,235,40,65}, {255,242,116,255,198,49},
        {159,241,145,55,194,123}, {255,176,221,241,91,176},
        {255,145,118,255,77,96}
      };
      static const uint8_t angry[5][6]={
        {130,38,57,49,18,35}, {65,58,78,19,20,32},
        {132,137,151,59,64,78}, {115,63,146,39,24,66},
        {77,48,71,27,20,31}
      };
      selected=int(backgroundRandom()*5)%5;
      if(!newMood && selected==background.palette) selected=(selected+1)%5;
      const uint8_t* c=mood.id==M_CHEERFUL?happy[selected]:angry[selected];
      top=rgb565(c[0],c[1],c[2]);bottom=rgb565(c[3],c[4],c[5]);
    }
    background.palette=selected; background.to[0]=top; background.to[1]=bottom;
    background.blend=0;
    background.remaining=white?12+backgroundRandom()*8:22+backgroundRandom()*18;
  }
  background.blend=fminf(1,background.blend+dt/2.5f);
  float t=background.blend, eased=t*t*(3-2*t);
  bgTop=blend565(background.from[0],background.to[0],eased);
  bgBot=blend565(background.from[1],background.to[1],eased);
}

static void update_anim(float dt) {
  S.t += dt; const float t = S.t, en = S.energy;
  if (autoOn) {
    nextAuto -= dt; nextAutoFace -= dt; mood.remaining-=dt; mood.bigCooldown-=dt;
    // Finish the current gesture before changing emotional chapters.
    if(mood.remaining<=0 && act.id<0) {
      if(mood.id==M_RELAXED) {float r=rnd01(); enterMood(r<.45f?M_CHEERFUL:(r<.60f?M_GRUMPY:M_NEUTRAL));}
      else enterMood(mood.id==M_NEUTRAL?M_RELAXED:M_NEUTRAL);
    }
    if (act.id < 0 && nextAuto <= 0) {
      play(moodAction()); act.moodDriven=true;
      nextAuto=act.dur+(mood.id==M_CHEERFUL?rnd(7,14):rnd(10,22));
    }
    if (act.id < 0 && nextAutoFace <= 0) { setExpr(moodFace()); nextAutoFace = rnd(9,18); }
  }
  // idle base: breathing + drift
  float br = sinf(t * TAU / (3.6f / sqrtf(en)));
  Body g; memset(&g, 0, sizeof(g));
  g.spineSY = .014f * br; g.spineSX = .006f * br; g.headSY = -.004f * br;
  g.hipY = 2 + .8f * br + fbm(t * .25f, 1) * 1.5f; g.hipX = fbm(t * .18f, 2) * 3.5f;
  g.spineRot = fbm(t * .21f, 3) * 1.4f; g.headRot = fbm(t * .27f, 4) * 3 + .6f * br;
  g.yaw = fbm(t * .15f, 5) * .18f; g.pitch = fbm(t * .19f, 6) * .12f - .03f * br;
  g.hLx = fbm(t * .3f, 7) * 2; g.hRx = fbm(t * .3f, 8) * 2; g.hLr = 4 * br; g.hRr = -4 * br; g.hLy = -1.5f * br; g.hRy = -1.5f * br;
  // Finish the shake close-up with two playful head waggles, then let the curls settle.
  float waggle=(2.f-camera.shakeFocus)/1.2f;
  if(camera.shakeFocus>0 && waggle>0 && waggle<1) {
    float envelope=sinf(PIf*waggle); envelope*=envelope;
    g.headRot+=12*sinf(TAU*2*waggle)*envelope;
    g.pitch+=.20f*sinf(TAU*waggle)*envelope;
    if(!camera.waggleKick && waggle>.35f) {hairImpulse(1.1f,1);camera.waggleKick=true;}
  }
  float handOpen = 0, gx = 0, gy = 0; bool gazeOverride = false;
  if (act.id >= 0) {
    act.t += dt; float u = act.t / act.dur; const ActionDef& A = ACT[act.id];
    if (u >= 1) { if(act.moodDriven) nextAutoFace=0; act.id = -1; }
    else {
      Out o; memset(&o, 0, sizeof(o)); A.f(u, o);
      float* gp = arr(g); float* op = arr(o.b); for (int i = 0; i < NBODY; i++) gp[i] += op[i];
      handOpen = o.handOpen; if (o.hasGaze) { gx = o.gazeX; gy = o.gazeY; gazeOverride = true; }
      if (A.faces) { int idx = -1; for (int i = 0; i < A.nf; i++) if (u >= A.faces[i].t) idx = i; if (idx != act.faceIdx) { act.faceIdx = idx; int e=A.faces[idx].e; if(!act.moodDriven || moodAllowsFace(e)) setExpr(e); } }
    }
  }
  float* sp = arr(S.body); float* gp = arr(g);
  for (int k = 0; k < NBODY; k++) {
    if (k >= 20 && k <= 25) { sp[k] = gp[k]; continue; }   // absolute-angle blends + draw order flags: no smoothing
    sp[k] = crit(sp[k], gp[k], BODY_FAST[k] ? 22.f : 11.f, dt);
  }
  S.handOpen = crit(S.handOpen, handOpen, 14, dt);
  // gaze saccades
  S.gazeTimer -= dt;
  if (gazeOverride) { S.gazeGoal[0] = gx + fbm(t * 3, 9) * .3f; S.gazeGoal[1] = gy + fbm(t * 3, 10) * .3f; }
  else if (S.gazeTimer <= 0) { S.gazeGoal[0] = rnd(-2, 2); S.gazeGoal[1] = rnd(-1.6f, 1.4f); S.gazeTimer = rnd(.4f, 2.6f); if (rnd01() < .25f) S.nextBlink = fminf(S.nextBlink, .05f); }
  S.gaze[0] = crit(S.gaze[0], S.gazeGoal[0], 28, dt); S.gaze[1] = crit(S.gaze[1], S.gazeGoal[1], 28, dt);
  // blinks
  S.nextBlink -= dt;
  if (S.blinkOn && S.blinkT < 0 && S.nextBlink <= 0) { S.blinkT = 0; S.nextBlink = rnd01() < .14f ? .28f : rnd(1.8f, 5.5f); }
  if (S.blinkT >= 0) { S.blinkT += dt; float bt = S.blinkT; S.blink = bt < .07f ? bt / .07f : bt < .1f ? 1.f : fmaxf(0, 1 - (bt - .1f) / .11f); if (bt > .21f) { S.blinkT = -1; S.blink = 0; } }
  // micro expressions
  if (microOn) { nextMicro -= dt; if (nextMicro <= 0) { if(autoOn) {
      const int pleasant[]={0,1,2,4,5,8}; const int calm[]={1,2,4,5}; const int suspicious[]={1,2,3,7,9,11};
      const int* pool=mood.id==M_GRUMPY?suspicious:(mood.id==M_CHEERFUL?pleasant:calm);
      int count=mood.id==M_GRUMPY||mood.id==M_CHEERFUL?6:4;
      micro(pool[int(rnd01()*count)%count]); micAct[nMic-1].s*=.55f;
    } else micro(-1);
    nextMicro = rnd(3.5f, 8.f); } }
  memset(S.mic, 0, sizeof(S.mic));
  for (int i = nMic - 1; i >= 0; i--) {
    MicroActive& m = micAct[i]; m.t += dt; float u = m.t / m.d;
    if (u >= 1) { micAct[i] = micAct[--nMic]; continue; }
    float e = sstep(0, .18f, u) * (1 - sstep(.55f, 1, u)) * m.s;
    for (int k = 0; k < NF; k++) S.mic[k] += MIC[m.id].v[k] * e;
  }
  // talking
  float talkOpen = 0;
  if (S.talk) {
    S.talkT += dt * 7.5f; float n = (fbm(S.talkT, 11) + 1) / 2, syll = fabsf(sinf(S.talkT * 1.7f));
    talkOpen = clampf(n * 1.3f * syll, 0, 1);
    int want = talkOpen > .62f ? T_M_LAUGH : talkOpen > .38f ? T_M_O : talkOpen > .18f ? T_M_GRIN : EX[S.curExpr].mouth;
    S.mtimer += dt; if (want != S.mouthB && S.mtimer > .07f) { setMouth(want); S.mtimer = 0; }
    float stress = fmaxf(0, fbm(S.talkT * .23f, 12) - .25f) * 8;
    S.mic[FK_BL + B_RAISE] += stress; S.mic[FK_BR + B_RAISE] += stress * .8f; S.body.headRot += sinf(S.talkT * .5f) * .8f; S.body.pitch += stress * .02f;
  }
  for (int k = 0; k < NF; k++) S.face[k] = crit(S.face[k], S.fgoal[k] * S.intensity, 12, dt);
  S.mouthFade = fminf(1.f, S.mouthFade + dt / .09f);
  S.talkOpen = crit(S.talkOpen, talkOpen, 25, dt);

}

static void pose(float dt) {
  Body& b = S.body;
  bn[B_ROOT].ox = b.rootX; bn[B_ROOT].oy = b.rootY;
  bn[B_HIPS].ox = b.hipX; bn[B_HIPS].oy = b.hipY;
  bn[B_SPINE].rot = b.spineRot * DEG; bn[B_SPINE].sy = 1 + b.spineSY; bn[B_SPINE].sx = 1 + b.spineSX; bn[B_SPINE].sh = b.spineSh;
  bn[B_NECK].rot = b.neckRot * DEG;
  bn[B_HEAD].rot = b.headRot * DEG; bn[B_HEAD].sx = 1 + b.headSX; bn[B_HEAD].sy = 1 + b.headSY;
  for (int i : {B_ROOT, B_HIPS, B_SPINE, B_NECK, B_HEAD}) updBone(bn[i]);
  // arms
  for (int s = 0; s < 2; s++) {
    int up = s ? B_UPR : B_UPL, fo = s ? B_FOR : B_FOL, ha = s ? B_HAR : B_HAL;
    float hx = s ? b.hRx : b.hLx, hy = s ? b.hRy : b.hLy, hr = s ? b.hRr : b.hLr, ha_abs = s ? b.hRabs : b.hLabs, ha_w = s ? b.hRabsW : b.hLabsW;
    float Sx, Sy; mapply(bn[B_SPINE].world, bn[up].x, bn[up].y, Sx, Sy);
    float tx = Sx + (bn[ha].x - bn[up].x) + hx, ty = Sy + (bn[ha].y - bn[up].y) + hy;
    if (!S.hTinit[s]) { S.hT[s][0] = tx; S.hT[s][1] = ty; S.hTinit[s] = true; }
    float* cur = S.hT[s]; float* v = S.hV[s]; const float k = 260, c = 22;
    v[0] += ((tx - cur[0]) * k - v[0] * c) * dt; v[1] += ((ty - cur[1]) * k - v[1] * c) * dt;
    cur[0] += v[0] * dt; cur[1] += v[1] * dt;
    solveIK(up, fo, ha, cur[0], cur[1], s == 0 ? 1.f : -1.f);
    const V2& wr = s ? HR_WRIST : HL_WRIST; const V2& tp = s ? HR_TIP : HL_TIP;
    float restDir = atan2f(tp.y - wr.y, tp.x - wr.x);
    float rel = hr * DEG, ab = ha_abs * DEG - restDir - mang(bn[fo].world);
    bn[ha].rot = rel + wrapA(ab - rel) * clampf(ha_w, 0, 1); updBone(bn[ha]);
  }
  // legs
  for (int s = 0; s < 2; s++) {
    int th = s ? B_THR : B_THL, sh = s ? B_SHR : B_SHL, ft = s ? B_FTR : B_FTL;
    float fx = s ? b.fRx : b.fLx, fy = s ? b.fRy : b.fLy, fa = s ? b.fRa : b.fLa;
    float tx = bn[ft].x + fx + b.rootX, ty = bn[ft].y + fy + b.rootY * b.feetFollow;
    solveIK(th, sh, ft, tx, ty, s == 0 ? 1.f : -1.f);
    bn[ft].rot = fa * DEG - mang(bn[sh].world); updBone(bn[ft]);
  }
  // head kinematics -> hair
  float hpx, hpy; mapply(bn[B_HEAD].world, 250, 230, hpx, hpy); float ang = mang(bn[B_HEAD].world);
  if (!S.headInit) { S.headPx = hpx; S.headPy = hpy; S.headAng = ang; S.headInit = true; }
  float vx = (hpx - S.headPx) / dt, vy = (hpy - S.headPy) / dt;
  float ax = (vx - S.headVx) / dt, ay = (vy - S.headVy) / dt;
  S.headVx = vx; S.headVy = vy; S.headPx = hpx; S.headPy = hpy;
  float angVel = wrapA(ang - S.headAng) / dt; S.headAng = ang;
  if (!S.yawInit) { S.yawPrev = b.yaw; S.yawInit = true; }
  float yawV = (b.yaw - S.yawPrev) / dt; S.yawPrev = b.yaw;
  const int steps = 3; float h = dt / steps;
  for (Curl& c : curls) {
    for (int st = 0; st < steps; st++) {
      float wa = ang + c.th, dxw = c.dx * cosf(wa) - c.dy * sinf(wa), dyw = c.dx * sinf(wa) + c.dy * cosf(wa);
      float dxr = c.dx * cosf(ang) - c.dy * sinf(ang);
      const float G = 900;
      float Fx = -clampf(ax, -6000, 6000), Fy = -clampf(ay, -6000, 6000) + G;
      float tq = (dxw * Fy - dyw * Fx) - (dxr * G);
      float breeze = fbm(S.t * .7f, c.seed) * 18 - angVel * 2.2f - yawV * 3 * (c.dx < 0 ? -1.f : 1.f);
      float accel = tq * c.len * .0003f + breeze * .02f - c.k * c.th - c.c * c.vel;
      c.vel += accel * h; c.th += c.vel * h;
      if (fabsf(c.th) > .45f) { c.th = (c.th < 0 ? -1.f : 1.f) * (.45f + (fabsf(c.th) - .45f) * .5f); c.vel *= .6f; }
      c.th = clampf(c.th, -.6f, .6f);
    }
  }
}

void update(float dt) {
  dt = clampf(dt, 1.f / 240.f, 1.f / 20.f);
  update_anim(dt); updateBackground(dt); pose(dt); updateCamera(dt);
}

// ============================================================ meshes
struct Mesh {
  int nx = 0, ny = 0, n = 0, cnt = 0; float *rest = nullptr, *uv = nullptr, *w = nullptr, *pos = nullptr, *sv = nullptr; uint16_t* idx = nullptr;
  void build(float x, float y, float wd, float ht, int gx, int gy, float u0 = 0, float v0 = 0, float u1 = 1, float v1 = 1) {
    nx = gx; ny = gy; n = (gx + 1) * (gy + 1); cnt = gx * gy * 6;
    rest = new float[n * 2]; uv = new float[n * 2]; w = new float[n](); pos = new float[n * 2]; sv = new float[n * 4]; idx = new uint16_t[cnt];
    int k = 0;
    for (int j = 0; j <= gy; j++) for (int i = 0; i <= gx; i++) {
      float u = (float)i / gx, v = (float)j / gy;
      rest[k] = x + u * wd; rest[k + 1] = y + v * ht; uv[k] = lerpf(u0, u1, u); uv[k + 1] = lerpf(v0, v1, v); k += 2;
    }
    int m = 0;
    for (int j = 0; j < gy; j++) for (int i = 0; i < gx; i++) {
      int a = j * (gx + 1) + i, b = a + 1, c = a + gx + 1, d = c + 1;
      idx[m++] = a; idx[m++] = b; idx[m++] = c; idx[m++] = b; idx[m++] = d; idx[m++] = c;
    }
  }
  void buildPart(int tex, int gx, int gy) { const Rect& r = PART[tex]; build(r.x, r.y, r.w, r.h, gx, gy); }
  template <class Fn> void deform(Fn fn) { for (int k = 0; k < n; k++) { float ox, oy; fn(rest[2 * k], rest[2 * k + 1], w[k], ox, oy); pos[2 * k] = ox; pos[2 * k + 1] = oy; } }
  template <class Fn> void setWeights(Fn fn) { for (int k = 0; k < n; k++) w[k] = fn(rest[2 * k], rest[2 * k + 1]); }
  // draw with a fragment functor; vertex attribs prepared by caller via prep
  template <class F, class Prep> void draw(const F& frag, Prep prep) {
    float zx = S.zoom, cx = S.camX, cy = S.camY;
    for (int k = 0; k < n; k++) {
      sv[4 * k] = (pos[2 * k] - cx) * zx + 64.f; sv[4 * k + 1] = (pos[2 * k + 1] - cy) * zx + 64.f; prep(uv[2 * k], uv[2 * k + 1], sv[4 * k + 2], sv[4 * k + 3]);
    }
    for (int i = 0; i < cnt; i += 3) fillTri(frag, &sv[idx[i] * 4], &sv[idx[i + 1] * 4], &sv[idx[i + 2] * 4]);
  }
};

static Mesh mTorso, mPelvis, mArm[2], mHand[2], mWave, mLeg[2], mShoe[2], mHead, mEye[2], mBrow[2], mMouth[5], mCurl[11], mLid[2];
static const int MOUTH_TEX[5] = {T_M_SMILE, T_M_LAUGH, T_M_FLAT, T_M_O, T_M_GRIN};
static int mouthSlot(int tex) { for (int i = 0; i < 5; i++) if (MOUTH_TEX[i] == tex) return i; return 2; }

static const Tex* gSetA = TEX_A;
static const Tex* gSetB = TEX_B;
static const Tex* relocate(const Tex* src) {
  size_t npx = 0; for (int i = 0; i < T_COUNT; i++) npx += (size_t)src[i].w * src[i].h;
  uint16_t* px = (uint16_t*)fastAlloc(npx * 2); uint8_t* al = (uint8_t*)fastAlloc(npx);
  if (!px || !al) { free(px); free(al); return src; }        // out of RAM: keep reading from flash
  Tex* dst = new Tex[T_COUNT]; size_t o = 0;
  for (int i = 0; i < T_COUNT; i++) {
    size_t n = (size_t)src[i].w * src[i].h; memcpy(px + o, src[i].px, n * 2); memcpy(al + o, src[i].a, n);
    dst[i] = {src[i].w, src[i].h, px + o, al + o}; o += n;
  }
  return dst;
}
static const Tex* texset() { return S.zoom > .22f ? gSetA : gSetB; }
static void drawTex(Mesh& m, int tex, float alpha = 1.f) {
  if (alpha <= .004f) return;
  const Tex& t = texset()[tex]; TexFrag f{&t, (int)(clampf(alpha, 0, 1) * 255.f + .5f)};
  float tw = t.w, th = t.h;
  m.draw(f, [&](float u, float v, float& U, float& V) { U = u * tw - .5f; V = v * th - .5f; });
}

static float limbW(V2 j0, V2 j1, V2 j2, float soft, float x, float y) {
  float dx = j2.x - j0.x, dy = j2.y - j0.y, L = hypotf(dx, dy), ux = dx / L, uy = dy / L;
  return sstep(-soft, soft, (x - j1.x) * ux + (y - j1.y) * uy);
}

static const V2 EYE_C[2] = {EL_C, ER_C}; static const float EYE_R[2] = {EL_R, ER_R};
static const float* EYE_SKIN[2] = {EL_SKIN, ER_SKIN};
constexpr float LID_EXT = 1.2f;

void init(uint32_t seed) {
  camera=Camera{}; camera.rng=seed?seed:1;
  mood=MoodState{}; background=Background{}; background.rng=(seed^0xa341316cu)?(seed^0xa341316cu):1;
  rngS = seed ? seed : 1; buildTables();
#if PUP_ASSETS_IN_RAM
  gSetA = relocate(TEX_A); gSetB = relocate(TEX_B);
#endif
  mkBone(B_ROOT, -1, 250, 700); mkBone(B_HIPS, B_ROOT, 250, 545); mkBone(B_SPINE, B_HIPS, 250, 540); mkBone(B_NECK, B_SPINE, 250, 386); mkBone(B_HEAD, B_NECK, 250, 378);
  mkBone(B_UPL, B_SPINE, AL_SHOULDER.x, AL_SHOULDER.y); mkBone(B_FOL, B_UPL, AL_ELBOW.x, AL_ELBOW.y); mkBone(B_HAL, B_FOL, AL_WRIST.x, AL_WRIST.y);
  mkBone(B_UPR, B_SPINE, AR_SHOULDER.x, AR_SHOULDER.y); mkBone(B_FOR, B_UPR, AR_ELBOW.x, AR_ELBOW.y); mkBone(B_HAR, B_FOR, AR_WRIST.x, AR_WRIST.y);
  mkBone(B_THL, B_HIPS, LL_HIP.x, LL_HIP.y); mkBone(B_SHL, B_THL, LL_KNEE.x, LL_KNEE.y); mkBone(B_FTL, B_SHL, LL_ANKLE.x, LL_ANKLE.y);
  mkBone(B_THR, B_HIPS, LR_HIP.x, LR_HIP.y); mkBone(B_SHR, B_THR, LR_KNEE.x, LR_KNEE.y); mkBone(B_FTR, B_SHR, LR_ANKLE.x, LR_ANKLE.y);
  for (int i = 0; i < NBONE; i++) updBone(bn[i]);

  mTorso.buildPart(T_TORSO, 8, 10); mTorso.setWeights([](float, float y) { return sstep(538, 470, y); });
  mPelvis.buildPart(T_PELVIS, 2, 2);
  mArm[0].buildPart(T_ARM_L, 4, 8); mArm[0].setWeights([](float x, float y) { return limbW(AL_SHOULDER, AL_ELBOW, AL_WRIST, 13, x, y); });
  mArm[1].buildPart(T_ARM_R, 4, 8); mArm[1].setWeights([](float x, float y) { return limbW(AR_SHOULDER, AR_ELBOW, AR_WRIST, 13, x, y); });
  mHand[0].buildPart(T_HAND_L, 2, 3); mHand[1].buildPart(T_HAND_R, 2, 3); mWave.buildPart(T_HAND_WAVE, 3, 3);
  mLeg[0].buildPart(T_LEG_L, 4, 8); mLeg[0].setWeights([](float x, float y) { return limbW(LL_HIP, LL_KNEE, LL_ANKLE, 14, x, y); });
  mLeg[1].buildPart(T_LEG_R, 4, 8); mLeg[1].setWeights([](float x, float y) { return limbW(LR_HIP, LR_KNEE, LR_ANKLE, 14, x, y); });
  mShoe[0].buildPart(T_SHOE_L, 3, 2); mShoe[1].buildPart(T_SHOE_R, 3, 2);
  mHead.buildPart(T_HEAD, 14, 14);
  mEye[0].buildPart(T_EYE_L, 3, 3); mEye[1].buildPart(T_EYE_R, 3, 3);
  mBrow[0].buildPart(T_BROW_L, 8, 2); mBrow[1].buildPart(T_BROW_R, 8, 2);
  for (int i = 0; i < 5; i++) mMouth[i].buildPart(MOUTH_TEX[i], 6, 3);
  for (int e = 0; e < 2; e++) {
    float R = EYE_R[e] * 1.12f, ext = LID_EXT;
    mLid[e].build(EYE_C[e].x - R * ext, EYE_C[e].y - R * ext, 2 * R * ext, 2 * R * ext, 4, 4, -ext, -ext, ext, ext);
  }
  for (int i = 0; i < 11; i++) {
    const Rect& r = PART[T_CURL0 + i]; mCurl[i].buildPart(T_CURL0 + i, 4, 4);
    Curl& c = curls[i]; c.rx = CURL_ROOT[i].x; c.ry = CURL_ROOT[i].y;
    float far = 1; for (int k = 0; k < mCurl[i].n; k++) far = fmaxf(far, hypotf(mCurl[i].rest[2 * k] - c.rx, mCurl[i].rest[2 * k + 1] - c.ry));
    float cx = r.x + r.w / 2 - c.rx, cy = r.y + r.h / 2 - c.ry, L = hypotf(cx, cy); if (L < 1e-3f) L = 1;
    c.dx = cx / L; c.dy = cy / L; c.len = L; c.th = 0; c.vel = 0; c.seed = i * 7 + 1;
    float size = sqrtf(r.w * r.h); c.k = 170 - size * .9f; c.c = 7 + size * .02f;
    float rx = c.rx, ry = c.ry; mCurl[i].setWeights([=](float x, float y) { return powf(sstep(0, far, hypotf(x - rx, y - ry)), 1.25f); });
  }
  memset(&S.body, 0, sizeof(S.body)); memset(&S.goal, 0, sizeof(S.goal)); memset(S.face, 0, sizeof(S.face)); memset(S.fgoal, 0, sizeof(S.fgoal)); memset(S.mic, 0, sizeof(S.mic));
  bgTop = 0xCE59; bgBot = 0xA4F4;  // soft cool greys (RGB565)
  setExpr(E_NEUTRAL); for (int i = 0; i < NF; i++) S.face[i] = S.fgoal[i];
}

// ============================================================ head warp helpers
static const float HC_X = 247, HC_Y = 248, HR_X = 196, HR_Y = 182;
static inline void headWarp(float x, float y, float depth, float& ox, float& oy) {
  const Body& b = S.body;
  float nx = (x - HC_X) / HR_X, ny = (y - HC_Y) / HR_Y, f = fmaxf(0.f, 1 - nx * nx - ny * ny);
  ox = x + b.yaw * 16 * f * depth; oy = y + b.pitch * 12 * f * depth;
}
static inline void headXf(float x, float y, float depth, float& ox, float& oy) { float wx, wy; headWarp(x, y, depth, wx, wy); mapply(bn[B_HEAD].world, wx, wy, ox, oy); }

// Camera framing follows posed anatomy, so moving details stay in the shot.
static void updateCamera(float dt) {
  camera.shakeFocus=fmaxf(0,camera.shakeFocus-dt);
  camera.age+=dt; camera.remaining-=dt; camera.cooldown-=dt; camera.detailCooldown-=dt;
  camera.manual=fmaxf(0,camera.manual-dt);
  bool strong=S.curExpr==E_JOY || S.curExpr==E_SURPRISED || S.curExpr==E_ANGRY ||
    S.curExpr==E_SAD || S.curExpr==E_SCARED || S.curExpr==E_YAWN;
  bool changed=S.curExpr!=camera.lastExpr; camera.lastExpr=S.curExpr;
  if(camera.automatic && camera.manual<=0) {
    if(changed && strong && camera.age>2.8f && camera.cooldown<=0 && cameraRandom()<.85f) {
      chooseShot(C_FACE,3.8f+cameraRandom()*2); camera.cooldown=7;
    } else if(camera.remaining<=0) {
      int shot=C_WIDE; float hold=6+cameraRandom()*5;
      if(camera.shot==C_WIDE) {
        float r=cameraRandom();
        if(strong || S.talk) {shot=C_FACE; hold=4+cameraRandom()*2;}
        else if(camera.detailCooldown<=0 && r<.08f) {
          // Rare inserts, separated by at least a minute of regular framing.
          if(act.id==A_WAVE) shot=C_HAND;
          else if(act.id==A_TAP || act.id==A_DANCE) shot=C_FEET;
          else {
            const int details[]={C_HAIR,C_HAND,C_FEET,C_MOUTH,C_EYE,C_CURL};
            shot=details[int(cameraRandom()*6)%6];
          }
          hold=3.0f+cameraRandom();
        } else if(r<(act.id<0?.30f:.60f)) {
          shot=C_FACE; hold=4+cameraRandom()*2;
        }
      }
      chooseShot(shot,hold);
    }
  }
  float x=250,y=358,z=.168f; int side=camera.side;
  switch(camera.shot) {
    case C_FACE: headXf(247,248,1,x,y); z=.29f; break;
    case C_HAIR: headXf(247,130,1,x,y); z=.34f; break;
    case C_HAND: {
      // Wave action uses the special left waving-hand artwork.
      if(act.id==A_WAVE) side=0;
      const Rect& r=PART[side?T_HAND_R:T_HAND_L];
      mapply(bn[side?B_HAR:B_HAL].world,r.x+r.w*.5f,r.y+r.h*.5f,x,y);
      if(!side && S.handOpen>.5f) {
        const Rect& w=PART[T_HAND_WAVE];
        float a=atan2f(HL_TIP.y-HL_WRIST.y,HL_TIP.x-HL_WRIST.x)-atan2f(HW_TIP.y-HW_WRIST.y,HW_TIP.x-HW_WRIST.x);
        float dx=w.x+w.w*.5f-HW_WRIST.x,dy=w.y+w.h*.5f-HW_WRIST.y;
        mapply(bn[B_HAL].world,HL_WRIST.x+dx*cosf(a)-dy*sinf(a),HL_WRIST.y+dx*sinf(a)+dy*cosf(a),x,y);
      }
      z=.65f; break;
    }
    case C_FEET: {
      const Rect& r=PART[side?T_SHOE_R:T_SHOE_L];
      mapply(bn[side?B_FTR:B_FTL].world,r.x+r.w*.5f,r.y+r.h*.5f,x,y);
      z=.57f; break;
    }
    case C_MOUTH: headXf(247,343+S.face[FK_MOFFY],1.12f,x,y); z=.68f; break;
    case C_EYE: {
      const V2& e=side?ER_C:EL_C;
      headXf(e.x+S.gaze[0],e.y+S.gaze[1],1.15f,x,y); z=.64f; break;
    }
    case C_CURL: {
      const Curl& c=curls[camera.curl]; const Rect& r=PART[T_CURL0+camera.curl];
      float dx=r.x+r.w*.5f-c.rx,dy=r.y+r.h*.5f-c.ry,a=c.th*.6f;
      headXf(c.rx+dx*cosf(a)-dy*sinf(a),c.ry+dx*sinf(a)+dy*cosf(a),1,x,y);
      z=clampf(82/fmaxf(r.w,r.h),.42f,.78f); break;
    }
  }
  S.camXGoal=x; S.camYGoal=y; S.zoomGoal=z;
  // Gentle pan and logarithmic zoom give push-ins and pull-backs the same cadence.
  float panSpeed=camera.shakeFocus>0?8.f:3.2f, zoomSpeed=camera.shakeFocus>0?7.f:2.8f;
  S.camX=crit(S.camX,x,panSpeed,dt); S.camY=crit(S.camY,y,panSpeed,dt);
  S.zoom=expf(crit(logf(S.zoom),logf(z),zoomSpeed,dt));
}

static void browDeform(int side, float x, float y, float& ox, float& oy) {
  const V2& pv = side ? BR_PIVOT : BL_PIVOT; const Rect& r = PART[side ? T_BROW_R : T_BROW_L];
  float cx = pv.x, cy = pv.y, hl = r.w / 2; int base = side ? FK_BR : FK_BL;
  auto k = [&](int n) { return S.face[base + n] + S.mic[base + n]; };
  float inner = side ? -1.f : 1.f, u = (x - cx) / hl, v = y - cy, s = u * inner, sp = fmaxf(0.f, s);
  float stretch = 1 + k(B_STRETCH), thick = 1 + k(B_THICK), twist = k(B_TWIST);
  float wig = S.talk ? sinf(S.talkT * 1.3f + u * 2) * .4f : 0.f;
  float dy = -k(B_RAISE) - k(B_TILT) * s * 9 - k(B_ARCH) * (1 - u * u) * 9 - k(B_INNER) * powf(sp, 1.6f) * 9 + wig;
  ox = cx + u * hl * stretch + k(B_SQUEEZE) * inner * (.35f + .65f * sp);
  float tf = thick * (1 + twist * s * .45f);
  oy = cy + v * tf + dy + v * twist * u * .25f;
}

// ============================================================ lids (procedural)
struct LidFrag {
  float up, low, tiltU, tiltL, arch; float cx, cy, R; const Tex* head; const Rect* hr; int skin[3];
  static float ss(float a, float b, float x) { float t = clampf((x - a) / (b - a), 0.f, 1.f); return t * t * (3 - 2 * t); }
  inline void operator()(uint16_t* d, float u, float v) const {
    float r = sqrtf(u * u + v * v); float inside = 1 - ss(1.02f, 1.13f, r);
    if (inside <= 0) return;
    float eU = -1.2f + 1.95f * up + tiltU * u + .16f * up * (1 - u * u);
    float eL = fminf(1.2f - 2.2f * low - arch * (1 - u * u) + tiltL * u, 1.2f - .5f * up + .12f * up * (1 - u * u));
    const float aa = .03f;
    float lidU = 1 - ss(eU - aa, eU + aa, v), lidL = ss(eL - aa, eL + aa, v);
    float gap = eL - eU, open = ss(-.01f, .05f, gap);
    float lid = fmaxf(fmaxf(lidU, lidL), 1 - open);
    float a = lid * inside; if (a < .01f) return;
    // skin colour from the baked head texture at this spot
    float rx = cx + u * R, ry = cy + v * R;
    float fu = (rx - hr->x) / hr->w * head->w - .5f, fv = (ry - hr->y) / hr->h * head->h - .5f;
    int sr, sg, sb, sa; sampleBilinear(*head, fu, fv, sr, sg, sb, sa);
    float cr, cg, cb;
    if (sa > 8) { cr = sr * 255.f / sa; cg = sg * 255.f / sa; cb = sb * 255.f / sa; } else { cr = skin[0]; cg = skin[1]; cb = skin[2]; }
    cr = fminf(cr, 31.f); cg = fminf(cg, 63.f); cb = fminf(cb, 31.f);
    float shade = 1 - .16f * (1 - ss(0, .3f, eU - v)) * lidU * open; cr *= shade; cg *= shade; cb *= shade;
    float lu = (1 - ss(.025f, .08f, fabsf(v - eU + .025f))) * ss(.06f, .3f, up) * open;
    float ls = (1 - ss(.022f, .075f, fabsf(v - eL))) * fmaxf(1 - open, .75f * ss(.12f, .45f, low));
    float lash = clampf(fmaxf(lu, ls), 0, 1) * (1 - ss(.9f, 1.02f, r));
    cr = lerpf(cr, 4.f, lash); cg = lerpf(cg, 6.f, lash); cb = lerpf(cb, 2.f, lash);   // dark brown lash line
    blendColor(d, (int)cr, (int)cg, (int)cb, (int)(a * 255.f));
  }
};

// ============================================================ render
static void fillBackground() {
  for (int y = 0; y < SH; y++) {
    float t = y / (float)(SH - 1);
    int r1 = bgTop >> 11, g1 = (bgTop >> 5) & 63, b1 = bgTop & 31, r2 = bgBot >> 11, g2 = (bgBot >> 5) & 63, b2 = bgBot & 31;
    uint16_t c = (uint16_t)(((int)lerpf(r1, r2, t) << 11) | ((int)lerpf(g1, g2, t) << 5) | (int)lerpf(b1, b2, t));
    uint16_t* row = g_fb + y * SW; for (int x = 0; x < SW; x++) row[x] = c;
  }
}
static void drawShadow() {
  const Body& b = S.body; float lift = clampf(-b.rootY / 100.f, 0, 1), sxs = 1 - .35f * lift, gain = .85f - .45f * lift;
  float cx = ((248 + b.rootX + b.hipX * .5f) - S.camX) * S.zoom + 64.f, cy = (700 - S.camY) * S.zoom + 64.f;
  float rx = 150 * sxs * S.zoom, ry = 22 * sxs * S.zoom;
  int x0 = (int)fmaxf(0, cx - rx), x1 = (int)fminf(SW - 1, cx + rx), y0 = (int)fmaxf(0, cy - ry), y1 = (int)fminf(SH - 1, cy + ry);
  for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) {
    float dx = (x + .5f - cx) / rx, dy = (y + .5f - cy) / ry, d = sqrtf(dx * dx + dy * dy);
    if (d >= 1) continue;
    float a = d < .55f ? lerpf(.55f, .22f, d / .55f) : lerpf(.22f, 0.f, (d - .55f) / .45f);
    a *= gain; uint16_t v = g_fb[y * SW + x]; int ia = (int)((1 - a) * 256);
    g_fb[y * SW + x] = (uint16_t)(((((v >> 11) * ia) >> 8) << 11) | (((((v >> 5) & 63) * ia) >> 8) << 5) | (((v & 31) * ia) >> 8));
  }
}

static void drawArm(int s) {
  Body& b = S.body; const Tex* ts = texset();
  (void)ts;
  int up = s ? B_UPR : B_UPL, fo = s ? B_FOR : B_FOL, ha = s ? B_HAR : B_HAL;
  float op = s ? 0.f : S.handOpen;
  mHand[s].deform([&](float x, float y, float, float& ox, float& oy) { mapply(bn[ha].world, x, y, ox, oy); });
  drawTex(mHand[s], s ? T_HAND_R : T_HAND_L, 1 - op);
  if (!s && op > .01f) {
    float a0 = atan2f(HW_TIP.y - HW_WRIST.y, HW_TIP.x - HW_WRIST.x), a1 = atan2f(HL_TIP.y - HL_WRIST.y, HL_TIP.x - HL_WRIST.x);
    float r = a1 - a0, c = cosf(r), sn = sinf(r);
    mWave.deform([&](float x, float y, float, float& ox, float& oy) {
      float dx = x - HW_WRIST.x, dy = y - HW_WRIST.y; mapply(bn[B_HAL].world, HL_WRIST.x + dx * c - dy * sn, HL_WRIST.y + dx * sn + dy * c, ox, oy);
    });
    drawTex(mWave, T_HAND_WAVE, op);
  }
  mArm[s].deform([&](float x, float y, float w, float& ox, float& oy) {
    float ax, ay, bx, by; mapply(bn[up].world, x, y, ax, ay); mapply(bn[fo].world, x, y, bx, by); ox = lerpf(ax, bx, w); oy = lerpf(ay, by, w);
  });
  drawTex(mArm[s], s ? T_ARM_R : T_ARM_L);
  (void)b;
}

void render(uint16_t* fb) {
  g_fb = fb; Body& b = S.body; const float* F = S.face; const float* m = S.mic;
  fillBackground(); drawShadow();
  for (int s = 0; s < 2; s++) if ((s ? b.frontR : b.frontL) < .5f) drawArm(s);
  mPelvis.deform([](float x, float y, float, float& ox, float& oy) { mapply(bn[B_HIPS].world, x, y, ox, oy); }); drawTex(mPelvis, T_PELVIS);
  for (int s = 0; s < 2; s++) { mShoe[s].deform([s](float x, float y, float, float& ox, float& oy) { mapply(bn[s ? B_FTR : B_FTL].world, x, y, ox, oy); }); drawTex(mShoe[s], s ? T_SHOE_R : T_SHOE_L); }
  for (int s = 0; s < 2; s++) {
    int a = s ? B_THR : B_THL, c = s ? B_SHR : B_SHL;
    mLeg[s].deform([a, c](float x, float y, float w, float& ox, float& oy) { float ax, ay, bx, by; mapply(bn[a].world, x, y, ax, ay); mapply(bn[c].world, x, y, bx, by); ox = lerpf(ax, bx, w); oy = lerpf(ay, by, w); });
    drawTex(mLeg[s], s ? T_LEG_R : T_LEG_L);
  }
  mTorso.deform([](float x, float y, float w, float& ox, float& oy) { float ax, ay, bx, by; mapply(bn[B_HIPS].world, x, y, ax, ay); mapply(bn[B_SPINE].world, x, y, bx, by); ox = lerpf(ax, bx, w); oy = lerpf(ay, by, w); });
  drawTex(mTorso, T_TORSO);
  for (int s = 0; s < 2; s++) if ((s ? b.frontR : b.frontL) >= .5f) drawArm(s);
  // head
  mHead.deform([](float x, float y, float, float& ox, float& oy) { headXf(x, y, 1, ox, oy); }); drawTex(mHead, T_HEAD);
  // eyes + lids
  float es = 1 + F[FK_EYESCALE] + m[FK_EYESCALE];
  for (int s = 0; s < 2; s++) {
    float cx = EYE_C[s].x, cy = EYE_C[s].y, gx = S.gaze[0] + b.yaw * 1.2f, gy = S.gaze[1] + b.pitch;
    mEye[s].deform([=](float x, float y, float, float& ox, float& oy) { headXf(cx + (x - cx) * es + gx, cy + (y - cy) * es + gy, 1.15f, ox, oy); });
    drawTex(mEye[s], s ? T_EYE_R : T_EYE_L);
    mLid[s].deform([](float x, float y, float, float& ox, float& oy) { headXf(x, y, 1.15f, ox, oy); });
    float inner = s ? -1.f : 1.f; int ku = s ? FK_UPR : FK_UPL, kl = s ? FK_LOWR : FK_LOWL;
    float up = clampf(F[ku] + m[ku], -.2f, 1.f), low = clampf(F[kl] + m[kl], 0.f, 1.f);
    up = up + (1 - up) * S.blink; low = low * (1 - S.blink * .5f);
    float tilt = (F[FK_LIDTILT] + m[FK_LIDTILT]) * inner * .5f;
    LidFrag lf; lf.up = fmaxf(0.f, up); lf.low = low; lf.tiltU = -tilt; lf.tiltL = 0; lf.arch = .5f * low + (F[FK_ARCH] + m[FK_ARCH]) * .3f;
    lf.cx = cx; lf.cy = cy; lf.R = EYE_R[s] * 1.12f; const Tex* ts = texset(); lf.head = &ts[T_HEAD]; lf.hr = &PART[T_HEAD];
    for (int i = 0; i < 3; i++) lf.skin[i] = (int)(EYE_SKIN[s][i] / 255.f * (i == 1 ? 63.f : 31.f));
#ifndef NO_LID
    mLid[s].draw(lf, [](float u, float v, float& U, float& V) { U = u; V = v; });
#endif
  }
  // brows
  for (int s = 0; s < 2; s++) {
    mBrow[s].deform([s](float x, float y, float, float& ox, float& oy) { float bx, by; browDeform(s, x, y, bx, by); headXf(bx, by, 1.1f, ox, oy); });
    drawTex(mBrow[s], s ? T_BROW_R : T_BROW_L);
  }
  // mouth (crossfade)
  const float MAx = 247, MAy = 343;
  float mo = S.talkOpen, open = 1 + F[FK_MOPEN] + m[FK_MOPEN] + mo * .5f, wid = 1 + F[FK_MWIDTH] + m[FK_MWIDTH] - mo * .08f;
  float smile = F[FK_MSMILE] + m[FK_MSMILE], asym = F[FK_MASYM] + m[FK_MASYM], oy = F[FK_MOFFY] + m[FK_MOFFY];
  auto drawM = [&](int tex, float a) {
    int sl = mouthSlot(tex); float hw = PART[tex].w / 2;
    mMouth[sl].deform([&](float x, float y, float, float& ox, float& oy2) {
      float un = x / hw; headXf(MAx + x * wid, MAy + oy + y * open - smile * 9 * (un * un - .35f) - asym * 6 * un, 1.12f, ox, oy2);
    });
    drawTex(mMouth[sl], tex, a);
  };
  if (S.mouthFade < 1) drawM(S.mouthA, 1 - S.mouthFade);
  drawM(S.mouthB, S.mouthFade);
  // hair curls
  for (int i = 0; i < 11; i++) {
    const Curl& c = curls[i]; float th = c.th, rx = c.rx, ry = c.ry;
    mCurl[i].deform([=](float x, float y, float w, float& ox, float& oy) {
      float a = th * w, cs = cosf(a), sn = sinf(a), dx = x - rx, dy = y - ry; headXf(rx + dx * cs - dy * sn, ry + dx * sn + dy * cs, 1, ox, oy);
    });
    drawTex(mCurl[i], T_CURL0 + i);
  }
}

}  // namespace pup
