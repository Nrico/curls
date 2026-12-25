// Tiny software rasterizer: textured, alpha-blended triangles into a 128x128 RGB565 framebuffer.
// Fixed-point (1/16 px) edge functions with a top-left rule, so adjacent triangles never double-blend
// along shared edges (important because every layer is alpha blended).
#pragma once
#include <stdint.h>
#include <math.h>
#include "rig_data.h"

namespace pup {

constexpr int SW = 128, SH = 128;
extern uint16_t* g_fb;                       // current render target
#ifdef PUP_STATS
extern unsigned long g_stat_tris, g_stat_frags;
#endif

// ---- bilinear sample of a premultiplied RGB565 + A8 texture; (fu,fv) in texel units, centre of texel = integer
static inline void sampleBilinear(const Tex& t, float fu, float fv, int& r, int& g, int& b, int& a) {
  int ix = (int)floorf(fu), iy = (int)floorf(fv);
  int wx = (int)((fu - ix) * 256.f), wy = (int)((fv - iy) * 256.f);
  int x0 = ix < 0 ? 0 : (ix >= t.w ? t.w - 1 : ix), x1 = ix + 1 < 0 ? 0 : (ix + 1 >= t.w ? t.w - 1 : ix + 1);
  int y0 = iy < 0 ? 0 : (iy >= t.h ? t.h - 1 : iy), y1 = iy + 1 < 0 ? 0 : (iy + 1 >= t.h ? t.h - 1 : iy + 1);
  int i00 = y0 * t.w + x0, i10 = y0 * t.w + x1, i01 = y1 * t.w + x0, i11 = y1 * t.w + x1;
  int a00 = t.a[i00], a10 = t.a[i10], a01 = t.a[i01], a11 = t.a[i11];
  int w00 = (256 - wx) * (256 - wy), w10 = wx * (256 - wy), w01 = (256 - wx) * wy, w11 = wx * wy;
  a = (a00 * w00 + a10 * w10 + a01 * w01 + a11 * w11) >> 16;
  if (!a) { r = g = b = 0; return; }
  uint16_t p00 = t.px[i00], p10 = t.px[i10], p01 = t.px[i01], p11 = t.px[i11];
  r = (((p00 >> 11) * w00) + ((p10 >> 11) * w10) + ((p01 >> 11) * w01) + ((p11 >> 11) * w11)) >> 16;
  g = ((((p00 >> 5) & 63) * w00) + (((p10 >> 5) & 63) * w10) + (((p01 >> 5) & 63) * w01) + (((p11 >> 5) & 63) * w11)) >> 16;
  b = (((p00 & 31) * w00) + ((p10 & 31) * w10) + ((p01 & 31) * w01) + ((p11 & 31) * w11)) >> 16;
}

// premultiplied source over destination (channels in 5/6/5 range, a in 0..255)
static inline void blendPremul(uint16_t* d, int sr, int sg, int sb, int sa) {
  uint16_t dv = *d; int ia = 255 - sa;
  int r = sr + ((((dv >> 11) * ia) * 257 + 32768) >> 16);      // +32768 = round to nearest (avoids dark fringes)
  int g = sg + (((((dv >> 5) & 63) * ia) * 257 + 32768) >> 16);
  int b = sb + ((((dv & 31) * ia) * 257 + 32768) >> 16);
  if (r > 31) r = 31;
  if (g > 63) g = 63;
  if (b > 31) b = 31;
  *d = (uint16_t)((r << 11) | (g << 5) | b);
}
// straight colour (5/6/5 channels) with alpha 0..255
static inline void blendColor(uint16_t* d, int cr, int cg, int cb, int a) {
  uint16_t dv = *d; int ia = 255 - a;
  int r = ((cr * a + (dv >> 11) * ia) * 257 + 32768) >> 16;
  int g = ((cg * a + ((dv >> 5) & 63) * ia) * 257 + 32768) >> 16;
  int b = ((cb * a + (dv & 31) * ia) * 257 + 32768) >> 16;
  *d = (uint16_t)((r << 11) | (g << 5) | b);
}

// vertex = {x, y, u, v}; the fragment functor receives (dst pointer, u, v) for every covered pixel
template <class F>
static void fillTri(const F& frag, const float* P0, const float* P1, const float* P2) {
  float x0 = P0[0], y0 = P0[1], x1 = P1[0], y1 = P1[1], x2 = P2[0], y2 = P2[1];
  const float LIM = 800.f;
  if (fabsf(x0) > LIM || fabsf(y0) > LIM || fabsf(x1) > LIM || fabsf(y1) > LIM || fabsf(x2) > LIM || fabsf(y2) > LIM) return;
  int X0 = (int)floorf(x0 * 16.f + .5f), Y0 = (int)floorf(y0 * 16.f + .5f);
  int X1 = (int)floorf(x1 * 16.f + .5f), Y1 = (int)floorf(y1 * 16.f + .5f);
  int X2 = (int)floorf(x2 * 16.f + .5f), Y2 = (int)floorf(y2 * 16.f + .5f);
  int64_t area = (int64_t)(X1 - X0) * (Y2 - Y0) - (int64_t)(Y1 - Y0) * (X2 - X0);
  if (area == 0) return;
#ifdef PUP_STATS
  g_stat_tris++;
#endif
  float u0 = P0[2], v0 = P0[3], u1 = P1[2], v1 = P1[3], u2 = P2[2], v2 = P2[3];
  if (area < 0) {  // make orientation positive
    int t; float f;
    t = X1; X1 = X2; X2 = t; t = Y1; Y1 = Y2; Y2 = t;
    f = u1; u1 = u2; u2 = f; f = v1; v1 = v2; v2 = f; area = -area;
  }
  int minx = (X0 < X1 ? (X0 < X2 ? X0 : X2) : (X1 < X2 ? X1 : X2)) >> 4;
  int maxx = ((X0 > X1 ? (X0 > X2 ? X0 : X2) : (X1 > X2 ? X1 : X2)) + 15) >> 4;
  int miny = (Y0 < Y1 ? (Y0 < Y2 ? Y0 : Y2) : (Y1 < Y2 ? Y1 : Y2)) >> 4;
  int maxy = ((Y0 > Y1 ? (Y0 > Y2 ? Y0 : Y2) : (Y1 > Y2 ? Y1 : Y2)) + 15) >> 4;
  if (minx < 0) minx = 0;
  if (miny < 0) miny = 0;
  if (maxx > SW - 1) maxx = SW - 1;
  if (maxy > SH - 1) maxy = SH - 1;
  if (minx > maxx || miny > maxy) return;
  // edge functions: w0 = edge(v1,v2), w1 = edge(v2,v0), w2 = edge(v0,v1)
  int A0 = Y1 - Y2, B0 = X2 - X1, A1 = Y2 - Y0, B1 = X0 - X2, A2 = Y0 - Y1, B2 = X1 - X0;
  auto tl = [](int dx, int dy) { return (dy < 0) || (dy == 0 && dx > 0); };   // consistent tie-break
  int bias0 = tl(X2 - X1, Y2 - Y1) ? 0 : -1, bias1 = tl(X0 - X2, Y0 - Y2) ? 0 : -1, bias2 = tl(X1 - X0, Y1 - Y0) ? 0 : -1;
  int px = minx * 16 + 8, py = miny * 16 + 8;
  int w0r = (int)((int64_t)A0 * (px - X1) + (int64_t)B0 * (py - Y1)) + bias0;
  int w1r = (int)((int64_t)A1 * (px - X2) + (int64_t)B1 * (py - Y2)) + bias1;
  int w2r = (int)((int64_t)A2 * (px - X0) + (int64_t)B2 * (py - Y0)) + bias2;
  // attribute planes
  float fx0 = X0 * (1.f / 16.f), fy0 = Y0 * (1.f / 16.f), fx1 = X1 * (1.f / 16.f), fy1 = Y1 * (1.f / 16.f), fx2 = X2 * (1.f / 16.f), fy2 = Y2 * (1.f / 16.f);
  float inv = 256.f / (float)area;
  float dudx = ((u1 - u0) * (fy2 - fy0) - (u2 - u0) * (fy1 - fy0)) * inv, dudy = ((u2 - u0) * (fx1 - fx0) - (u1 - u0) * (fx2 - fx0)) * inv;
  float dvdx = ((v1 - v0) * (fy2 - fy0) - (v2 - v0) * (fy1 - fy0)) * inv, dvdy = ((v2 - v0) * (fx1 - fx0) - (v1 - v0) * (fx2 - fx0)) * inv;
  float ub = u0 + dudx * (minx + .5f - fx0) + dudy * (miny + .5f - fy0);
  float vb = v0 + dvdx * (minx + .5f - fx0) + dvdy * (miny + .5f - fy0);
  const int sA0 = A0 * 16, sB0 = B0 * 16, sA1 = A1 * 16, sB1 = B1 * 16, sA2 = A2 * 16, sB2 = B2 * 16;
  for (int y = miny; y <= maxy; y++) {
    int w0 = w0r, w1 = w1r, w2 = w2r; float u = ub, v = vb;
    uint16_t* row = g_fb + y * SW;
    for (int x = minx; x <= maxx; x++) {
      if ((w0 | w1 | w2) >= 0) {
#ifdef PUP_STATS
        g_stat_frags++;
#endif
        frag(row + x, u, v);
      }
      w0 += sA0; w1 += sA1; w2 += sA2; u += dudx; v += dvdx;
    }
    w0r += sB0; w1r += sB1; w2r += sB2; ub += dudy; vb += dvdy;
  }
}

// ---- fragment functors
struct TexFrag {
  const Tex* t; int gain;  // gain 0..255
  inline void operator()(uint16_t* d, float u, float v) const {
    int r, g, b, a; sampleBilinear(*t, u, v, r, g, b, a);
    if (!a) return;
    if (gain < 255) { r = r * gain / 255; g = g * gain / 255; b = b * gain / 255; a = a * gain / 255; }
    blendPremul(d, r, g, b, a);
  }
};

}  // namespace pup
