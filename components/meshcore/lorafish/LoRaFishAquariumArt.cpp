// =============================================================================
// LoRaFishAquariumArt.cpp -- see LoRaFishAquariumArt.h.
//
// A 2D side view of DrToxic's LoRagotchi-Aquarium (MIT, see lorafish/NOTICE.md):
//   - animals: tank/art.py fish_model (the original fish), tank/water_art.py
//     creature_model (IDs 1-13), tank/anglerfish.py (ID 14), with their
//     tail, fin, tentacle and lure movement (animate_water, anglerfish.animate);
//   - scenery: tank/reef_art.py "Tidal Garden" (rocks, plate coral, sea fans,
//     tube sponges, seagrass, rubble), art.py sand and caustics, the soft
//     water light bands of water_motion.py, and the theme's water colours.
// The Aquarium builds 3D meshes; here each part is drawn from the side
// (x along the body, z up) as shaded ellipses and filled polygons.
// =============================================================================
#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "esp_heap_caps.h"
#include "LoRaFishAquariumArt.h"

namespace LoRaFishAquariumArt {

// ---- Colour ------------------------------------------------------------------
struct RGB { float r, g, b; };
static inline RGB unpack(uint16_t c) {
  return { ((c >> 11) & 31) / 31.0f, ((c >> 5) & 63) / 63.0f, (c & 31) / 31.0f };
}
static inline uint16_t pack(float r, float g, float b) {
  int R = (int)(r * 31.0f + 0.5f), G = (int)(g * 63.0f + 0.5f), B = (int)(b * 31.0f + 0.5f);
  R = R < 0 ? 0 : (R > 31 ? 31 : R);
  G = G < 0 ? 0 : (G > 63 ? 63 : G);
  B = B < 0 ? 0 : (B > 31 ? 31 : B);
  return (uint16_t)((R << 11) | (G << 5) | B);
}
static inline uint16_t pack(const RGB& c) { return pack(c.r, c.g, c.b); }
static inline RGB mul(const RGB& c, float k) { return { c.r * k, c.g * k, c.b * k }; }
static inline RGB mix(const RGB& a, const RGB& b, float t) {
  return { a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t };
}
static inline uint16_t blend565(uint16_t dst, const RGB& src, float a) {
  if (a >= 0.999f) return pack(src);
  const RGB d = unpack(dst);
  return pack(d.r + (src.r - d.r) * a, d.g + (src.g - d.g) * a, d.b + (src.b - d.b) * a);
}

// ---- A drawing target: an RGB565 buffer with a clip rectangle -----------------
struct Target {
  uint16_t* buf; int stride;
  int cx0, cy0, cx1, cy1;   // clip, half-open
  uint8_t* alpha;           // optional coverage plane (front scenery layer)
};
static inline void plot(Target& t, int x, int y, const RGB& c, float a) {
  if (x < t.cx0 || y < t.cy0 || x >= t.cx1 || y >= t.cy1 || a <= 0.004f) return;
  uint16_t& p = t.buf[y * t.stride + x];
  p = blend565(p, c, a);
  if (t.alpha) {
    uint8_t& q = t.alpha[y * t.stride + x];
    const int na = q + (int)(a * (255 - q));
    q = (uint8_t)(na > 255 ? 255 : na);
  }
}

// ---- Shapes -------------------------------------------------------------------
// Shaded ellipse. shade(nx, nup, q) returns the colour at a point: nx, nup are
// the normalised position (-1..1, up positive), q the distance from the centre.
template <class Shade>
static void ellipse(Target& t, float cx, float cy, float rx, float ry, float alpha, Shade shade) {
  if (rx < 0.3f || ry < 0.3f) return;
  const int x0 = (int)floorf(cx - rx - 1), x1 = (int)ceilf(cx + rx + 1);
  const int y0 = (int)floorf(cy - ry - 1), y1 = (int)ceilf(cy + ry + 1);
  const float edge = (rx < ry ? rx : ry);
  for (int y = y0; y <= y1; ++y) {
    if (y < t.cy0 || y >= t.cy1) continue;
    const float dy = (y + 0.5f - cy) / ry;
    for (int x = x0; x <= x1; ++x) {
      if (x < t.cx0 || x >= t.cx1) continue;
      const float dx = (x + 0.5f - cx) / rx;
      const float q2 = dx * dx + dy * dy;
      if (q2 > 1.6f) continue;
      const float q = sqrtf(q2);
      float a = (1.0f - q) * edge + 0.5f;
      if (a <= 0) continue;
      if (a > 1) a = 1;
      plot(t, x, y, shade(dx, -dy, q), a * alpha);
    }
  }
}
static void ellipseFlat(Target& t, float cx, float cy, float rx, float ry, const RGB& c, float alpha = 1.0f) {
  ellipse(t, cx, cy, rx, ry, alpha, [&](float, float, float) { return c; });
}
// The Aquarium's ellipsoid vertex light: .8 + .2 * max(up, 0), a little
// darker towards the rim so the shape reads as round.
static void ellipseLit(Target& t, float cx, float cy, float rx, float ry, const RGB& c, float alpha = 1.0f) {
  ellipse(t, cx, cy, rx, ry, alpha, [&](float, float up, float q) {
    const float rim = 1.0f - 0.18f * q * q * q * q;
    return mul(c, (0.80f + 0.20f * (up > 0 ? up : 0)) * rim);
  });
}

// Filled polygon, anti-aliased by 4 sub-scanlines and fractional span ends.
// Works for concave shapes (even-odd).
// Scratch coverage row: in PSRAM, so it doesn't take the chip's own RAM.
static const int kCoverMax = 1600;
static float* s_cover = nullptr;
static void polygon(Target& t, const float* px, const float* py, int n, const RGB& c, float alpha) {
  if (n < 3) return;
  if (!s_cover) {
    s_cover = (float*)heap_caps_malloc(sizeof(float) * kCoverMax, MALLOC_CAP_SPIRAM);
    if (!s_cover) return;
  }
  float minx = px[0], maxx = px[0], miny = py[0], maxy = py[0];
  for (int i = 1; i < n; ++i) {
    if (px[i] < minx) minx = px[i];
    if (px[i] > maxx) maxx = px[i];
    if (py[i] < miny) miny = py[i];
    if (py[i] > maxy) maxy = py[i];
  }
  int x0 = (int)floorf(minx), x1 = (int)ceilf(maxx);
  int y0 = (int)floorf(miny), y1 = (int)ceilf(maxy);
  if (x0 < t.cx0) x0 = t.cx0;
  if (x1 > t.cx1 - 1) x1 = t.cx1 - 1;
  if (y0 < t.cy0) y0 = t.cy0;
  if (y1 > t.cy1 - 1) y1 = t.cy1 - 1;
  const int w = x1 - x0 + 1;
  if (w <= 0 || y1 < y0 || w > kCoverMax) return;
  float xs[16];
  for (int y = y0; y <= y1; ++y) {
    memset(s_cover, 0, sizeof(float) * w);
    bool any = false;
    for (int sub = 0; sub < 4; ++sub) {
      const float sy = y + (sub + 0.5f) * 0.25f;
      int k = 0;
      for (int i = 0, j = n - 1; i < n && k < 16; j = i++) {
        const float ya = py[i], yb = py[j];
        if ((ya <= sy && yb > sy) || (yb <= sy && ya > sy)) {
          xs[k++] = px[i] + (sy - ya) * (px[j] - px[i]) / (yb - ya);
        }
      }
      for (int a = 1; a < k; ++a) {   // sort the crossings
        const float v = xs[a]; int b = a - 1;
        while (b >= 0 && xs[b] > v) { xs[b + 1] = xs[b]; --b; }
        xs[b + 1] = v;
      }
      for (int a = 0; a + 1 < k; a += 2) {
        float l = xs[a] - x0, r = xs[a + 1] - x0;
        if (r <= 0 || l >= w) continue;
        if (l < 0) l = 0;
        if (r > w) r = w;
        const int li = (int)l, ri = (int)r;
        any = true;
        if (li == ri) { s_cover[li] += (r - l) * 0.25f; continue; }
        s_cover[li] += (1.0f - (l - li)) * 0.25f;
        for (int q = li + 1; q < ri && q < w; ++q) s_cover[q] += 0.25f;
        if (ri < w) s_cover[ri] += (r - ri) * 0.25f;
      }
    }
    if (!any) continue;
    for (int q = 0; q < w; ++q) {
      const float a = s_cover[q] > 1 ? 1 : s_cover[q];
      if (a > 0.004f) plot(t, x0 + q, y, c, a * alpha);
    }
  }
}
// A thick line (each segment a quad, rounded joints).
static void thickLine(Target& t, const float* px, const float* py, int n, float width, const RGB& c, float alpha = 1.0f) {
  const float h = width * 0.5f;
  for (int i = 0; i + 1 < n; ++i) {
    float dx = px[i + 1] - px[i], dy = py[i + 1] - py[i];
    const float len = sqrtf(dx * dx + dy * dy);
    if (len < 0.01f) continue;
    const float nx = -dy / len * h, ny = dx / len * h;
    const float qx[4] = { px[i] + nx, px[i + 1] + nx, px[i + 1] - nx, px[i] - nx };
    const float qy[4] = { py[i] + ny, py[i + 1] + ny, py[i + 1] - ny, py[i] - ny };
    polygon(t, qx, qy, 4, c, alpha);
    if (i > 0 && h > 1.2f) ellipseFlat(t, px[i], py[i], h, h, c, alpha);
  }
}

// Small deterministic random numbers (scenery layout).
struct Rng {
  uint32_t s;
  explicit Rng(uint32_t seed) : s(seed * 2654435761u + 0x9E3779B9u) {}
  float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s & 0xFFFFFF) / 16777216.0f; }
  float uniform(float a, float b) { return a + (b - a) * next(); }
};

// =============================================================================
// Animals
// =============================================================================
// Model space: x forward (head), z up; the Aquarium's y (depth) only decides
// which side is nearer. A Pose maps model points to panel pixels.
struct Pose {
  float cx, cy, u, zs;   // centre, pixels per unit, extra vertical stretch (elder)
  float dir;             // +1 facing right, -1 facing left
  float X(float x) const { return cx + dir * x * u; }
  float Y(float z) const { return cy - z * u * zs; }
};
static const float kStageScale[4] = { .48f, .72f, 1.0f, 1.16f };   // habitat.FISH_SCALES

static void polyModel(Target& t, const Pose& P, const float (*pts)[2], int n, const RGB& c, float alpha,
                      float jx = 0, float jz = 0, float rotY = 0, float foreX = 1.0f) {
  // Points relative to a joint at (jx, jz): rotated in the side plane by rotY
  // (a roll the side view shows directly) and squeezed by foreX (a heading
  // turn seen from the side).
  float xs[16], ys[16];
  const float cs = cosf(rotY), sn = sinf(rotY);
  for (int i = 0; i < n && i < 16; ++i) {
    const float x = pts[i][0] * foreX, z = pts[i][1];
    const float rx = x * cs - z * sn, rz = x * sn + z * cs;
    xs[i] = P.X(jx + rx);
    ys[i] = P.Y(jz + rz);
  }
  polygon(t, xs, ys, n < 16 ? n : 16, c, alpha);
}
static void blobModel(Target& t, const Pose& P, float x, float z, float sx, float sz, const RGB& c, float alpha = 1.0f) {
  ellipseLit(t, P.X(x), P.Y(z), sx * P.u, sz * P.u * P.zs, c, alpha);
}
static void eyesModel(Target& t, const Pose& P, float x, float z, const RGB& eye) {
  // The near eye: rim, pupil and a small glint (water_art.eyes / art.py).
  blobModel(t, P, x, z, .13f, .13f, eye);
  ellipseFlat(t, P.X(x + .015f), P.Y(z), .065f * P.u, .075f * P.u * P.zs, { .018f, .03f, .05f });
  ellipseFlat(t, P.X(x + .035f), P.Y(z + .03f), .024f * P.u, .025f * P.u * P.zs, { 1.0f, 1.0f, .94f });
}

// The original fish (art.py fish_model, classic style): a fusiform body with
// vertex-coloured bands, a tail on its own joint, dorsal, ventral and
// pectoral fins, and the eye.
static void drawClassicFish(Target& t, const Pose& P, const RGB& body, const RGB& scales, const RGB& eye,
                            bool juvenile, float phase) {
  const RGB finCol = scales;
  // Tail (joint at -.88, swinging with heading: seen from the side it narrows).
  static const float tail[4][2] = { {0,0}, {-.65f,.58f}, {-.53f,0}, {-.65f,-.58f} };
  polyModel(t, P, tail, 4, finCol, .82f, -.88f, 0, 0, cosf(sinf(phase) * 0.384f));
  static const float dorsal[4][2] = { {-.65f,.32f}, {-.48f,.87f}, {.38f,.63f}, {.65f,.31f} };
  polyModel(t, P, dorsal, 4, finCol, .82f);
  static const float ventral[3][2] = { {-.5f,-.35f}, {-.45f,-.74f}, {.2f,-.48f} };
  polyModel(t, P, ventral, 3, finCol, .82f);
  // Body: radius sin(pi u)^.72, elliptical section .58 tall; bands as art.py.
  const int detail = 12;
  const float x0 = P.X(-1.0f), x1 = P.X(1.0f);
  const float lo = x0 < x1 ? x0 : x1, hi = x0 < x1 ? x1 : x0;
  const RGB b = body, sc = scales;
  for (int X = (int)floorf(lo); X <= (int)ceilf(hi); ++X) {
    if (X < t.cx0 || X >= t.cx1) continue;
    const float mx = ((X + 0.5f) - P.cx) / (P.dir * P.u);   // model x
    const float u = (mx + 1.0f) * 0.5f;
    if (u < 0 || u > 1) continue;
    const float s = sinf((float)M_PI * u);
    const float radius = s > 0 ? fmaxf(.025f, powf(s, .72f)) : .025f;
    const float half = .58f * radius * P.u * P.zs;
    const int Y0 = (int)floorf(P.cy - half - 1), Y1 = (int)ceilf(P.cy + half + 1);
    for (int Y = Y0; Y <= Y1; ++Y) {
      const float dz = (P.cy - (Y + 0.5f)) / half;   // -1..1, up positive
      float a = (1.0f - fabsf(dz)) * half + 0.5f;
      if (a <= 0) continue;
      if (a > 1) a = 1;
      const float sn = dz < -1 ? -1 : (dz > 1 ? 1 : dz);
      const float ang = asinf(sn);
      const int j = (int)((ang < 0 ? ang + 6.2831853f : ang) / 6.2831853f * detail);
      const int i = (int)(u * detail);
      float blend = ((i + j / 2) % 3 == 0) ? .55f : .13f;
      if (sn * .58f * radius > .28f) blend = .65f;
      if (juvenile) blend = 0;
      const float bright = .75f + .25f * (sn + 1) / 2;
      plot(t, X, Y, mul(mix(b, sc, blend), bright), a);
    }
  }
  // Near pectoral fin (on its own joint, flapping with heading).
  static const float pect[3][2] = { {0,0}, {-.35f,-.27f}, {-.48f,.05f} };
  polyModel(t, P, pect, 3, juvenile ? scales : body, .82f, .15f, -.03f, 0, cosf(sinf(phase * .65f) * .21f));
  eyesModel(t, P, .65f, .18f, eye);
}

// Water IDs 1..13 (water_art.py creature_model) with animate_water movement.
static void drawWaterCreature(Target& t, const Pose& P, int sp, const RGB& body, const RGB& accent,
                              const RGB& eye, float phase) {
  const float tailH = sinf(phase) * 0.384f;          // 22 degrees (setH)
  const float tailP = sinf(phase) * 0.349f;          // 20 degrees (setP)
  const RGB farAccent = mul(accent, .72f);
  auto finWave = [&](int i) { return sinf(phase * .65f + i * 1.1f); };
  if (sp >= 1 && sp <= 5) {
    static const float sc[6][3] = { {0,0,0}, {.68f,.38f,.63f}, {.9f,.32f,.38f}, {.88f,.3f,.37f}, {.95f,.42f,.48f}, {.76f,.36f,.42f} };
    // Tail behind the body.
    if (sp == 3 || sp == 4) {
      // Horizontal flukes, pitched up and down (seen from the side they rise and fall).
      const float lift = .58f * sinf(tailP);
      const float fl[4][2] = { {0,0}, {-.42f,.08f + lift}, {-.55f,0}, {-.42f,.08f - lift} };
      polyModel(t, P, fl, 4, accent, .82f, -.65f, 0);
    } else if (sp == 5) {
      const float fl[3][2] = { {0,0}, {-.5f,-.18f + .34f * sinf(tailP)}, {-.35f,-.32f + .45f * sinf(tailP)} };
      polyModel(t, P, fl, 3, accent, .82f, -.65f, 0);
    } else {
      static const float tl[4][2] = { {0,0}, {-.55f,.45f}, {-.4f,0}, {-.55f,-.45f} };
      polyModel(t, P, tl, 4, accent, .82f, -.65f, 0, 0, cosf(tailH));
    }
    // Far flipper, body, near flipper.
    const float fw = finWave(0) * 0.21f;
    if (sp == 5) {
      static const float fl[3][2] = { {0,0}, {-.48f,-.45f}, {.20f,-.24f} };
      polyModel(t, P, fl, 3, farAccent, .82f, 0, -.1f, 0, cosf(fw));
    } else {
      static const float fl[3][2] = { {0,0}, {-.35f,-.38f}, {.25f,-.2f} };
      polyModel(t, P, fl, 3, farAccent, .82f, 0, -.1f, 0, cosf(fw));
    }
    if (sp == 2 || sp == 3) {
      static const float dorsal[3][2] = { {-.35f,.25f}, {-.1f,.8f}, {.25f,.3f} };
      polyModel(t, P, dorsal, 3, accent, .82f);
    }
    blobModel(t, P, 0, 0, sc[sp][0], sc[sp][2], body);
    if (sp == 1) {
      // Blowfish spines all round the outline.
      for (int i = 0; i < 10; ++i) {
        const float a = 6.2831853f * i / 10, x = .68f * cosf(a), z = .63f * sinf(a);
        const float sp3[3][2] = { {x * .92f - .10f * sinf(a), z * .92f + .10f * cosf(a)}, {x * 1.25f, z * 1.25f},
                                  {x * .92f + .10f * sinf(a), z * .92f - .10f * cosf(a)} };
        polyModel(t, P, sp3, 3, accent, .82f);
      }
    }
    if (sp == 2 || sp == 3) {
      static const float snout[3][2] = { {.65f,.15f}, {1.1f,.03f}, {.66f,-.16f} };
      polyModel(t, P, snout, 3, body, .82f);
    }
    if (sp == 4) {
      blobModel(t, P, .55f, .06f, .5f, .38f, body);
      static const float spout[5][2] = { {.3f,.38f}, {.18f,.72f}, {.32f,.62f}, {.45f,.75f}, {.38f,.36f} };
      polyModel(t, P, spout, 5, accent, .82f);
    }
    if (sp == 5) blobModel(t, P, .7f, -.12f, .25f, .16f, accent);
    if (sp == 5) {
      static const float fl[3][2] = { {0,0}, {-.48f,-.45f}, {.20f,-.24f} };
      polyModel(t, P, fl, 3, accent, .82f, 0, -.1f, 0, cosf(fw));
    } else {
      static const float fl[3][2] = { {0,0}, {-.35f,-.38f}, {.25f,-.2f} };
      polyModel(t, P, fl, 3, accent, .82f, 0, -.1f, 0, cosf(fw));
    }
    eyesModel(t, P, .44f, .13f, eye);
    return;
  }
  if (sp == 6 || sp == 8 || sp == 9) {
    const int legs = sp == 9 ? 4 : 3;
    static const float leg[4][2] = { {0,0}, {-.15f,-.25f}, {-.28f,-.38f}, {-.18f,-.26f} };
    // Far legs (pitched: they lift and drop in the side view).
    for (int i = 0; i < legs; ++i) {
      const float w = finWave(i) * 0.314f;
      polyModel(t, P, leg, 4, farAccent, .82f, -.38f + i * .25f, -.14f, w * 0.5f);
    }
    if (sp == 6 || sp == 8) {
      const float fan[4][2] = { {0,0}, {-.45f,.3f}, {-.32f,0}, {-.45f,-.3f} };
      polyModel(t, P, fan, 4, accent, .82f, -.65f, 0, tailP * .5f);
    }
    if (sp == 6) {
      // Shrimp: tapering abdominal segments curve down and then forward.
      static const float seg[4][2] = { {-.39f,-.02f}, {-.57f,-.12f}, {-.68f,-.28f}, {-.65f,-.43f} };
      for (int i = 3; i >= 0; --i)
        blobModel(t, P, seg[i][0], seg[i][1], .18f - i * .02f, .23f - i * .025f, (i % 2) ? accent : body);
    }
    if (sp == 8 || sp == 9) {
      // Far claw (the side with the raised claw in the Aquarium).
      blobModel(t, P, .35f + .30f, .22f, .30f, .20f, mul(accent, .8f));
      static const float pin[3][2] = { {.82f,.3f}, {1.07f,.4f}, {.90f,.16f} };
      polyModel(t, P, pin, 3, farAccent, .82f);
    }
    const float car[3] = { sp == 6 ? .42f : (sp == 8 ? .66f : .56f), 0, sp == 6 ? .32f : (sp == 8 ? .34f : .48f) };
    blobModel(t, P, 0, 0, car[0], car[2], body);
    if (sp == 6) {
      static const float ant[3][2] = { {.3f,.22f}, {.75f,.55f}, {.4f,.24f} };
      polyModel(t, P, ant, 3, accent, .82f);
    }
    if (sp == 8 || sp == 9) {
      blobModel(t, P, .35f + .30f, -.2f, .30f, .20f, accent);
      static const float pin[3][2] = { {.82f,-.12f}, {1.07f,-.02f}, {.90f,-.26f} };
      polyModel(t, P, pin, 3, accent, .82f);
    }
    eyesModel(t, P, .30f, .20f, eye);
    for (int i = 0; i < legs; ++i) {
      const float w = finWave(i + 3) * 0.314f;
      polyModel(t, P, leg, 4, accent, .82f, -.38f + i * .25f, -.14f, w * 0.5f);
    }
    return;
  }
  if (sp == 7 || sp == 10 || sp == 11) {
    // Squid, octopus, jellyfish: mantle or bell with swaying arms (setR).
    const int arms = sp == 10 ? 8 : 6;
    const float mid = sp == 10 ? 3.5f : 2.5f;
    float pulse = 0;
    if (sp == 11) pulse = .08f * sinf(phase * .6f);
    for (int i = 0; i < arms; ++i) {
      const float x = (i - mid) * .15f;
      const float arm[4][2] = { {0,0}, {x * .3f,-.52f}, {x * .5f + .08f,-.82f}, {x * .4f + .13f,-.5f} };
      const float roll = finWave(i) * (sp == 11 ? 0.14f : 0.21f);
      polyModel(t, P, arm, 4, (i % 2) ? accent : farAccent, .82f, x, -.08f, roll);
    }
    if (sp == 7) {
      static const float tip[3][2] = { {-.4f,.5f}, {0,1.02f}, {.4f,.5f} };
      polyModel(t, P, tip, 3, accent, .82f);
    }
    if (sp == 11) {
      blobModel(t, P, 0, .25f, .7f * (1 + pulse), .36f * (1 - pulse), body, .9f);
    } else {
      const float mx = sp == 7 ? .48f : .52f, mz = sp == 7 ? .62f : .4f;
      blobModel(t, P, 0, .25f, mx, mz, body);
      eyesModel(t, P, .25f, .26f, eye);
    }
    return;
  }
  if (sp == 12) {
    // Shell dweller: shell with its spiral, the dweller and its feet.
    static const float foot[3][2] = { {0,0}, {.28f,-.2f}, {-.25f,-.18f} };
    polyModel(t, P, foot, 3, farAccent, .82f, .35f, -.3f, finWave(0) * .157f);
    blobModel(t, P, .48f, -.22f, .36f, .2f, body);
    blobModel(t, P, -.1f, .08f, .67f, .52f, accent);
    blobModel(t, P, -.12f, .1f, .3f, .27f, body);
    blobModel(t, P, -.12f, .1f, .16f, .14f, accent);
    eyesModel(t, P, .68f, -.1f, eye);
    polyModel(t, P, foot, 3, accent, .82f, .35f, -.3f, finWave(1) * .157f);
    return;
  }
  if (sp == 13) {
    // Sea star: five arms, a centre and the arm tips.
    for (int i = 0; i < 5; ++i) {
      const float a = (float)M_PI / 2 + i * 6.2831853f / 5;
      const float arm[4][2] = { {-.01f,0}, {.31f * cosf(a - .52f), .31f * sinf(a - .52f)},
                                {.88f * cosf(a), .88f * sinf(a)}, {.31f * cosf(a + .52f), .31f * sinf(a + .52f)} };
      polyModel(t, P, arm, 4, body, 1.0f);
    }
    blobModel(t, P, 0, 0, .30f, .30f, body);
    for (int i = 0; i < 5; ++i) {
      const float a = 6.2831853f * i / 5;
      const float roll = finWave(i) * .21f;
      const float jx = .3f * cosf(a), jz = .3f * sinf(a);
      const float tx = .25f * cosf(a), tz = .25f * sinf(a);
      const float rx = tx * cosf(roll) - tz * sinf(roll), rz = tx * sinf(roll) + tz * cosf(roll);
      blobModel(t, P, jx + rx, jz + rz, .12f, .12f, accent);
    }
    eyesModel(t, P, .12f, .12f, eye);
    return;
  }
}

// The Anglerfish (anglerfish.py): broad head, toothed gape, fins, and a
// curved lure with a pulsing bulb.
static void drawAnglerfish(Target& t, const Pose& P, const RGB& body, const RGB& scales, const RGB& eyes,
                           bool juvenile, uint8_t stage, float phase) {
  static const float tail[5][2] = { {0,0}, {-.55f,.32f}, {-.68f,.18f}, {-.68f,-.18f}, {-.55f,-.32f} };
  polyModel(t, P, tail, 5, scales, .82f, -.78f, 0, 0, cosf(sinf(phase) * 0.384f));
  static const float dorsal[5][2] = { {-.75f,.15f}, {-.61f,.54f}, {-.32f,.34f}, {-.02f,.48f}, {.17f,.30f} };
  polyModel(t, P, dorsal, 5, scales, .82f);
  // Body: radius sin(pi u)^.6 * (.55 + .65 u), section .52 tall, bands below.
  const int detail = 20;
  const float x0 = P.X(-.87f), x1 = P.X(.88f);
  const float lo = x0 < x1 ? x0 : x1, hi = x0 < x1 ? x1 : x0;
  for (int X = (int)floorf(lo); X <= (int)ceilf(hi); ++X) {
    if (X < t.cx0 || X >= t.cx1) continue;
    const float mx = ((X + 0.5f) - P.cx) / (P.dir * P.u);
    const float u = (mx + .87f) / 1.75f;
    if (u < 0 || u > 1) continue;
    const float s = sinf((float)M_PI * u);
    const float radius = fmaxf(.018f, (s > 0 ? powf(s, .6f) : 0) * (.55f + .65f * u));
    const float half = .52f * radius * P.u * P.zs;
    const int Y0 = (int)floorf(P.cy - half - 1), Y1 = (int)ceilf(P.cy + half + 1);
    for (int Y = Y0; Y <= Y1; ++Y) {
      const float dz = (P.cy - (Y + 0.5f)) / half;
      float a = (1.0f - fabsf(dz)) * half + 0.5f;
      if (a <= 0) continue;
      if (a > 1) a = 1;
      const float sn = dz < -1 ? -1 : (dz > 1 ? 1 : dz);
      const float ang = asinf(sn);
      const int j = (int)((ang < 0 ? ang + 6.2831853f : ang) / 6.2831853f * detail);
      const int i = (int)(u * detail);
      const float z = sn * .52f * radius;
      const float blend = juvenile ? 0 : ((z < -.20f || ((i + j / 2) % 5) == 0) ? .42f : .08f);
      const float light = .78f + .22f * (sn + 1) / 2;
      plot(t, X, Y, mul(mix(body, scales, blend), light), a);
    }
  }
  // Gape and needle teeth.
  ellipseFlat(t, P.X(.57f), P.Y(-.12f), .29f * P.u, .16f * P.u * P.zs, { .025f, .035f, .045f });
  const int teeth = stage == 0 ? 2 : (stage == 1 ? 3 : 5);
  const float len = juvenile ? .045f : .095f;
  for (int i = 0; i < teeth; ++i) {
    const float x = .36f + i * .095f;
    for (int sgn = -1; sgn <= 1; sgn += 2) {
      const float z = -.12f + sgn * .13f;
      const float tp[3][2] = { {x - .025f, z}, {x + .025f, z}, {x, z - sgn * len} };
      polyModel(t, P, tp, 3, { .90f, .91f, .80f }, 1.0f);
    }
  }
  // Eye: rim, pupil, glint.
  blobModel(t, P, .48f, .23f, .11f, .11f, eyes);
  ellipseFlat(t, P.X(.50f), P.Y(.23f), .047f * P.u, .06f * P.u * P.zs, { .015f, .025f, .035f });
  ellipseFlat(t, P.X(.52f), P.Y(.25f), .017f * P.u, .017f * P.u * P.zs, { .98f, .99f, .94f });
  // Near pectoral fin.
  static const float pect[3][2] = { {0,0}, {-.32f,-.20f}, {-.45f,.02f} };
  polyModel(t, P, pect, 3, scales, .82f, .03f, -.19f, 0, cosf(sinf(phase * .65f) * .21f));
  // Lure: a tapered, curved stalk (sways with heading and roll) and the bulb.
  static const float stalk[6][2] = { {0,0}, {.025f,.20f}, {.16f,.37f}, {.40f,.43f}, {.62f,.35f}, {.68f,.22f} };
  const float lh = cosf(sinf(phase * .53f) * .14f);     // heading sway: 8 degrees
  const float lr = sinf(phase * .71f) * .052f;          // roll: 3 degrees
  float lx[6], ly[6];
  for (int i = 0; i < 6; ++i) {
    const float x = stalk[i][0] * lh, z = stalk[i][1];
    const float rx = x * cosf(lr) - z * sinf(lr), rz = x * sinf(lr) + z * cosf(lr);
    lx[i] = P.X(.12f + rx);
    ly[i] = P.Y(.37f + rz);
  }
  for (int i = 0; i + 1 < 6; ++i) {
    const float w = (.048f - .0036f * i) * P.u;
    thickLine(t, &lx[i], &ly[i], 2, w < 1.5f ? 1.5f : w, mul(body, .92f));
  }
  const float pulse = .92f + .08f * sinf(phase * .81f);
  const RGB bulb = { fminf(1, (.65f + .35f * scales.r) * pulse), fminf(1, (.65f + .35f * scales.g) * pulse),
                     fminf(1, (.65f + .35f * scales.b) * pulse) };
  ellipseFlat(t, lx[5], ly[5], .26f * P.u, .26f * P.u * P.zs, bulb, .16f);   // soft glow
  ellipseLit(t, lx[5], ly[5], .085f * P.u, .085f * P.u * P.zs, bulb);
}

void drawCreature(LoRaFishP4Surface* s, int cx, int cy, const Creature& c) {
  if (!s || !s->buf) return;
  Target t{ s->buf, s->bw, s->ox, s->oy, s->ox + s->aw, s->oy + s->ah, nullptr };
  if (t.cx0 < 0) t.cx0 = 0;
  if (t.cy0 < 0) t.cy0 = 0;
  if (t.cx1 > s->bw) t.cx1 = s->bw;
  if (t.cy1 > s->bh) t.cy1 = s->bh;
  const uint8_t st = c.stage > 3 ? 3 : c.stage;
  Pose P{ (float)cx, (float)cy, c.unitPx * kStageScale[st], st == 3 ? 1.1f : 1.0f, c.right ? 1.0f : -1.0f };
  const RGB body = unpack(c.body), fins = unpack(c.fins), eye = unpack(c.eyes);
  const bool juvenile = st < 2;
  // The swim clock: tail and fins cycle about once a second, as the Aquarium.
  const float phase = (c.timeMs % 600000u) / 1000.0f * 6.2831853f * 0.9f;
  if (c.species == 14) drawAnglerfish(t, P, body, fins, eye, juvenile, st, phase);
  else if (c.species >= 1 && c.species <= 13) drawWaterCreature(t, P, c.species, body, fins, eye, phase);
  else drawClassicFish(t, P, body, fins, eye, juvenile, phase);
}

void drawBubble(LoRaFishP4Surface* s, int cx, int cy, float r) {
  if (!s || !s->buf || r < 1.0f) return;
  Target t{ s->buf, s->bw, 0, 0, s->bw, s->bh, nullptr };
  // A faint body, a thin bright ring, and a glint.
  const RGB ring = { .78f, .92f, .98f };
  const int x0 = (int)floorf(cx - r - 2), x1 = (int)ceilf(cx + r + 2);
  const int y0 = (int)floorf(cy - r - 2), y1 = (int)ceilf(cy + r + 2);
  const float thick = r > 6 ? 1.6f : 1.1f;
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const float dx = x + .5f - cx, dy = y + .5f - cy;
      const float d = sqrtf(dx * dx + dy * dy);
      if (d > r + 1) continue;
      float body = d < r ? .10f : 0;
      float edge = 1.0f - fabsf(d - (r - thick * .5f)) / thick;
      if (edge < 0) edge = 0;
      const float a = edge * .75f > body ? edge * .75f : body;
      plot(t, x, y, ring, a);
    }
  }
  ellipseFlat(t, cx - r * .35f, cy - r * .35f, r * .24f, r * .24f, { 1, 1, 1 }, .85f);
}

void drawGlint(LoRaFishP4Surface* s, int cx, int cy, float r) {
  if (!s || !s->buf || r < 1.0f) return;
  Target t{ s->buf, s->bw, 0, 0, s->bw, s->bh, nullptr };
  const RGB warm = { 1.0f, .90f, .42f };
  const int R = (int)ceilf(r) + 1;
  for (int y = cy - R; y <= cy + R; ++y) {
    for (int x = cx - R; x <= cx + R; ++x) {
      const float dx = fabsf(x + .5f - cx), dy = fabsf(y + .5f - cy);
      // Two thin rays that taper to the tips, and a small soft core.
      const float w = r * .16f + 0.6f;
      float a = 0;
      if (dx <= r) { const float rw = w * (1 - dx / r); if (dy < rw) a = fmaxf(a, 1 - dy / rw); }
      if (dy <= r) { const float rw = w * (1 - dy / r); if (dx < rw) a = fmaxf(a, 1 - dx / rw); }
      const float d = sqrtf(dx * dx + dy * dy), core = r * .28f;
      if (d < core * 2) a = fmaxf(a, (1 - d / (core * 2)) * .9f);
      if (a > 0) plot(t, x, y, d < core ? RGB{ 1, 1, .9f } : warm, a > 1 ? 1 : a);
    }
  }
}

void dim(LoRaFishP4Surface* s, int x, int y, int w, int h, float keep) {
  if (!s || !s->buf) return;
  for (int Y = y < 0 ? 0 : y; Y < y + h && Y < s->bh; ++Y) {
    uint16_t* row = s->buf + Y * s->bw;
    for (int X = x < 0 ? 0 : x; X < x + w && X < s->bw; ++X) {
      const RGB c = unpack(row[X]);
      row[X] = pack(mul(c, keep));
    }
  }
}

// =============================================================================
// Scenery (reef_art.py "Tidal Garden")
// =============================================================================
static const RGB kBG  = { .012f, .075f, .115f };   // aquarium.py background
static const RGB kFOG = { .028f, .15f, .19f };     // aquarium.py water fog
static RGB fogged(const RGB& c, float depthY) {
  const float f = 1.0f - expf(-.012f * (30.0f + depthY) * 1.6f);
  return mix(c, kFOG, f);
}

struct SceneMap {
  float cx, floorY, k;     // centre x, sand line, pixels per world unit
  float X(float x) const { return cx + x * k; }
  float Y(float z) const { return floorY - z * k; }
};

static void rock(Target& t, const SceneMap& M, float x, float z, float sx, float sz, int seed, bool distant, float depthY) {
  const float ph = seed * .73f;
  const RGB base = distant ? RGB{ .17f, .31f, .32f } : RGB{ .49f, .50f, .40f };
  const float cx = M.X(x), cy = M.Y(z), rx = sx * M.k, ry = sz * M.k;
  const int x0 = (int)(cx - rx * 1.25f), x1 = (int)(cx + rx * 1.25f);
  const int y0 = (int)(cy - ry * 1.25f), y1 = (int)(cy + ry * 1.25f);
  const float edge = rx < ry ? rx : ry;
  const float fo = 1.0f - expf(-.012f * (30.0f + depthY) * 1.6f);
  for (int Y = y0; Y <= y1; ++Y) {
    if (Y < t.cy0 || Y >= t.cy1) continue;
    for (int X = x0; X <= x1; ++X) {
      if (X < t.cx0 || X >= t.cx1) continue;
      const float dx = (X + .5f - cx) / rx, dy = (Y + .5f - cy) / ry;
      const float ang = atan2f(-dy, dx);
      const float lim = 1 + .11f * sinf(ang * 3 + ph + 1) + .08f * cosf(ang * 5 - 1.5f + ph);
      const float q = sqrtf(dx * dx + dy * dy);
      float a = (lim - q) * edge * .9f + .5f;
      if (a <= 0) continue;
      if (a > 1) a = 1;
      const float up = -dy / lim, nx = dx / lim;
      float light;
      if (distant) light = .95f;
      else {
        const float strata = .035f * sinf(up * sz * 5 + sinf(nx * sx * 1.2f));
        const float grain = .06f * sinf(nx * 41 + ph) * sinf(up * 37 - ph);
        light = .58f + .42f * (up > 0 ? up : 0) + strata + grain;
      }
      plot(t, X, Y, mix(mul(base, light), kFOG, fo), a);
    }
  }
}

static void plate(Target& t, const SceneMap& M, float x, float z, float r, const RGB& col, int seed, float depthY) {
  float tx[30], ty[30], bx[30], by[30];
  const float px = M.X(x), py = M.Y(z);
  for (int j = 0; j <= 28; ++j) {
    const float u = -1 + 2.0f * j / 28;
    const float sc = 1 + .08f * sinf(u * 7 + seed);
    const float zt = .22f * r * u * u + .075f * r * sinf(u * 6 + seed) * u * u;
    tx[j] = px + u * r * M.k * sc;           ty[j] = py - zt * M.k;
    bx[28 - j] = px + u * r * M.k * sc * .92f; by[28 - j] = py - (zt - .10f - .035f * r) * M.k;
  }
  float ax[60], ay[60];
  for (int j = 0; j <= 28; ++j) { ax[j] = tx[j]; ay[j] = ty[j]; ax[29 + j] = bx[j]; ay[29 + j] = by[j]; }
  polygon(t, ax, ay, 58, fogged(mul(col, .45f), depthY), 1);
  float ux[32], uy[32];
  for (int j = 0; j <= 28; ++j) { ux[j] = tx[j]; uy[j] = ty[j]; }
  ux[29] = px + r * M.k * .6f; uy[29] = py + .02f * M.k;
  ux[30] = px - r * M.k * .6f; uy[30] = py + .02f * M.k;
  polygon(t, ux, uy, 31, fogged(mul(col, .92f), depthY), 1);
  thickLine(t, tx, ty, 29, 2.0f, fogged({ fminf(1, col.r * 1.15f), fminf(1, col.g * 1.15f), fminf(1, col.b * 1.15f) }, depthY));
}

static void fanBranch(Target& t, const SceneMap& M, float bx, float bz, float sx, float sz, float dx, float dz,
                      float length, float radius, int depth, Rng& rng, const RGB& col, float depthY) {
  const float ex = sx + dx * length, ez = sz + dz * length;
  const float mx = (sx + ex) * .5f, mz = (sz + ez) * .5f;
  float lx[3] = { M.X(bx + sx), M.X(bx + mx), M.X(bx + ex) };
  float ly[3] = { M.Y(bz + sz), M.Y(bz + mz), M.Y(bz + ez) };
  thickLine(t, lx, ly, 3, fmaxf(1.2f, radius * M.k * 1.6f), fogged(mul(col, .85f), depthY));
  if (depth && depth <= 2) {
    for (int sgn = -1; sgn <= 1; sgn += 2) {
      float tx[2] = { M.X(bx + mx), M.X(bx + mx + sgn * length * .32f) };
      float ty[2] = { M.Y(bz + mz), M.Y(bz + mz + length * .26f) };
      thickLine(t, tx, ty, 2, fmaxf(1.0f, radius * .42f * M.k * 1.6f),
                fogged({ fminf(1, col.r * 1.12f), fminf(1, col.g * 1.12f), fminf(1, col.b * 1.12f) }, depthY));
    }
  }
  if (depth) {
    for (int sgn = -1; sgn <= 1; sgn += 2) {
      const float a = sgn * rng.uniform(.30f, .63f);
      const float ndx = dx * cosf(a) + dz * sinf(a);
      float ndz = -dx * sinf(a) + dz * cosf(a);
      if (ndz < .15f) ndz = .15f;
      fanBranch(t, M, bx, bz, ex, ez, ndx, ndz, length * .70f, radius * .64f, depth - 1, rng, col, depthY);
    }
  }
}

static void sponge(Target& t, const SceneMap& M, float x, float z, float h, float r, const RGB& col, float depthY) {
  static const float rings[4][2] = { {0,.68f}, {.25f,.84f}, {.7f,1}, {1,.91f} };
  float px[8], py[8];
  for (int i = 0; i < 4; ++i) {
    const float zz = rings[i][0], rr = rings[i][1];
    px[i] = M.X(x - r * rr + .13f * h * zz * zz); py[i] = M.Y(z + h * zz);
    px[7 - i] = M.X(x + r * rr + .13f * h * zz * zz); py[7 - i] = M.Y(z + h * zz);
  }
  polygon(t, px, py, 8, fogged(mul(col, .82f), depthY), 1);
  ellipseFlat(t, M.X(x + .13f * h), M.Y(z + h), r * .91f * M.k, r * .30f * M.k, fogged(mul(col, .95f), depthY));
  ellipseFlat(t, M.X(x + .13f * h), M.Y(z + h) + 1, r * .62f * M.k, r * .18f * M.k, fogged(mul(col, .18f), depthY));
}

struct Grass { float x, h, depthY; int seed; };
static const Grass kGrass[8] = {
  { -7.2f, 3.7f, 4.3f, 0 }, { 7.4f, 3.9f, 5.0f, 1 }, { -19.5f, 4.5f, 1.0f, 2 }, { 20.0f, 4.0f, 2.0f, 3 },
  { -12.4f, 2.0f, -3.6f, 4 }, { 12.8f, 2.2f, -3.6f, 5 }, { -6.8f, 2.5f, -.9f, 6 }, { 7.2f, 2.5f, -1.1f, 7 },
};
static void seagrass(Target& t, const SceneMap& M, const Grass& g, float timeS) {
  Rng rng(800 + g.seed);
  const RGB base = { rng.uniform(.18f, .25f), rng.uniform(.39f, .49f), rng.uniform(.25f, .32f) };
  const float ph = Rng(1800 + g.seed).next() * 6.2831853f;
  for (int blade = 0; blade < 5; ++blade) {
    const float h = g.h * rng.uniform(.65f, 1.12f), w = .30f * rng.uniform(.75f, 1.2f);
    const float bend = rng.uniform(-.7f, .7f) * h * .3f;
    const float heading = blade * 137.5f + rng.uniform(-18, 18);
    const float ox = rng.uniform(-.15f, .15f);
    const float hc = cosf(heading * (float)M_PI / 180.0f);
    const float sw = sinf(timeS * 1.1f + ph + blade * .4f) * .35f;
    float px[22], py[22], cxs[11], cys[11];
    for (int i = 0; i <= 10; ++i) {
      const float tt = i / 10.0f;
      const float half = w * (.2f + .8f * sinf((float)M_PI * powf(tt, .82f))) * (1 - powf(tt, 8)) * .5f + .002f;
      const float centre = bend * hc * tt * tt + sw * tt * tt;
      px[i] = M.X(g.x + ox + centre - half);       py[i] = M.Y(h * tt);
      px[21 - i] = M.X(g.x + ox + centre + half);  py[21 - i] = M.Y(h * tt);
      cxs[i] = M.X(g.x + ox + centre);             cys[i] = M.Y(h * tt);
    }
    polygon(t, px, py, 22, fogged(mul(base, .80f), g.depthY), 1);
    thickLine(t, cxs, cys, 11, 1.2f, fogged({ fminf(1, base.r * 1.12f), fminf(1, base.g * 1.12f), fminf(1, base.b * 1.12f) }, g.depthY), .8f);
  }
}

// ---- The cache: still scenery behind (back) and in front (front + alpha) ------
struct SceneCache {
  int w = 0, h = 0;                 // page area size
  bool landscape = false;
  uint16_t* back = nullptr;         // water, light, reef behind the sand line
  uint16_t* front = nullptr;        // near rocks, sponges and rubble
  uint8_t* frontA = nullptr;        // their coverage
  int frontTop = 0;                 // first row with anything in front
  float floorY = 0, k = 0;
};
static SceneCache s_scene;

// Caustic strip (see caustics() below).
static constexpr int kCausticPeriod = 785;
static uint8_t* s_caustic = nullptr;   // kCausticPeriod x s_causticRows, line strength 0..255
static int s_causticRows = 0;
static void freeCaustics() {
  if (s_caustic) heap_caps_free(s_caustic);
  s_caustic = nullptr;
  s_causticRows = 0;
}

void releaseScene() {
  freeCaustics();
  if (s_scene.back) heap_caps_free(s_scene.back);
  if (s_scene.front) heap_caps_free(s_scene.front);
  if (s_scene.frontA) heap_caps_free(s_scene.frontA);
  s_scene = SceneCache{};
}

static SceneMap sceneMap(int w, int h) {
  // The same world scale in both orientations: landscape shows the whole
  // Aquarium width (x -22..22); portrait shows the middle of the reef at
  // the same spacing. The sand line sits above the status line.
  SceneMap M;
  const float kLand = (w > h ? w : h) / 44.0f;   // the long side spans the tank
  M.k = kLand;
  if (M.k > h / 15.0f) M.k = h / 15.0f;            // keep the reef under the swim band
  M.cx = w * .5f;
  M.floorY = h - 72.0f;
  return M;
}

static void sand(Target& t, const SceneMap& M, int w, int h) {
  for (int Y = (int)(M.floorY - .4f * M.k); Y < h; ++Y) {
    if (Y < t.cy0 || Y >= t.cy1) continue;
    for (int X = 0; X < w; ++X) {
      const float wx = (X - M.cx) / M.k;
      const float surf = M.floorY - (.13f * sinf(wx * .3f)) * M.k - 4;
      float a = (Y - surf) + .5f;
      if (a <= 0) continue;
      if (a > 1) a = 1;
      const uint32_t hsh = (uint32_t)(X * 73856093u) ^ (uint32_t)(Y * 19349663u);
      const float n = ((hsh >> 8) & 255) / 255.0f * .07f + .04f * sinf(Y * .32f + sinf(X * .03f) * 2);
      const float depth = (Y - surf) / (h - surf + 1);
      const RGB c = { (.48f + n) * 1.0f * (1.05f - .35f * depth), (.49f + n) * .94f * (1.05f - .35f * depth),
                      (.37f + n) * .76f * (1.05f - .35f * depth) };
      plot(t, X, Y, c, a);
    }
  }
}

static bool buildScene(int w, int h, bool landscape) {
  releaseScene();
  const size_t px = (size_t)w * h;
  s_scene.back = (uint16_t*)heap_caps_malloc(px * 2, MALLOC_CAP_SPIRAM);
  s_scene.front = (uint16_t*)heap_caps_malloc(px * 2, MALLOC_CAP_SPIRAM);
  s_scene.frontA = (uint8_t*)heap_caps_calloc(px, 1, MALLOC_CAP_SPIRAM);
  if (!s_scene.back || !s_scene.front || !s_scene.frontA) { releaseScene(); return false; }
  s_scene.w = w; s_scene.h = h; s_scene.landscape = landscape;
  const SceneMap M = sceneMap(w, h);
  s_scene.floorY = M.floorY; s_scene.k = M.k;

  // ---- back: water, light bands, distant reef, back reef, sand ----
  Target b{ s_scene.back, w, 0, 0, w, h, nullptr };
  const RGB top = mix(kBG, { .06f, .30f, .36f }, .9f);
  for (int Y = 0; Y < h; ++Y) {
    const uint16_t c = pack(mix(top, kBG, (float)Y / h));
    for (int X = 0; X < w; ++X) s_scene.back[Y * w + X] = c;
  }
  for (int i = 0; i < 18; ++i) {   // water_motion.py 'rays', still
    const float bx = M.X(-33 + i * 4 + sinf(i * 1.79f) * 1.6f);
    const float ang = (12 + sinf(i * 1.25f) * 4) * (float)M_PI / 180.0f;
    const float wdt = 1.4f * M.k, dx = (M.floorY) * tanf(ang);
    const float al = .09f * (.6f + .4f * sinf(i * 1.79f) * sinf(i * 1.79f));
    for (int pass = 0; pass < 2; ++pass) {
      const float f = pass ? .5f : 1.0f;
      const float qx[4] = { bx - wdt * f, bx + wdt * f, bx + wdt * f - dx, bx - wdt * f - dx };
      const float qy[4] = { 0, 0, M.floorY, M.floorY };
      polygon(b, qx, qy, 4, { .22f, .58f, .64f }, (pass ? al : al * .5f) * .6f);
    }
  }
  static const float distant[4][4] = { {-19,2.5f,5.5f,4.3f}, {-10,1.5f,3.8f,2.8f}, {7,1.8f,4.3f,2.8f}, {18,3.3f,5.6f,4.5f} };
  for (int i = 0; i < 4; ++i) rock(b, M, distant[i][0], distant[i][1], distant[i][2], distant[i][3], 71 + i, true, 10.5f);
  struct R { float x, y, z, sx, sz; int seed; };
  static const R rocks[10] = {
    {-14.8f,4.8f,1.6f,5.4f,2.0f,11}, {-15.4f,5.0f,4.0f,3.8f,2.8f,17}, {-13.4f,5.2f,6.4f,2.8f,1.9f,23},
    {-10.7f,4.4f,2.1f,3.0f,2.6f,31}, {-18.9f,3.5f,1.0f,3.4f,1.5f,37}, {11.5f,4.9f,1.1f,4.5f,1.5f,41},
    {15.2f,5.5f,2.6f,4.3f,2.7f,43}, {19.4f,5.3f,1.4f,3.2f,1.8f,47}, {-17.7f,-3.4f,.55f,3.3f,.8f,53},
    {16.8f,-2.9f,.5f,3.8f,.7f,59} };
  struct Pl { float x, y, z, r; RGB c; int seed; };
  static const Pl plates[8] = {
    {-12.6f,2.5f,6.9f,2.65f,{.73f,.54f,.33f},2}, {-14.5f,2.8f,5.5f,2.8f,{.63f,.43f,.30f},4},
    {-11.5f,2.7f,4.6f,2.25f,{.80f,.62f,.41f},5}, {-9.9f,2.1f,2.9f,1.95f,{.55f,.64f,.44f},7},
    {12.8f,2.3f,3.8f,2.25f,{.49f,.57f,.38f},11}, {14.8f,2.9f,4.9f,2.5f,{.62f,.65f,.42f},13},
    {17.0f,2.5f,3.1f,2.2f,{.44f,.56f,.46f},17}, {11.1f,1.6f,1.8f,1.6f,{.73f,.51f,.39f},19} };
  struct F { float x, y, z, h; RGB c; int seed; };
  static const F fans[4] = { {-18,3.7f,4.0f,5.1f,{.65f,.34f,.30f},51}, {-8.8f,3.3f,1.3f,3.8f,{.74f,.42f,.29f},53},
                             {17.8f,3.5f,3.0f,5.2f,{.60f,.40f,.61f},57}, {9.0f,4.3f,1.1f,3.0f,{.58f,.32f,.45f},59} };
  // Far to near, as the Aquarium sorts by depth.
  for (int i = 0; i < 10; ++i) if (rocks[i].y >= 4.4f) rock(b, M, rocks[i].x, rocks[i].z, rocks[i].sx, rocks[i].sz, rocks[i].seed, false, rocks[i].y);
  for (int i = 0; i < 4; ++i) {
    Rng rng(fans[i].seed);
    fanBranch(b, M, fans[i].x, fans[i].z, 0, 0, 0, 1, fans[i].h * .30f, .105f, 4, rng, fans[i].c, fans[i].y);
  }
  for (int i = 0; i < 10; ++i) if (rocks[i].y >= 3.0f && rocks[i].y < 4.4f) rock(b, M, rocks[i].x, rocks[i].z, rocks[i].sx, rocks[i].sz, rocks[i].seed, false, rocks[i].y);
  sand(b, M, w, h);
  for (int i = 0; i < 8; ++i) plate(b, M, plates[i].x, plates[i].z, plates[i].r, plates[i].c, plates[i].seed, plates[i].y);
  Rng rr(912);
  for (int i = 0; i < 34; ++i) {
    const float x = rr.uniform(-22, 22), y = rr.uniform(-4, 6);
    const float sx = rr.uniform(.10f, .30f), sz = .07f;
    rr.next();
    if (y < 0) continue;   // the near rubble goes in front
    ellipse(b, M.X(x), M.Y(.1f), sx * M.k, fmaxf(.6f, sz * M.k * 1.6f), 1.0f, [&](float, float up, float) {
      return mul(fogged({ .49f, .50f, .40f }, y), .62f + .38f * (up > 0 ? up : 0)); });
  }

  // ---- front: near rocks, sponges, near rubble (drawn over the animals' feet) ----
  memset(s_scene.front, 0, px * 2);
  Target f{ s_scene.front, w, 0, 0, w, h, s_scene.frontA };
  for (int i = 0; i < 10; ++i) if (rocks[i].y < 3.0f) rock(f, M, rocks[i].x, rocks[i].z, rocks[i].sx, rocks[i].sz, rocks[i].seed, false, rocks[i].y);
  static const float sponges[6][5] = { {-17,-2.2f,1,2.4f,.52f}, {-16,-2.4f,.9f,1.8f,.42f}, {-18.0f,-2.3f,1,1.5f,.45f},
                                       {16.0f,-1.5f,.8f,1.7f,.48f}, {17.1f,-1.4f,.8f,2.4f,.58f}, {18.2f,-1.4f,.8f,1.5f,.4f} };
  for (int i = 0; i < 6; ++i)
    sponge(f, M, sponges[i][0], sponges[i][2], sponges[i][3], sponges[i][4],
           sponges[i][0] < 0 ? RGB{ .64f, .40f, .26f } : RGB{ .42f, .43f, .65f }, sponges[i][1]);
  Rng rr2(912);
  for (int i = 0; i < 34; ++i) {
    const float x = rr2.uniform(-22, 22), y = rr2.uniform(-4, 6);
    const float sx = rr2.uniform(.10f, .30f), sz = .07f;
    rr2.next();
    if (y >= 0) continue;
    ellipse(f, M.X(x), M.Y(.1f), sx * M.k, fmaxf(.6f, sz * M.k * 1.6f), 1.0f, [&](float, float up, float) {
      return mul(fogged({ .49f, .50f, .40f }, y), .62f + .38f * (up > 0 ? up : 0)); });
  }
  s_scene.frontTop = h;
  for (int Y = 0; Y < h && s_scene.frontTop == h; ++Y)
    for (int X = 0; X < w; ++X) if (s_scene.frontA[Y * w + X]) { s_scene.frontTop = Y; break; }
  return true;
}

// Caustic light on the sand: art.py's caustic texture formula, worked out
// once into a strip that repeats every 785 pixels (where both of the
// formula's sideways waves come round again) and slid sideways each frame.
static void buildCaustics(int rows) {
  if (s_caustic) heap_caps_free(s_caustic);
  s_caustic = (uint8_t*)heap_caps_malloc((size_t)kCausticPeriod * rows, MALLOC_CAP_SPIRAM);
  s_causticRows = s_caustic ? rows : 0;
  if (!s_caustic) return;
  for (int Y = 0; Y < rows; ++Y) {
    const float v = (Y - 6) * 6.0f;
    for (int X = 0; X < kCausticPeriod; ++X) {
      const float u = X * 1.6f;
      const float wave = fabsf(sinf(u * .075f + 2 * sinf(v * .035f)) * sinf(v * .08f + cosf(u * .04f)));
      float line = 1 - wave * 15;
      line = line > 0 ? line * line : 0;
      s_caustic[Y * kCausticPeriod + X] = (uint8_t)(line * 255);
    }
  }
}
static void caustics(Target& t, const SceneMap& M, int w, int h, float timeS) {
  const int y0 = (int)(M.floorY - 6);
  const int rows = h - (y0 < 0 ? 0 : y0);
  if (rows <= 0) return;
  if (s_causticRows != rows || !s_caustic) buildCaustics(rows);
  if (!s_caustic) return;
  const int shift = (int)(timeS * 14 / 1.6f) % kCausticPeriod;
  const RGB col = { .47f, .88f, .79f };
  for (int r = 0; r < rows; ++r) {
    const int Y = (y0 < 0 ? 0 : y0) + r;
    const float depth = (Y - M.floorY) / (h - M.floorY + 1);
    if (depth > .9f) continue;
    const float fade = .35f * (1 - (depth > 0 ? depth : 0)) / 255.0f;
    const uint8_t* row = s_caustic + r * kCausticPeriod;
    for (int X = 0; X < w; ++X) {
      const uint8_t a = row[(X + shift) % kCausticPeriod];
      if (a) plot(t, t.cx0 + X, t.cy0 + Y, col, a * fade);
    }
  }
}

void drawScene(LoRaFishP4Surface* s, uint32_t nowMs) {
  if (!s || !s->buf || s->aw <= 0 || s->ah <= 0) return;
  const int w = s->aw, h = s->ah;
  if (s_scene.w != w || s_scene.h != h || !s_scene.back) {
    if (!buildScene(w, h, s->landscape)) {
      // No memory for the cache: plain water.
      for (int Y = 0; Y < h; ++Y)
        for (int X = 0; X < w; ++X) s->buf[(s->oy + Y) * s->bw + s->ox + X] = pack(kBG);
      return;
    }
  }
  const float timeS = (nowMs % 3600000u) / 1000.0f;
  SceneMap M = sceneMap(w, h);
  M.cx += s->ox; M.floorY += s->oy;
  // 1. the still back layer
  for (int Y = 0; Y < h; ++Y)
    memcpy(s->buf + (s->oy + Y) * s->bw + s->ox, s_scene.back + Y * w, (size_t)w * 2);
  Target t{ s->buf, s->bw, s->ox, s->oy, s->ox + w, s->oy + h, nullptr };
  // 2. caustics on the sand
  SceneMap Ml = sceneMap(w, h);
  {
    Target tc = t;
    caustics(tc, Ml, w, h, timeS);
  }
  // 3. the far seagrass, swaying
  for (int i = 0; i < 8; ++i) if (kGrass[i].depthY >= 0) seagrass(t, M, kGrass[i], timeS);
  // 4. the near scenery (still), over the far grass
  for (int Y = s_scene.frontTop; Y < h; ++Y) {
    const uint8_t* a = s_scene.frontA + Y * w;
    const uint16_t* c = s_scene.front + Y * w;
    uint16_t* d = s->buf + (s->oy + Y) * s->bw + s->ox;
    for (int X = 0; X < w; ++X) {
      if (!a[X]) continue;
      if (a[X] == 255) d[X] = c[X];
      else d[X] = blend565(d[X], unpack(c[X]), a[X] / 255.0f);
    }
  }
  // 5. the near seagrass
  for (int i = 0; i < 8; ++i) if (kGrass[i].depthY < 0) seagrass(t, M, kGrass[i], timeS);
  // 6. bubble columns from the reef crevices
  static const float cols[4] = { -10.7f, -4.0f, 6.5f, 13.5f };
  for (int c = 0; c < 4; ++c) {
    for (int b = 0; b < 3; ++b) {
      const float period = 5.0f + c * .7f;
      float p = fmodf(timeS / period + b / 3.0f + c * .19f, 1.0f);
      const float bx = M.X(cols[c]) + sinf(timeS * 1.3f + b + c) * M.k * .15f;
      const float by = M.floorY - M.k * 2.5f - p * (M.floorY - s->oy - M.k * 3.0f);
      const float r = M.k * (.12f + .05f * b) * (.7f + .6f * p);
      if (bx < s->ox || bx >= s->ox + w) continue;
      drawBubble(s, (int)bx, (int)by, r);
    }
  }
}

// ---- Life art: the egg and the memorial (LoRagotchi-DX v1.2.0, drawn smooth) ----
int sandLineY(LoRaFishP4Surface* s) {
  if (!s) return 0;
  return s->oy + (int)sceneMap(s->aw, s->ah).floorY;
}

// A curled fry inside the egg: a tapering body bent round the yolk, head first.
static void eggFry(Target& t, float cx, float cy, float r, float grow, float wiggle, const RGB& body) {
  const float rr = r * .58f, span = (2.6f + 1.4f * grow) + wiggle;   // radians of curl
  const float a0 = 3.55f + wiggle * .5f;
  const int N = 48;
  for (int i = N; i >= 0; --i) {
    const float f = i / (float)N, ang = a0 + span * f;
    const float rad = r * (.15f * (1 - f) + .035f) * (.75f + .25f * grow);
    ellipseFlat(t, cx + rr * cosf(ang), cy + rr * sinf(ang), rad, rad, body, .92f);
  }
  for (int i = N / 2; i <= N; ++i) {   // a fine fin fringe along the tail
    const float f = i / (float)N, ang = a0 + span * f;
    ellipseFlat(t, cx + (rr + r * .06f) * cosf(ang), cy + (rr + r * .06f) * sinf(ang), r * .04f, r * .04f,
                mix(body, { 1, 1, 1 }, .35f), .5f);
  }
  const float hx = cx + rr * cosf(a0), hy = cy + rr * sinf(a0), er = r * (.07f + .05f * grow);
  ellipseFlat(t, hx, hy, er, er, { .07f, .08f, .11f });
  ellipseFlat(t, hx - er * .3f, hy - er * .35f, er * .32f, er * .32f, { .92f, .95f, 1 });
}

// A tiny hatched fish, swimming up out of the opened egg.
static void eggHatchling(Target& t, float cx, float cy, float r, const RGB& body, float timeS) {
  const float L = r * .55f, wag = sinf(timeS * 14) * .12f;
  const float tx[3] = { cx - L * .45f, cx - L * .95f, cx - L * .95f };
  const float ty[3] = { cy, cy - L * (.32f + wag), cy + L * (.32f - wag) };
  polygon(t, tx, ty, 3, mix(body, { 1, 1, 1 }, .2f), .9f);
  ellipseLit(t, cx, cy, L * .5f, L * .24f, body);
  ellipseFlat(t, cx + L * .28f, cy - L * .05f, L * .07f, L * .07f, { .07f, .08f, .11f });
}

void drawEgg(LoRaFishP4Surface* s, int cxi, int baseY, const EggArt& e) {
  if (!s || !s->buf || e.r < 3) return;
  Target t{ s->buf, s->bw, 0, 0, s->bw, s->bh, nullptr };
  const float r = e.r, timeS = (e.timeMs % 3600000u) / 1000.0f;
  const float grow = e.progress > 100 ? 1.0f : e.progress / 100.0f;
  const RGB tint = unpack(e.tint);
  const RGB amber = mix({ 1.0f, .74f, .40f }, tint, .35f);
  const RGB rim = mix({ 1.0f, .52f, .22f }, tint, .35f);
  // Bob gently on the sand; restless near hatching; a hard wobble as it opens.
  float wob = sinf(timeS * 1.7f) * .03f * r;
  if (e.progress >= 80) wob += sinf(timeS * 9.0f) * .035f * r;
  if (e.hatchPhase == 0) wob = sinf(timeS * 16.0f) * .08f * r;
  const float cx = cxi + wob, cy = baseY - r * .94f;
  if (e.shadow) ellipseFlat(t, cxi, baseY + r * .02f, r * .95f, r * .2f, { .04f, .07f, .06f }, .35f);

  const bool opened = e.hatchPhase >= 1;
  // The jelly: see-through in the middle, denser at the rim; a Mystery egg is cloudy.
  {
    const float split = opened ? (e.hatchPhase * .14f * r) : 0;   // halves part as it opens
    const int x0 = (int)floorf(cx - r - split - 2), x1 = (int)ceilf(cx + r + split + 2);
    const int y0 = (int)floorf(cy - r - 2), y1 = (int)ceilf(cy + r + 2);
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        float dx = x + .5f - cx, dy = y + .5f - cy;
        if (opened) {   // the two halves slide apart; later only the lower cradle stays
          if (fabsf(dx) < split) continue;
          dx += dx < 0 ? split : -split;
          if (e.hatchPhase >= 3 && dy < -r * .15f) continue;
        }
        const float d = sqrtf(dx * dx + dy * dy);
        if (d > r + 1) continue;
        const float cov = d < r ? 1 : (r + 1 - d);
        const float q = d / r, nz = sqrtf(q < 1 ? 1 - q * q : 0), edge = 1 - nz;
        RGB c = mix(amber, rim, edge);
        float a = .30f + .55f * powf(edge, 1.6f);
        if (e.mystery) { c = mix({ .96f, .93f, .88f }, c, .45f); a = .62f + .3f * edge; }
        if (opened) a *= (e.hatchPhase >= 4 ? .45f : .85f);
        plot(t, x, y, c, a * cov);
      }
    }
  }
  if (!opened) {
    if (!e.mystery) {
      // Yolk with its oil droplet, then the fry once it has started to form.
      ellipseLit(t, cx, cy + r * .08f, r * .40f, r * .38f, mix({ 1, .66f, .14f }, tint, .15f), .85f);
      ellipseFlat(t, cx + r * .12f, cy - r * .02f, r * .09f, r * .09f, { 1, .93f, .62f }, .95f);
      if (e.progress >= 8) {
        const float wiggle = sinf(timeS * (e.progress >= 80 ? 6.0f : 1.4f)) * (e.progress >= 80 ? .22f : .08f);
        eggFry(t, cx, cy, r, grow, wiggle, mix({ .78f, .66f, .55f }, tint, .25f));
      }
    } else {
      // Mystery egg: a soft "?" in place of the fry.
      const float qx[6] = { cx - r * .22f, cx - r * .14f, cx + r * .10f, cx + r * .20f, cx + r * .02f, cx };
      const float qy[6] = { cy - r * .28f, cy - r * .44f, cy - r * .44f, cy - r * .22f, cy - r * .02f, cy + r * .14f };
      thickLine(t, qx, qy, 6, r * .11f, mix(rim, { .3f, .2f, .1f }, .5f), .9f);
      ellipseFlat(t, cx, cy + r * .36f, r * .07f, r * .07f, mix(rim, { .3f, .2f, .1f }, .5f), .9f);
    }
    // The membrane: a thin bright ring, and the light's highlight.
    for (int k = 0; k < 2; ++k) {
      const float rr = r - .8f - k * .9f;
      const int n = (int)(rr * 6.3f);
      for (int i = 0; i < n; ++i) {
        const float ang = i * 6.2832f / n;
        plot(t, (int)(cx + rr * cosf(ang)), (int)(cy + rr * sinf(ang)), { 1, .9f, .72f }, k ? .25f : .45f);
      }
    }
    ellipseFlat(t, cx - r * .38f, cy - r * .42f, r * .20f, r * .13f, { 1, 1, .97f }, .75f);
    ellipseFlat(t, cx + r * .30f, cy + r * .40f, r * .07f, r * .05f, { 1, 1, .97f }, .35f);
  } else {
    // Opening: the fry straightens and swims up out of the egg.
    const float rise = (e.hatchPhase - 1) * .42f * r;
    eggHatchling(t, cx, cy - rise, r, mix({ .80f, .68f, .56f }, tint, .3f), timeS);
  }
}

// Memorial stone shapes, as an inside test in stone units (u: -1..1 across, v: 0 base .. 1 top).
static bool memorialInside(unsigned variant, float u, float v) {
  if (v < 0 || v > 1) return false;
  if (v < .1f) return fabsf(u) <= 1.0f;                       // the plinth
  switch (variant % 3) {
    case 0: {                                                  // rounded headstone
      const float w = .78f;
      if (v < .66f) return fabsf(u) <= w;
      const float dv = (v - .66f) / .34f;
      return u * u / (w * w) + dv * dv <= 1;
    }
    case 1: {                                                  // stepped obelisk with a point
      if (v < .16f) return fabsf(u) <= .78f;
      if (v < .82f) return fabsf(u) <= .52f - (v - .16f) * .22f;
      return fabsf(u) <= (1 - v) / .18f * .37f;
    }
    default: {                                                 // winged heart on a pillar
      if (v < .44f) return fabsf(u) <= .34f;                   // the pillar
      const float hu = u / .62f, hv = (v - .44f) / .56f * 2.3f - 1.05f;   // heart, y up
      const float a = hu * hu + hv * hv - 1;
      if (a * a * a - hu * hu * hv * hv * hv <= 0) return true;
      const float wu = (fabsf(u) - .86f) / .2f, wv = (v - .78f) / .12f;   // little wings
      return wu * wu + wv * wv <= 1;
    }
  }
}

int drawMemorial(LoRaFishP4Surface* s, int cx, int baseY, float height, unsigned variant, uint16_t ornament) {
  if (!s || !s->buf || height < 6) return baseY;
  Target t{ s->buf, s->bw, 0, 0, s->bw, s->bh, nullptr };
  const float H = height, W = height * .42f;                  // half width at u = 1
  ellipseFlat(t, cx, baseY + H * .01f, W * 1.25f, H * .07f, { .04f, .07f, .06f }, .35f);
  const RGB stone = { .60f, .62f, .64f }, dark = { .36f, .38f, .41f };
  const RGB orn = unpack(ornament);
  const bool heart = (variant % 3) == 2;
  for (int y = (int)(baseY - H - 1); y <= baseY; ++y) {
    for (int x = (int)(cx - W - 1); x <= (int)(cx + W + 1); ++x) {
      int hits = 0, lit = 0;
      for (int sy = 0; sy < 2; ++sy) for (int sx = 0; sx < 2; ++sx) {
        const float u = (x + .25f + sx * .5f - cx) / W, v = (baseY - (y + .25f + sy * .5f)) / H;
        if (memorialInside(variant, u, v)) { ++hits; if (!memorialInside(variant, u - .1f, v)) ++lit; }
      }
      if (!hits) continue;
      const float u = (x + .5f - cx) / W, v = (baseY - (y + .5f)) / H;
      RGB c = mix(dark, stone, .55f + .45f * (1 - (u + 1) * .5f));  // lit from the left
      if (lit) c = mix(c, { .85f, .87f, .88f }, .5f);                // bright left bevel
      if (heart && v > .44f && fabsf(u) < .74f) c = mix(c, orn, .6f); // the heart in the pet's colour
      if (v < .1f) c = mul(c, .82f);                                 // the plinth a shade darker
      plot(t, x, y, c, hits / 4.0f);
    }
  }
  // The pet's colour as a small ornament (on the heart, its colour is the heart).
  if (!heart) {
    const float oy = baseY - H * ((variant % 3) == 1 ? .74f : .80f), orr = H * .05f;
    ellipseFlat(t, cx - orr * .7f, oy, orr, orr, orn);
    ellipseFlat(t, cx + orr * .7f, oy, orr, orr, orn);
    const float hx[3] = { cx - orr * 1.6f, cx + orr * 1.6f, cx };
    const float hy[3] = { oy + orr * .2f, oy + orr * .2f, oy + orr * 2.0f };
    polygon(t, hx, hy, 3, orn, 1);
  }
  return heart ? (int)(baseY - H * .3f) : (int)(baseY - H * .45f);
}

}  // namespace LoRaFishAquariumArt

#endif  // CONFIG_MECK_LORAFISH
