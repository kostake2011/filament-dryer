// Минимальная графика для экрана 160x128: буфер кадра RGB565, примитивы, кириллические шрифты,
// сглаженные цифры и иконки. Не зависит от Adafruit_GFX (кроме вывода буфера на экран).
#pragma once
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "gfx_data.h"

#define FB_W 160
#define FB_H 128

static uint16_t fb[FB_W * FB_H];

// ---------------------------------------------------------------- цвета
static inline constexpr uint16_t RGB565c(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// смешивание: t=0 -> a, t=255 -> b
static inline uint16_t gMix565(uint16_t a, uint16_t b, uint8_t t) {
  uint32_t ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  uint32_t br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  uint32_t r  = (ar * (255 - t) + br * t) / 255;
  uint32_t g  = (ag * (255 - t) + bg * t) / 255;
  uint32_t bl = (ab * (255 - t) + bb * t) / 255;
  return (uint16_t)((r << 11) | (g << 5) | bl);
}

// ---------------------------------------------------------------- примитивы
static inline void gPx(int x, int y, uint16_t c) {
  if ((unsigned)x < FB_W && (unsigned)y < FB_H) fb[y * FB_W + x] = c;
}

static void gFill(uint16_t c) {
  for (int i = 0; i < FB_W * FB_H; i++) fb[i] = c;
}

static void gRect(int x, int y, int w, int h, uint16_t c) {
  int x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y;
  int x1 = x + w > FB_W ? FB_W : x + w, y1 = y + h > FB_H ? FB_H : y + h;
  for (int yy = y0; yy < y1; yy++)
    for (int xx = x0; xx < x1; xx++) fb[yy * FB_W + xx] = c;
}

static void gHLine(int x, int y, int w, uint16_t c) { gRect(x, y, w, 1, c); }
static void gVLine(int x, int y, int h, uint16_t c) { gRect(x, y, 1, h, c); }

// закруглённый прямоугольник (залитый)
static void gRRect(int x, int y, int w, int h, int r, uint16_t c) {
  if (w <= 0 || h <= 0) return;
  if (r * 2 > h) r = h / 2;
  if (r * 2 > w) r = w / 2;
  for (int dy = 0; dy < h; dy++) {
    int inset = 0;
    int d = -1;
    if (dy < r) d = r - dy;
    else if (dy >= h - r) d = dy - (h - r) + 1;
    if (d > 0) {
      float s = (float)r * r - (float)(d - 0.5f) * (d - 0.5f);
      int dx = (int)sqrtf(s > 0 ? s : 0);
      inset = r - dx;
    }
    gHLine(x + inset, y + dy, w - 2 * inset, c);
  }
}

// закруглённая рамка 1 px
static void gRRectOutline(int x, int y, int w, int h, int r, uint16_t c, uint16_t inner) {
  gRRect(x, y, w, h, r, c);
  gRRect(x + 1, y + 1, w - 2, h - 2, r > 0 ? r - 1 : 0, inner);
}

// залитый круг
static void gCirc(int cx, int cy, int r, uint16_t c) {
  float rr = (r + 0.5f) * (r + 0.5f);
  for (int dy = -r; dy <= r; dy++) {
    int dx = (int)sqrtf(rr - (float)dy * dy);
    gHLine(cx - dx, cy + dy, 2 * dx + 1, c);
  }
}

// окружность 1 px
static void gRing(int cx, int cy, int r, uint16_t c) {
  for (int dy = -r - 1; dy <= r + 1; dy++)
    for (int dx = -r - 1; dx <= r + 1; dx++) {
      int d2 = dx * dx + dy * dy;
      if (d2 >= r * r - r && d2 <= r * r + r) gPx(cx + dx, cy + dy, c);
    }
}

// дуга-сектор (кольцо) толщиной r1-r0, углы в градусах от 12 часов по часовой
static void gArc(int cx, int cy, int r0, int r1, float a0, float a1, uint16_t c) {
  if (a1 <= a0) return;
  int n = (int)((a1 - a0) * 2.0f);
  if (n < 1) n = 1;
  for (int i = 0; i <= n; i++) {
    float a = (a0 + (a1 - a0) * (float)i / (float)n - 90.0f) * 0.0174533f;
    float ca = cosf(a), sa = sinf(a);
    for (int r = r0; r <= r1; r++)
      gPx(cx + (int)lroundf(r * ca), cy + (int)lroundf(r * sa), c);
  }
}

static void gLine(int x0, int y0, int x1, int y1, uint16_t c) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    gPx(x0, y0, c);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

// залитый треугольник
static void gTri(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c) {
  int minx = x0 < x1 ? (x0 < x2 ? x0 : x2) : (x1 < x2 ? x1 : x2);
  int maxx = x0 > x1 ? (x0 > x2 ? x0 : x2) : (x1 > x2 ? x1 : x2);
  int miny = y0 < y1 ? (y0 < y2 ? y0 : y2) : (y1 > y2 ? y1 : y2);
  int maxy = y0 > y1 ? (y0 > y2 ? y0 : y2) : (y1 > y2 ? y1 : y2);
  int area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
  if (area == 0) return;
  for (int y = miny; y <= maxy; y++)
    for (int x = minx; x <= maxx; x++) {
      int w0 = (x1 - x0) * (y - y0) - (x - x0) * (y1 - y0);
      int w1 = (x2 - x1) * (y - y1) - (x - x1) * (y2 - y1);
      int w2 = (x0 - x2) * (y - y2) - (x - x2) * (y0 - y2);
      if (area > 0) { if (w0 >= 0 && w1 >= 0 && w2 >= 0) gPx(x, y, c); }
      else          { if (w0 <= 0 && w1 <= 0 && w2 <= 0) gPx(x, y, c); }
    }
}

// горизонтальный градиент
static void gGradH(int x, int y, int w, int h, uint16_t c1, uint16_t c2) {
  for (int i = 0; i < w; i++) {
    uint16_t c = gMix565(c1, c2, (uint8_t)(255 * i / (w > 1 ? w - 1 : 1)));
    gVLine(x + i, y, h, c);
  }
}

// полоса прогресса со скруглением; frac 0..1
static void gBar(int x, int y, int w, int h, float frac, uint16_t fg, uint16_t track) {
  if (frac < 0) frac = 0;
  if (frac > 1) frac = 1;
  gRRect(x, y, w, h, h / 2, track);
  int fw = (int)(w * frac + 0.5f);
  if (fw > 0) {
    if (fw < h) fw = h;
    gRRect(x, y, fw, h, h / 2, fg);
  }
}

// ---------------------------------------------------------------- текст (UTF-8, кириллица)
struct BmFont { uint8_t w, h; const uint8_t* data; };
static const BmFont FT_TINY = { 5, 8,  F_5X8 };
static const BmFont FT_MED  = { 6, 13, F_6X13 };
static const BmFont FT_BOLD = { 6, 13, F_6X13B };

static int glyphIdx(uint32_t cp) {
  if (cp >= 0x20 && cp <= 0x7E) return (int)(cp - 0x20);
  if (cp >= 0x410 && cp <= 0x44F) return 95 + (int)(cp - 0x410);
  if (cp == 0x401) return 159;
  if (cp == 0x451) return 160;
  if (cp == 0xB0) return 161;
  if (cp == 0xB7) return 162;
  return '?' - 0x20;
}

static uint32_t nextCp(const char*& s) {
  uint8_t c = (uint8_t)*s++;
  if (c < 0x80) return c;
  if ((c & 0xE0) == 0xC0) {
    uint8_t c2 = (uint8_t)*s;
    if (c2) { s++; return ((uint32_t)(c & 0x1F) << 6) | (c2 & 0x3F); }
    return '?';
  }
  int extra = ((c & 0xF0) == 0xE0) ? 2 : (((c & 0xF8) == 0xF0) ? 3 : 0);
  for (int i = 0; i < extra && *s; i++) s++;
  return '?';
}

static int gTextW(const BmFont& f, const char* s) {
  int n = 0;
  const char* p = s;
  while (*p) { nextCp(p); n++; }
  return n * f.w;
}

static int gText(int x, int y, const BmFont& f, uint16_t col, const char* s) {
  while (*s) {
    uint32_t cp = nextCp(s);
    const uint8_t* g = f.data + glyphIdx(cp) * f.h;
    for (int row = 0; row < f.h; row++) {
      uint8_t bits = g[row];
      if (!bits) continue;
      for (int cx = 0; cx < f.w; cx++)
        if (bits & (0x80 >> cx)) gPx(x + cx, y + row, col);
    }
    x += f.w;
  }
  return x;
}

static void gTextR(int xr, int y, const BmFont& f, uint16_t col, const char* s) {
  gText(xr - gTextW(f, s), y, f, col, s);
}

static void gTextC(int xc, int y, const BmFont& f, uint16_t col, const char* s) {
  gText(xc - gTextW(f, s) / 2, y, f, col, s);
}

// ---------------------------------------------------------------- сглаженные цифры
struct AFont { const char* chars; const uint16_t* off; const uint8_t* w; uint8_t h; const uint8_t* data; };
static const AFont AF_BIG = { BIG_CHARS, BIG_OFF, BIG_W, BIG_H, BIG_DATA };
static const AFont AF_MID = { MID_CHARS, MID_OFF, MID_W, MID_H, MID_DATA };

static int gATextW(const AFont& f, const char* s) {
  int w = 0;
  for (const char* p = s; *p; p++) {
    const char* c = strchr(f.chars, *p);
    if (c) w += f.w[c - f.chars];
  }
  return w;
}

static int gAText(int x, int y, const AFont& f, uint16_t fg, const char* s) {
  for (const char* p = s; *p; p++) {
    const char* c = strchr(f.chars, *p);
    if (!c) continue;
    int i = (int)(c - f.chars);
    int w = f.w[i];
    const uint8_t* d = f.data + f.off[i];
    for (int row = 0; row < f.h; row++)
      for (int col = 0; col < w; col++) {
        uint8_t a = d[row * w + col];
        if (!a) continue;
        int xx = x + col, yy = y + row;
        if ((unsigned)xx >= FB_W || (unsigned)yy >= FB_H) continue;
        fb[yy * FB_W + xx] = (a == 255) ? fg : gMix565(fb[yy * FB_W + xx], fg, a);
      }
    x += w;
  }
  return x;
}

static void gATextC(int xc, int y, const AFont& f, uint16_t fg, const char* s) {
  gAText(xc - gATextW(f, s) / 2, y, f, fg, s);
}

// ---------------------------------------------------------------- иконки
static void gIcon(int x, int y, const char* const* rows, int n, uint16_t c) {
  for (int r = 0; r < n; r++)
    for (int i = 0; rows[r][i]; i++)
      if (rows[r][i] == '#') gPx(x + i, y + r, c);
}

static const char* const ICO_FLAME[] = {
  "......#....",
  ".....##....",
  ".....###...",
  "....####...",
  "...#####.#.",
  "...######.#",
  "..#########",
  ".####.#####",
  ".###...####",
  ".###...####",
  ".####.#####",
  "..#########",
  "...#######.",
};

static const char* const ICO_DROP[] = {
  "....#....",
  "....#....",
  "...###...",
  "...###...",
  "..#####..",
  "..#####..",
  ".#######.",
  ".#######.",
  "#########",
  "#########",
  ".#######.",
  "..#####..",
  "...###...",
};

static const char* const ICO_CHECK[] = {
  "..........#",
  ".........##",
  "........##.",
  ".#.....##..",
  ".##...##...",
  "..##.##....",
  "...###.....",
  "....#......",
};

static const char* const ICO_PLAY[] = {
  "#.......",
  "###.....",
  "#####...",
  "#######.",
  "#######.",
  "#####...",
  "###.....",
  "#.......",
};

static const char* const ICO_STOP[] = {
  "........",
  ".######.",
  ".######.",
  ".######.",
  ".######.",
  ".######.",
  ".######.",
  "........",
};

static const char* const ICO_BOX[] = {
  "########",
  "#..##..#",
  "#..##..#",
  "########",
  "#......#",
  "#......#",
  "#......#",
  "########",
};

static const char* const ICO_THERM[] = {
  "...##...",
  "...##...",
  "...##...",
  "...##...",
  "...##...",
  "..####..",
  ".######.",
  "..####..",
};

static const char* const ICO_SLIDERS[] = {
  ".##.....",
  ".##.....",
  "########",
  "......##",
  "......##",
  "########",
  "##......",
  "########",
};

static const char* const ICO_BUG[] = {
  ".#....#.",
  "..#..#..",
  ".######.",
  "#.####.#",
  ".######.",
  "#.####.#",
  "..####..",
  ".#....#.",
};

static const char* const ICO_BACK[] = {
  "....#...",
  "...##...",
  "..###...",
  "########",
  "..###...",
  "...##...",
  "....#...",
  "........",
};

static const char* const ICO_HOURGLASS[] = {
  "########",
  "#......#",
  ".#....#.",
  "..#..#..",
  ".#....#.",
  "#......#",
  "########",
  "........",
};

static void drawFlame(int x, int y, uint16_t c) { gIcon(x, y, ICO_FLAME, 13, c); }
static void drawDrop(int x, int y, uint16_t c)  { gIcon(x, y, ICO_DROP, 13, c); }

// шестерёнка
static void drawGear(int cx, int cy, uint16_t c, uint16_t bg) {
  gRing(cx, cy, 4, c);
  for (int k = 0; k < 8; k++) {
    float a = k * 0.785398f;
    int x1 = cx + (int)lroundf(4.0f * cosf(a));
    int y1 = cy + (int)lroundf(4.0f * sinf(a));
    int x2 = cx + (int)lroundf(6.0f * cosf(a));
    int y2 = cy + (int)lroundf(6.0f * sinf(a));
    gLine(x1, y1, x2, y2, c);
  }
  gPx(cx, cy, bg);
}

// круговая стрелка (сброс)
static void drawReset(int cx, int cy, uint16_t c) {
  for (int a = 40; a <= 320; a += 6) {
    float rad = a * 0.0174533f;
    int px = cx + (int)lroundf(5.0f * cosf(rad));
    int py = cy + (int)lroundf(5.0f * sinf(rad));
    gPx(px, py, c);
    gPx(px - 1, py, c);
  }
  gTri(cx + 1, cy - 7, cx + 7, cy - 5, cx + 2, cy - 1, c);
}

// вентилятор: 4 лопасти, угол в градусах
static void drawFan(int cx, int cy, int r, int deg, uint16_t c, uint16_t hub) {
  for (int k = 0; k < 4; k++) {
    float a = (deg + 90 * k) * 0.0174533f;
    float b = a + 1.0f;
    int x1 = cx + (int)lroundf(r * cosf(a)),         y1 = cy + (int)lroundf(r * sinf(a));
    int x2 = cx + (int)lroundf(r * 0.85f * cosf(b)), y2 = cy + (int)lroundf(r * 0.85f * sinf(b));
    gTri(cx, cy, x1, y1, x2, y2, c);
  }
  gCirc(cx, cy, 1, hub);
}

// заслонка: закрыта - горизонтальные пластины, открыта - наклонные
static void drawVent(int x, int y, bool open, uint16_t c) {
  gRect(x, y, 14, 1, c);
  gRect(x, y + 10, 14, 1, c);
  gVLine(x, y, 11, c);
  gVLine(x + 13, y, 11, c);
  for (int k = 0; k < 3; k++) {
    int yy = y + 2 + k * 3;
    if (open) gLine(x + 2, yy + 2, x + 11, yy - 1, c);
    else      gHLine(x + 2, yy + 1, 10, c);
  }
}

static void drawClock(int cx, int cy, uint16_t c) {
  gRing(cx, cy, 5, c);
  gVLine(cx, cy - 3, 4, c);
  gHLine(cx, cy, 3, c);
}

static void drawWarn(int x, int y, uint16_t c, uint16_t fg) {   // треугольник 30x26 с "!"
  gTri(x + 15, y, x, y + 26, x + 30, y + 26, c);
  gRect(x + 14, y + 8, 3, 9, fg);
  gRect(x + 14, y + 20, 3, 3, fg);
}