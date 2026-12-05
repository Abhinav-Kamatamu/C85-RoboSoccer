/***************************************************
 Colour-calibration sampling statistics (header-only so it can be unit-tested without the camera).
 Replaces the old "average 5x5 RGB then convert" sample, which (a) never excluded highlights (CAL_CLIP_THRESH was 2500 but pixels are 8-bit),
 (b) used one tiny patch, (c) recorded only a hue, so a calibration that could never work (too pale / too dark for the saturation threshold) was accepted silently.
***************************************************/
#ifndef CALSTATS_H
#define CALSTATS_H
#include <math.h>

typedef struct {
    int n_used, n_total;      // pixels that passed the clip/dark/pale filters, pixels in the patch
    double hue;               // circular mean hue of the used pixels, radians [0, 2pi)
    double hue_sd;            // circular standard deviation, radians
    double sat, val;          // mean saturation / value of the used pixels
    double sat_lo;            // 10th-percentile saturation (what the weakest good pixels look like)
} CalStats;

static inline void cal_rgb2hsv(double R, double G, double B, double *H, double *S, double *V) {   // R,G,B in [0,1]; H radians; standard conversion
    double mx = R > G ? (R > B ? R : B) : (G > B ? G : B), mn = R < G ? (R < B ? R : B) : (G < B ? G : B), C = mx - mn, h = 0;
    if (C > 0) { if (mx == R) { h = (G - B) / C; if (h < 0) h += 6.0; } else if (mx == G) h = (B - R) / C + 2.0; else h = (R - G) / C + 4.0; }
    *H = h * 60.0 * M_PI / 180.0; *V = mx; *S = mx > 0 ? C / mx : 0;
}

// buf: sx*sy*3 unsigned bytes RGB. Pixels with any channel >= clip (highlights), V < min_v (too dark: hue is noise) or S < min_s (too pale) are skipped.
// Returns n_used (0 = nothing usable).
static inline int cal_patch_stats(const unsigned char *buf, int sx, int sy, int cx, int cy, int radius, int clip, double min_s, double min_v, CalStats *o) {
    double sc = 0, ss = 0, Ssum = 0, Vsum = 0; int n = 0, tot = 0; double sats[1024]; int ns = 0;
    o->n_used = o->n_total = 0; o->hue = o->hue_sd = o->sat = o->val = o->sat_lo = 0;
    for (int dy = -radius; dy <= radius; dy++) for (int dx = -radius; dx <= radius; dx++) {
        int x = cx + dx, y = cy + dy; if (x < 0 || y < 0 || x >= sx || y >= sy) continue;
        const unsigned char *p = buf + ((long)x + (long)y * sx) * 3; tot++;
        if (p[0] >= clip || p[1] >= clip || p[2] >= clip) continue;
        double H, S, V; cal_rgb2hsv(p[0] / 255.0, p[1] / 255.0, p[2] / 255.0, &H, &S, &V);
        if (V < min_v || S < min_s) continue;
        sc += cos(H); ss += sin(H); Ssum += S; Vsum += V; n++;
        if (ns < 1024) sats[ns++] = S;
    }
    o->n_total = tot; o->n_used = n; if (n == 0) return 0;
    double Rbar = sqrt(sc * sc + ss * ss) / n; if (Rbar > 0.999999) Rbar = 0.999999;
    o->hue = atan2(ss, sc); if (o->hue < 0) o->hue += 2 * M_PI;
    o->hue_sd = sqrt(-2.0 * log(Rbar)); o->sat = Ssum / n; o->val = Vsum / n;
    for (int i = 1; i < ns; i++) { double v = sats[i]; int j = i - 1; while (j >= 0 && sats[j] > v) { sats[j + 1] = sats[j]; j--; } sats[j + 1] = v; }   // insertion sort (<= 1024)
    o->sat_lo = sats[(int)(0.10 * (ns - 1))];
    return n;
}

// Angular tolerance (as a cosine threshold) for a colour with circular sd `sd` (rad): 3 sd + 4 deg margin, clamped to 8..25 degrees.
static inline double cal_angle_cos(double sd) {
    double deg = 3.0 * sd * 180.0 / M_PI + 4.0; if (deg < 8.0) deg = 8.0; if (deg > 25.0) deg = 25.0;
    return cos(deg * M_PI / 180.0);
}
#endif
