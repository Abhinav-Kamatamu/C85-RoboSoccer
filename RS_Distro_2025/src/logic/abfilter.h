/***************************************************
 CSC C85 RoboSoccer - alpha-beta tracker for the ball and the opponent (position + velocity)

 Vision gives a position per frame; the velocity perception.c reports is the 1-frame difference, so it is noisy (a stationary ball reads 5-15 cm/s, with single-frame spikes of
 50-100 cm/s). This is a constant-velocity alpha-beta filter with
   * gains that grow with the innovation (a strike or a bounce changes the velocity abruptly: a fixed small gain would lag 0.1 s behind it),
   * a glitch gate (an innovation of AB_JUMP_CM or more is ignored unless the next frame confirms it, then it restarts: ball picked up and put down),
   * a restart after AB_GAP_S without a sighting.
 Header-only and pure so .local/new/tests/test_abfilter.c can replay it on the real logs.
***************************************************/
#ifndef LOGIC_ABFILTER_H
#define LOGIC_ABFILTER_H

#include "world.h"
#include "config.h"
#include <math.h>

typedef struct { int init; double t; Vec2 p, v; int jump_n; Vec2 jump_p; Vec2 zs[3]; double zt[3]; int nz; } AbFilter;   // zs/zt: the last three sightings (median-of-3 glitch removal)

static inline void ab_reset(AbFilter *f) { f->init = 0; f->jump_n = 0; f->v = (Vec2){0, 0}; f->nz = 0; }

// valid = a sighting z at time now. Returns the filtered velocity (and position through *p_out). With no sighting it returns the last velocity (the caller decides what a lost object means).
static inline Vec2 ab_core(AbFilter *f, double now, int valid, Vec2 z, Vec2 *p_out) {
    if (!valid) { if (f->init && now - f->t > AB_GAP_S) ab_reset(f); if (p_out) *p_out = f->p; return f->v; }
    if (!f->init || now - f->t > AB_GAP_S || now <= f->t) { f->init = 1; f->t = now; f->p = z; f->v = (Vec2){0, 0}; f->jump_n = 0; if (p_out) *p_out = z; return f->v; }
    double dt = now - f->t; if (dt > 0.2) dt = 0.2;
    Vec2 pred = {f->p.x + f->v.x * dt, f->p.y + f->v.y * dt};
    Vec2 r = {z.x - pred.x, z.y - pred.y}; double rn = hypot(r.x, r.y);
    if (rn > AB_JUMP_CM) {
        if (f->jump_n > 0 && hypot(z.x - f->jump_p.x, z.y - f->jump_p.y) < 6.0) { f->p = z; f->v = (Vec2){0, 0}; f->t = now; f->jump_n = 0; if (p_out) *p_out = z; return f->v; }   // confirmed: restart here
        f->jump_n = 1; f->jump_p = z; f->t = now; f->p = pred; if (p_out) *p_out = pred; return f->v;                                                                            // a glitch: coast
    }
    f->jump_n = 0;
    double g = (rn - AB_GATE_LO_CM) / (AB_GATE_HI_CM - AB_GATE_LO_CM); g = g < 0 ? 0 : (g > 1 ? 1 : g);
    double a = AB_ALPHA + g * (AB_ALPHA_MAN - AB_ALPHA), b = (AB_BETA + g * (AB_BETA_MAN - AB_BETA)) * 30.0;   // beta is defined per 30 fps frame (beta/dt with beta scaled by dt*30 = 30*beta): converts the innovation (cm) to a velocity correction (cm/s)
    f->p.x = pred.x + a * r.x; f->p.y = pred.y + a * r.y;
    f->v.x += b * r.x; f->v.y += b * r.y; f->t = now;
    if (p_out) *p_out = f->p;
    return f->v;
}

static inline double ab_med3(double a, double b, double c) { double lo = a < b ? a : b, hi = a < b ? b : a; return c < lo ? lo : (c > hi ? hi : c); }

// The public entry: a median of the last three sightings removes the single-frame glitches (3-4 cm spikes in the real logs) BEFORE the filter, at the price of one frame (33 ms) of delay, which is
// extrapolated away with the filtered velocity. Real strikes persist for many frames, so they pass the median unchanged and the filter can use aggressive gains on them.
static inline Vec2 ab_update(AbFilter *f, double now, int valid, Vec2 z, Vec2 *p_out) {
    if (!valid) return ab_core(f, now, 0, z, p_out);
    if (f->nz > 0 && now - f->zt[f->nz - 1] > AB_GAP_S) { ab_reset(f); }
    if (f->nz == 3) { f->zs[0] = f->zs[1]; f->zs[1] = f->zs[2]; f->zt[0] = f->zt[1]; f->zt[1] = f->zt[2]; f->nz = 2; }
    f->zs[f->nz] = z; f->zt[f->nz] = now; f->nz++;
    if (f->nz < 3) { if (p_out) *p_out = z; return (Vec2){0, 0}; }          // not enough history for a median yet: raw position, no velocity claim
    Vec2 zm = {ab_med3(f->zs[0].x, f->zs[1].x, f->zs[2].x), ab_med3(f->zs[0].y, f->zs[1].y, f->zs[2].y)}; double tm = f->zt[1];
    Vec2 pc; Vec2 v = ab_core(f, tm, 1, zm, &pc);
    if (p_out) *p_out = (Vec2){pc.x + v.x * (now - tm), pc.y + v.y * (now - tm)};
    return v;
}

#endif
