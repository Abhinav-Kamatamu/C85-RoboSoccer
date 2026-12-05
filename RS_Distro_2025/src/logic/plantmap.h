/***************************************************
 CSC C85 RoboSoccer - measured V5 open-loop plant map (ident runs A x3 + B, 2026-12-04, 7.1-7.3 V battery)

 Forward  (wheel powers -> steady motion)  plantmap_v_ss / plantmap_w_ss
 Inverse  (wanted v, w -> wheel powers)     plantmap_v_to_power / plantmap_w_to_power
 Both are STARTING VALUES: the brain's online gain adaptation (soccer.c kv/kw) corrects a wrong overall gain.

 Measured (pooled n=196 events, fit RMSE ~1.3 cm/s and 0.15-0.18 rad/s):
   straight drive : v = 0.628*(|u|-10.5) cm/s forward, 0.595*(|u|-7.6) reverse (R2 0.99); max ~57 cm/s at 100
   in-place spin  : |d| 15->0.15, 20->0.51, 25->0.90, 30->1.29, 40->2.09, 60->3.67, 100->4.58 rad/s  (d = (pl-pr)/2; saturates ~4.6)
   turning while driving (arcs, |t|>=30): w ~= 0.08*(|d|-5.4) rad/s, i.e. ~1.5x more yaw per unit differential than in-place
   delay ~0.12 s (command -> first motion ~0.15-0.25 s), lag tau 0.06 (slow) .. 0.17 (fast) s, coast after stop: 1 cm @20, 4 cm @60, 6-13 cm @100;
   spin coast 6 deg @0.9 rad/s, 20 deg @2.1 rad/s, 40 deg @3.7 rad/s
***************************************************/
#ifndef LOGIC_PLANTMAP_H
#define LOGIC_PLANTMAP_H
#include <math.h>

#define PM_V_GAIN_F   0.628
#define PM_V_DB_F     10.5
#define PM_V_GAIN_R   0.595
#define PM_V_DB_R     7.6
#define PM_ARC_GAIN   0.08     // rad/s per differential unit while driving
#define PM_ARC_DB     5.4
#define PM_ARC_T0     15.0     // |translate power| below this: in-place spin curve; above PM_ARC_T1: arc curve; blend between
#define PM_ARC_T1     30.0

static const double PM_SPIN_D[] = {0, 15, 20, 25, 30, 40, 60, 100};
static const double PM_SPIN_W[] = {0, 0.15, 0.51, 0.90, 1.29, 2.09, 3.67, 4.58};
#define PM_SPIN_N 8

static inline double pm_interp(const double *xs, const double *ys, int n, double x) {   // xs ascending, clamped ends, linear extrapolation never
    if (x <= xs[0]) return ys[0];
    for (int i = 1; i < n; i++) if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    return ys[n - 1];
}

static inline double pm_blend(double t_abs) { double b = (t_abs - PM_ARC_T0) / (PM_ARC_T1 - PM_ARC_T0); return b < 0 ? 0 : (b > 1 ? 1 : b); }

// ---- forward model (power -> steady state), used by the simulator ----
static inline double plantmap_v_ss(double t) {
    double a = fabs(t), v = t >= 0 ? PM_V_GAIN_F * (a - PM_V_DB_F) : PM_V_GAIN_R * (a - PM_V_DB_R);
    if (v < 0) v = 0;
    return t >= 0 ? v : -v;
}
static inline double plantmap_w_ss(double t, double d) {   // t = (pl+pr)/2, d = (pl-pr)/2 ; sign of result follows d
    double a = fabs(d), ws = pm_interp(PM_SPIN_D, PM_SPIN_W, PM_SPIN_N, a);
    double wa = PM_ARC_GAIN * (a - PM_ARC_DB); if (wa < 0) wa = 0;
    double b = pm_blend(fabs(t)), w = (1 - b) * ws + b * wa;
    return d >= 0 ? w : -w;
}

// ---- inverse (wanted motion -> powers) ----
static inline double plantmap_v_to_power(double v) {
    double a = fabs(v); if (a < 1e-9) return 0;
    double g = v > 0 ? PM_V_GAIN_F : PM_V_GAIN_R, db = v > 0 ? PM_V_DB_F : PM_V_DB_R;
    double ramp = a < 3.0 ? a / 3.0 : 1.0;            // dead-band offset fades in over the first 3 cm/s so a tiny v does not jump
    double u = a / g + db * ramp;
    return v > 0 ? u : -u;
}
// differential d = (pl-pr)/2 giving yaw rate w, given the translate power t (the in-place spin curve and the driving-arc curve differ)
static inline double plantmap_w_to_power(double w, double t) {
    double a = fabs(w); if (a < 1e-9) return 0;
    double ds = pm_interp(PM_SPIN_W, PM_SPIN_D, PM_SPIN_N, a);      // PM_SPIN_W is ascending too
    double da = PM_ARC_DB + a / PM_ARC_GAIN;
    double ramp = a < 0.1 ? a / 0.1 : 1.0;
    double b = pm_blend(fabs(t)), d = ((1 - b) * ds + b * da) * ramp;
    return w > 0 ? d : -d;
}
#endif
