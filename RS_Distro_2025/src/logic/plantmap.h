/***************************************************
 CSC C85 RoboSoccer - measured V5 open-loop plant map
 (ident runs A x3 + B, 2026-12-04, 7.1-7.3 V battery)

 Forward  (wheel powers -> steady motion)  plantmap_v_ss / plantmap_w_ss
 Inverse  (wanted v, w -> wheel powers)     plantmap_v_to_power / plantmap_w_to_power
 Both are STARTING VALUES: the brain's online gain adaptation (soccer.c kv/kw)
 corrects a wrong overall gain.

 Measured (pooled n=196 events, fit RMSE ~1.3 cm/s and 0.15-0.18 rad/s):
   straight drive : v = 0.628*(|u|-10.5) cm/s forward, 0.595*(|u|-7.6) reverse (R2 0.99);
                    max ~57 cm/s at 100
   in-place spin  : |d| 15->0.15, 20->0.51, 25->0.90, 30->1.29, 40->2.09, 60->3.67, 100->4.58 rad/s
                    (d = (pl-pr)/2; saturates ~4.6)
   turning while driving (arcs, |t|>=30): w ~= 0.08*(|d|-5.4) rad/s,
                    i.e. ~1.5x more yaw per unit differential than in-place
   delay ~0.12 s (command -> first motion ~0.15-0.25 s), lag tau 0.06 (slow) .. 0.17 (fast) s
   coast after stop: 1 cm @20, 4 cm @60, 6-13 cm @100
   spin coast 6 deg @0.9 rad/s, 20 deg @2.1 rad/s, 40 deg @3.7 rad/s
***************************************************/
#ifndef LOGIC_PLANTMAP_H
#define LOGIC_PLANTMAP_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// CALIBRATION FILE (2026-12-07): the numbers below are only the defaults. At start-up they are replaced by "motion.cal" in the working directory (or the file named by env ROBO_CAL; ROBO_CAL=none keeps the
// defaults), written by .local/new/scripts/fit_motion.py from a calibration run. So a new gearing / battery / floor needs a new file, not a recompile. Lines "key value":
//   v_gain_f v_db_f v_gain_r v_db_r   straight driving: cm/s per power unit above the dead band
//   arc_gain arc_db                   turning while driving: rad/s per differential unit
//   spin_gain spin_db                 turning on the spot (if spin_gain > 0 it replaces the table)
//   gear                              extra speed factor on top (drive gearing); set 1 in a fitted file
typedef struct {
    double v_gain_f, v_db_f, v_gain_r, v_db_r, arc_gain, arc_db, spin_gain, spin_db, gear;
    int loaded, from_file;
} PmCal;
static inline PmCal *pm_cal(void) {
    static PmCal c = {0.628, 10.5, 0.595, 7.6, 0.08, 5.4, 0.0, 0.0, 0.0, 0, 0};
    if (!c.loaded) {
        c.loaded = 1;
        const char *path = getenv("ROBO_CAL");
        if (!path) path = "motion.cal";
        FILE *fp = strcmp(path, "none") ? fopen(path, "r") : NULL;
        if (fp) {
            char line[128], key[32];
            double v;
            while (fgets(line, sizeof line, fp)) {
                if (line[0] == '#' || sscanf(line, "%31s %lf", key, &v) != 2) continue;
                double *dst = !strcmp(key, "v_gain_f") ? &c.v_gain_f : !strcmp(key, "v_db_f") ? &c.v_db_f : !strcmp(key, "v_gain_r") ? &c.v_gain_r : !strcmp(key, "v_db_r") ? &c.v_db_r
                            : !strcmp(key, "arc_gain") ? &c.arc_gain : !strcmp(key, "arc_db") ? &c.arc_db : !strcmp(key, "spin_gain") ? &c.spin_gain : !strcmp(key, "spin_db") ? &c.spin_db
                            : !strcmp(key, "gear") ? &c.gear : NULL;
                if (dst && v >= 0 && v < 1000) *dst = v;
            }
            fclose(fp);
            c.from_file = 1;
            if (c.v_gain_f < 0.05) c.v_gain_f = 0.628;
            if (c.v_gain_r < 0.05) c.v_gain_r = 0.595;
            if (c.arc_gain < 0.005) c.arc_gain = 0.08;
        }
    }
    return &c;
}

// Straight drive: v = gain * (|power| - dead band)
#define PM_V_GAIN_F   (pm_cal()->v_gain_f)    // forward
#define PM_V_DB_F     (pm_cal()->v_db_f)
#define PM_V_GAIN_R   (pm_cal()->v_gain_r)    // reverse
#define PM_V_DB_R     (pm_cal()->v_db_r)

// Turning while driving
#define PM_ARC_GAIN   (pm_cal()->arc_gain)     // rad/s per differential unit while driving
#define PM_ARC_DB     (pm_cal()->arc_db)
#define PM_ARC_T0     15.0     // |translate power| below this: in-place spin curve; above PM_ARC_T1: arc curve; blend between
#define PM_ARC_T1     30.0

// In-place spin: differential power -> yaw rate (rad/s)
static const double PM_SPIN_D[] = {0, 15, 20, 25, 30, 40, 60, 100};
static const double PM_SPIN_W[] = {0, 0.15, 0.51, 0.90, 1.29, 2.09, 3.67, 4.58};
#define PM_SPIN_N 8

// Piecewise-linear lookup. xs ascending, ends clamped, never extrapolates.
static inline double pm_interp(const double *xs, const double *ys, int n, double x) {
    if (x <= xs[0]) return ys[0];
    for (int i = 1; i < n; i++) {
        if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    }
    return ys[n - 1];
}

// 0 = pure spin curve, 1 = pure arc curve, linear in between.
static inline double pm_blend(double translate_abs) {
    double blend = (translate_abs - PM_ARC_T0) / (PM_ARC_T1 - PM_ARC_T0);
    return blend < 0 ? 0 : (blend > 1 ? 1 : blend);
}

// ---- forward model (power -> steady state), used by the simulator ----

static inline double plantmap_v_ss(double translate) {
    double power_abs = fabs(translate);
    double v = translate >= 0 ? PM_V_GAIN_F * (power_abs - PM_V_DB_F) : PM_V_GAIN_R * (power_abs - PM_V_DB_R);
    if (v < 0) v = 0;
    return translate >= 0 ? v : -v;
}

// translate = (pl+pr)/2, diff = (pl-pr)/2; the sign of the result follows diff.
static inline double plantmap_w_ss(double translate, double diff) {
    double diff_abs = fabs(diff);
    double spin_w = pm_cal()->spin_gain > 0 ? pm_cal()->spin_gain * fmax(diff_abs - pm_cal()->spin_db, 0.0) : pm_interp(PM_SPIN_D, PM_SPIN_W, PM_SPIN_N, diff_abs);
    double arc_w = PM_ARC_GAIN * (diff_abs - PM_ARC_DB);
    if (arc_w < 0) arc_w = 0;
    double blend = pm_blend(fabs(translate));
    double w = (1 - blend) * spin_w + blend * arc_w;
    return diff >= 0 ? w : -w;
}

// ---- inverse model (wanted motion -> powers) ----

static inline double plantmap_v_to_power(double v) {
    double v_abs = fabs(v);
    if (v_abs < 1e-9) return 0;
    double gain = v > 0 ? PM_V_GAIN_F : PM_V_GAIN_R;
    double dead_band = v > 0 ? PM_V_DB_F : PM_V_DB_R;
    // The dead-band offset fades in over the first 3 cm/s so a tiny v does not jump
    double ramp = v_abs < 3.0 ? v_abs / 3.0 : 1.0;
    double power = v_abs / gain + dead_band * ramp;
    return v > 0 ? power : -power;
}

// Differential d = (pl-pr)/2 giving yaw rate w, given the translate power
// (the in-place spin curve and the driving-arc curve differ).
static inline double plantmap_w_to_power(double w, double translate) {
    double w_abs = fabs(w);
    if (w_abs < 1e-9) return 0;
    double spin_diff = pm_cal()->spin_gain > 0 ? pm_cal()->spin_db + w_abs / pm_cal()->spin_gain : pm_interp(PM_SPIN_W, PM_SPIN_D, PM_SPIN_N, w_abs);   // PM_SPIN_W is ascending too
    double arc_diff = PM_ARC_DB + w_abs / PM_ARC_GAIN;
    double ramp = w_abs < 0.1 ? w_abs / 0.1 : 1.0;
    double blend = pm_blend(fabs(translate));
    double diff = ((1 - blend) * spin_diff + blend * arc_diff) * ramp;
    return w > 0 ? diff : -diff;
}

#endif
