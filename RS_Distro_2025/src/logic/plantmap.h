// measured motor model, power to speed and back, motion.cal replaces these numbers

#ifndef LOGIC_PLANTMAP_H
#define LOGIC_PLANTMAP_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    double v_gain_f, v_db_f, v_gain_r, v_db_r, arc_gain, arc_db, spin_gain, spin_db, gear;
    int loaded, from_file;
} PmCal;
static inline PmCal *pm_cal(void) {
    static PmCal c = {0.628, 10.5, 0.595, 7.6, 0.08, 5.4, 0.0, 0.0, 0.0, 0, 0};
    if (!c.loaded) {
        c.loaded = 1;
        const char *path = getenv("ROBO_CAL");
        if (!path)
            path = "motion.cal";
        FILE *fp = strcmp(path, "none") ? fopen(path, "r") : NULL;
        if (fp) {
            char line[128], key[32];
            double v;
            while (fgets(line, sizeof line, fp)) {
                if (line[0] == '#' || sscanf(line, "%31s %lf", key, &v) != 2)
                    continue;
                double *dst = !strcmp(key, "v_gain_f")    ? &c.v_gain_f
                              : !strcmp(key, "v_db_f")    ? &c.v_db_f
                              : !strcmp(key, "v_gain_r")  ? &c.v_gain_r
                              : !strcmp(key, "v_db_r")    ? &c.v_db_r
                              : !strcmp(key, "arc_gain")  ? &c.arc_gain
                              : !strcmp(key, "arc_db")    ? &c.arc_db
                              : !strcmp(key, "spin_gain") ? &c.spin_gain
                              : !strcmp(key, "spin_db")   ? &c.spin_db
                              : !strcmp(key, "gear")      ? &c.gear
                                                          : NULL;
                if (dst && v >= 0 && v < 1000)
                    *dst = v;
            }
            fclose(fp);
            c.from_file = 1;
            if (c.v_gain_f < 0.05)
                c.v_gain_f = 0.628;
            if (c.v_gain_r < 0.05)
                c.v_gain_r = 0.595;
            if (c.arc_gain < 0.005)
                c.arc_gain = 0.08;
        }
    }
    return &c;
}

#define PM_V_GAIN_F (pm_cal()->v_gain_f)
#define PM_V_DB_F (pm_cal()->v_db_f)
#define PM_V_GAIN_R (pm_cal()->v_gain_r)
#define PM_V_DB_R (pm_cal()->v_db_r)

#define PM_ARC_GAIN (pm_cal()->arc_gain)
#define PM_ARC_DB (pm_cal()->arc_db)
#define PM_ARC_T0 15.0
#define PM_ARC_T1 30.0

static const double PM_SPIN_D[] = {0, 15, 20, 25, 30, 40, 60, 100};
static const double PM_SPIN_W[] = {0, 0.15, 0.51, 0.90, 1.29, 2.09, 3.67, 4.58};
#define PM_SPIN_N 8

static inline double pm_interp(const double *xs, const double *ys, int n, double x) {
    if (x <= xs[0])
        return ys[0];
    for (int i = 1; i < n; i++) {
        if (x <= xs[i])
            return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    }
    return ys[n - 1];
}

static inline double pm_blend(double translate_abs) {
    double blend = (translate_abs - PM_ARC_T0) / (PM_ARC_T1 - PM_ARC_T0);
    return blend < 0 ? 0 : (blend > 1 ? 1 : blend);
}

static inline double plantmap_v_ss(double translate) {
    double power_abs = fabs(translate);
    double v = translate >= 0 ? PM_V_GAIN_F * (power_abs - PM_V_DB_F) : PM_V_GAIN_R * (power_abs - PM_V_DB_R);
    if (v < 0)
        v = 0;
    return translate >= 0 ? v : -v;
}

static inline double plantmap_w_ss(double translate, double diff) {
    double diff_abs = fabs(diff);
    double spin_w = pm_cal()->spin_gain > 0 ? pm_cal()->spin_gain * fmax(diff_abs - pm_cal()->spin_db, 0.0)
                                            : pm_interp(PM_SPIN_D, PM_SPIN_W, PM_SPIN_N, diff_abs);
    double arc_w = PM_ARC_GAIN * (diff_abs - PM_ARC_DB);
    if (arc_w < 0)
        arc_w = 0;
    double blend = pm_blend(fabs(translate));
    double w = (1 - blend) * spin_w + blend * arc_w;
    return diff >= 0 ? w : -w;
}

static inline double plantmap_v_to_power(double v) {
    double v_abs = fabs(v);
    if (v_abs < 1e-9)
        return 0;
    double gain = v > 0 ? PM_V_GAIN_F : PM_V_GAIN_R;
    double dead_band = v > 0 ? PM_V_DB_F : PM_V_DB_R;

    double ramp = v_abs < 3.0 ? v_abs / 3.0 : 1.0;
    double power = v_abs / gain + dead_band * ramp;
    return v > 0 ? power : -power;
}

static inline double plantmap_w_to_power(double w, double translate) {
    double w_abs = fabs(w);
    if (w_abs < 1e-9)
        return 0;
    double spin_diff = pm_cal()->spin_gain > 0 ? pm_cal()->spin_db + w_abs / pm_cal()->spin_gain
                                               : pm_interp(PM_SPIN_W, PM_SPIN_D, PM_SPIN_N, w_abs);
    double arc_diff = PM_ARC_DB + w_abs / PM_ARC_GAIN;
    double ramp = w_abs < 0.1 ? w_abs / 0.1 : 1.0;
    double blend = pm_blend(fabs(translate));
    double diff = ((1 - blend) * spin_diff + blend * arc_diff) * ramp;
    return w > 0 ? diff : -diff;
}

#endif
