// Straight-line speed from the wheel encoders. Both drive motors run at a fixed power for a fixed time
// (timed on the brick, so they stop even if the laptop or Bluetooth drops).
//   speed_test [wheel_diameter_cm] [seconds] [power] [gear: wheel turns per motor turn]
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#include "../API/btcomm.h"
#include "../API/ev3_motor_ext.h"

#define MAC  "00:16:53:56:55:D9"
#define MAXN 2000

static volatile sig_atomic_t g_quit = 0;
static void on_sigint(int s) { (void)s; g_quit = 1; }

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + 1e-9 * t.tv_nsec;
}

// least-squares slope of y against t over samples [a, b)
static double slope(const double *t, const double *y, int a, int b) {
    double st = 0, sy = 0, stt = 0, sty = 0;
    int n = b - a;
    for (int i = a; i < b; i++) { st += t[i]; sy += y[i]; stt += t[i] * t[i]; sty += t[i] * y[i]; }
    double d = n * stt - st * st;
    return d > 0 ? (n * sty - st * sy) / d : 0;
}

int main(int argc, char **argv) {
    double diam  = argc > 1 ? atof(argv[1]) : 5.6;
    double secs  = argc > 2 ? atof(argv[2]) : 1.5;
    int    power = argc > 3 ? atoi(argv[3]) : 100;
    double gear  = argc > 4 ? atof(argv[4]) : 36.0 / 20.0;
    if (diam <= 0 || secs < 0.5 || secs > 5 || abs(power) > 100 || gear <= 0) {
        fprintf(stderr, "usage: speed_test [wheel_diameter_cm=5.6] [seconds 0.5..5 =1.5] [power=100] [gear=1.8]\n");
        return 1;
    }
    double cm_per_deg = gear * M_PI * diam / 360.0;   // robot cm per MOTOR degree, no wheel slip

    if (BT_open(MAC) != 0) { fprintf(stderr, "could not connect: is the brick on, and roboSoccer closed?\n"); return 1; }
    signal(SIGINT, on_sigint);

    double volts = 0;
    if (BT_read_battery_voltage(&volts) != 0) volts = 0;
    printf("battery %.2f V, power %d, %.1f s, wheel %.2f cm, gear %.2f\n", volts, power, secs, diam, gear);
    for (int i = 3; i > 0 && !g_quit; i--) { printf("%d...\n", i); fflush(stdout); sleep(1); }
    if (g_quit) { BT_close(); return 1; }

    static double t[MAXN], l[MAXN], r[MAXN];
    int l0, r0, cl, cr, n = 0;
    if (BT_motor_get_count_pair(MOTOR_NO_A, MOTOR_NO_D, &l0, &r0) != 0) { fprintf(stderr, "encoder read failed\n"); BT_close(); return 1; }

    double start = now();
    if (BT_motor_time_power(MOTOR_A | MOTOR_D, power, 0, (int)(secs * 1000), 0, 1) != 0) {
        BT_all_stop(1); BT_close(); return 1;
    }
    while (!g_quit && n < MAXN && now() - start < secs) {
        double a = now();
        if (BT_motor_get_count_pair(MOTOR_NO_A, MOTOR_NO_D, &cl, &cr) != 0) break;
        double b = now();
        if (b - start >= secs) break;                 // the motors may already be braking
        t[n] = 0.5 * (a + b) - start;
        l[n] = abs(cl - l0);
        r[n] = abs(cr - r0);
        n++;
        usleep(10000);
    }
    if (g_quit) BT_all_stop(1);
    usleep(700000);                                   // let it come to rest, then read the total
    int have_end = BT_motor_get_count_pair(MOTOR_NO_A, MOTOR_NO_D, &cl, &cr) == 0;
    BT_all_stop(1);
    BT_close();

    if (n < 8) { fprintf(stderr, "only %d samples, no result\n", n); return 1; }

    FILE *csv = fopen("speed_test.csv", "w");
    printf("\n  time s   left cm/s   right cm/s\n");
    if (csv) fprintf(csv, "t,left_deg,right_deg\n");
    for (int i = 0; i < n; i++)
        if (csv) fprintf(csv, "%.4f,%.0f,%.0f\n", t[i], l[i], r[i]);
    if (csv) fclose(csv);

    // speed in 0.2 s windows
    double peak = 0, w0 = 0;
    for (int a = 0; a < n;) {
        int b = a;
        while (b < n && t[b] - w0 < 0.2) b++;
        if (b - a >= 3) {
            double vl = slope(t, l, a, b) * cm_per_deg, vr = slope(t, r, a, b) * cm_per_deg;
            printf("  %4.1f-%.1f   %8.1f   %9.1f\n", w0, w0 + 0.2, vl, vr);
            if (0.5 * (vl + vr) > peak) peak = 0.5 * (vl + vr);
        }
        a = b;
        w0 += 0.2;
    }

    // top speed = fit over the last 40 % of the run
    int from = 0;
    while (from < n - 4 && t[from] < 0.6 * secs) from++;
    double dl = slope(t, l, from, n), dr = slope(t, r, from, n);
    double v = 0.5 * (dl + dr) * cm_per_deg;

    printf("\nTOP SPEED  %.1f cm/s   (left %.1f, right %.1f)\n", v, dl * cm_per_deg, dr * cm_per_deg);
    printf("motors     left %.0f deg/s (%.0f rpm), right %.0f deg/s (%.0f rpm)\n", dl, dl / 6, dr, dr / 6);
    printf("best 0.2 s %.1f cm/s\n", peak);
    for (int i = 4; i < n; i++)
        if (0.5 * (slope(t, l, i - 4, i + 1) + slope(t, r, i - 4, i + 1)) * cm_per_deg >= 0.9 * v) {
            printf("90%% of top speed after about %.2f s\n", t[i - 2]);
            break;
        }
    if (have_end)
        printf("distance by encoders (including braking) %.1f cm  <- compare with a tape measure\n",
               0.5 * (abs(cl - l0) + abs(cr - r0)) * cm_per_deg);
    printf("samples: %d (speed_test.csv)\n", n);
    return 0;
}
