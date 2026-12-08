// sends motor commands to the brick

#include "drive.h"
#include "ai_config.h"
#include "geometry.h"
#include "plantmap.h"
#include "mixer.h"
#include "clock.h"
#include "../roboAI.h"
#include <math.h>
#include <pthread.h>
#include <time.h>

// resend an unchanged command this often in case one got lost
#define RESEND_S 0.5
#define STOP_SYNC_TIMEOUT_S 2

static double g_last_l = -1000, g_last_r = -1000;
static double g_min_power = MIN_MOVE_POWER;
static double g_plant_scale = 1.0;
static int g_aux_port = -1, g_aux_power = 0;

// Bluetooth calls block, so one thread owns the socket and takes the newest command
typedef struct {
    pthread_mutex_t lock;
    pthread_cond_t cond;
    int have_cmd, is_stop, brake, use_regulated;
    char lpower, rpower;
    int aux_pending, aux_port, aux_power;
    int drive_done;
    int read_pending, read_done, read_ok;
    double read_volts;
} BTCommand;

static BTCommand g_cmd = {.lock = PTHREAD_MUTEX_INITIALIZER, .cond = PTHREAD_COND_INITIALIZER};
static pthread_cond_t g_done_cond = PTHREAD_COND_INITIALIZER;
static pthread_t g_bt_thread;
static int g_bt_thread_started = 0;

static void *bt_thread_fn(void *arg) {
    (void)arg;
    while (1) {
        pthread_mutex_lock(&g_cmd.lock);
        while (!g_cmd.have_cmd && !g_cmd.aux_pending && !g_cmd.read_pending)
            pthread_cond_wait(&g_cmd.cond, &g_cmd.lock);
        BTCommand c = g_cmd;
        g_cmd.have_cmd = 0;
        g_cmd.aux_pending = 0;
        g_cmd.read_pending = 0;
        pthread_mutex_unlock(&g_cmd.lock);

        // the slow calls happen unlocked so the camera loop never waits on them
        if (c.have_cmd) {
            if (c.is_stop)
                BT_all_stop(c.brake);
            else if (c.use_regulated)
                BT_turn_speed(LEFT_MOTOR, c.lpower, RIGHT_MOTOR, c.rpower);
            else
                BT_turn(LEFT_MOTOR, c.lpower, RIGHT_MOTOR, c.rpower);
        }
        if (c.aux_pending) {
            if (c.aux_power != 0)
                BT_motor_port_start((char)c.aux_port, (char)c.aux_power);
            else
                BT_motor_port_stop((char)c.aux_port, 1);
        }
        double volts = 0;
        int read_ok = c.read_pending && BT_read_battery_voltage(&volts) == 0;

        pthread_mutex_lock(&g_cmd.lock);
        if (c.read_pending) {
            g_cmd.read_ok = read_ok;
            g_cmd.read_volts = volts;
            g_cmd.read_done = 1;
        }
        if (c.have_cmd)
            g_cmd.drive_done = 1;
        pthread_cond_broadcast(&g_done_cond);
        pthread_mutex_unlock(&g_cmd.lock);
    }
    return NULL;
}

static void ensure_bt_thread_started(void) {
    if (g_bt_thread_started)
        return;
    g_bt_thread_started = 1;
    pthread_create(&g_bt_thread, NULL, bt_thread_fn, NULL);
}

// queue a wheel command for the motor thread
static void post_drive(int is_stop, int brake, int use_regulated, int lpower, int rpower) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    g_cmd.is_stop = is_stop;
    g_cmd.brake = brake;
    g_cmd.use_regulated = use_regulated;
    g_cmd.lpower = (char)lpower;
    g_cmd.rpower = (char)rpower;
    g_cmd.have_cmd = 1;
    g_cmd.drive_done = 0;
    pthread_cond_signal(&g_cmd.cond);
    pthread_mutex_unlock(&g_cmd.lock);
}

void drive_set_min_power(double p) { g_min_power = p > MIN_MOVE_POWER ? p : MIN_MOVE_POWER; }

void drive_set_plant_scale(double s) {
    if (s > 0.5 && s < 2.0)
        g_plant_scale = s;
}

// scale both wheels up so the stronger one at least overcomes friction
static void apply_min_power_pair(double *pl, double *pr) {
    double mag = fmax(fabs(*pl), fabs(*pr));
    if (mag > 1e-9 && mag < g_min_power) {
        double scale = g_min_power / mag;
        *pl *= scale;
        *pr *= scale;
    }
}

// ramp power so the wheels do not skid
static double limit_power_step(double target, double last) {
    if (last < -999)
        return target;
    return clamp(target, last - MAX_POWER_STEP_PER_FRAME, last + MAX_POWER_STEP_PER_FRAME);
}

// positive w turns right on the real robot since camera y points down
void drive_shape_power(Motion motion, double *pl_out, double *pr_out) {
    double translate = plantmap_v_to_power(motion.v / (g_plant_scale * drive_gear()));
    double rotate = plantmap_w_to_power(motion.w / (g_plant_scale * drive_gear()), translate);
    *pl_out = translate + rotate;
    *pr_out = translate - rotate;
}

void drive_set(Motion motion) {
    double pl, pr;
    drive_shape_power(motion, &pl, &pr);
    pl += MOTOR_TRIM_L;
    pr += MOTOR_TRIM_R;
    apply_min_power_pair(&pl, &pr);
    // spins skip the ramp, a slowly ramped spin never breaks free
    if (fabs((pl + pr) / 2.0) >= SPIN_TRANSLATE_MAX_POWER) {
        pl = limit_power_step(pl, g_last_l);
        pr = limit_power_step(pr, g_last_r);
    }
    mixer_priority_clip(&pl, &pr, MAX_POWER);

    // optional, let the brick hold the wheel speed with its encoders while spinning
    int use_regulated = 0;
    if (settings()->spin_reg && fabs((pl + pr) / 2.0) < SPIN_TRANSLATE_MAX_POWER && fabs(motion.w) > 0.15) {
        double speed =
            clamp(fabs(motion.w) / settings()->spin_reg_gain, 6.0, 35.0) * (motion.w > 0 ? 1.0 : -1.0);
        pl = speed;
        pr = -speed;
        use_regulated = 1;
    }

    // skip commands that have not changed to keep bluetooth free
    static double last_send_t = -1;
    static int last_regulated = 0;
    double now_t = maintenant();
    if (fabs(pl - g_last_l) < 1.0 && fabs(pr - g_last_r) < 1.0 && use_regulated == last_regulated &&
        now_t - last_send_t < RESEND_S)
        return;
    last_regulated = use_regulated;
    last_send_t = now_t;
    g_last_l = pl;
    g_last_r = pr;
    post_drive(0, 0, use_regulated, (int)lround(pl), (int)lround(pr));
}

int drive_get_aux_motor_state(void) { return g_aux_power != 0; }

void drive_set_aux_motor(int port, int power) {
    if (port == g_aux_port && power == g_aux_power)
        return;
    g_aux_port = port;
    g_aux_power = power;
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    g_cmd.aux_pending = 1;
    g_cmd.aux_port = port;
    g_cmd.aux_power = power;
    pthread_cond_signal(&g_cmd.cond);
    pthread_mutex_unlock(&g_cmd.lock);
}

int drive_bt_read_battery(double *volts) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    g_cmd.read_pending = 1;
    g_cmd.read_done = 0;
    pthread_cond_signal(&g_cmd.cond);
    while (!g_cmd.read_done)
        pthread_cond_wait(&g_done_cond, &g_cmd.lock);
    int ok = g_cmd.read_ok;
    if (ok)
        *volts = g_cmd.read_volts;
    pthread_mutex_unlock(&g_cmd.lock);
    return ok;
}

void drive_raw_turn(int lpower, int rpower) {
    post_drive(0, 0, 0, lpower, rpower);
    g_last_l = lpower;
    g_last_r = rpower;
}

void drive_raw_stop(int brake) {
    post_drive(1, brake, 0, 0, 0);
    g_last_l = 0;
    g_last_r = 0;
}

void drive_raw_stop_sync(int brake) {
    drive_raw_stop(brake);
    struct timespec deadline;
    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += STOP_SYNC_TIMEOUT_S;
    pthread_mutex_lock(&g_cmd.lock);
    while (!g_cmd.drive_done) {
        // give up if the motor thread is stuck so the program can still exit
        if (pthread_cond_timedwait(&g_done_cond, &g_cmd.lock, &deadline) != 0)
            break;
    }
    pthread_mutex_unlock(&g_cmd.lock);
}

void drive_get_last_power(double *left, double *right) {
    *left = g_last_l < -999 ? 0 : g_last_l;
    *right = g_last_r < -999 ? 0 : g_last_r;
}
