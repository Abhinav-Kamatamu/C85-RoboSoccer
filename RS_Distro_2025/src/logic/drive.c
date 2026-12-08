#include "settings.h"
#include "drive.h"
#include "plantmap.h"
#include "../roboAI.h"
#include "../API/ev3_motor_ext.h"
#include "config.h"
#include "vec2.h"
#include "clock.h"
#include "mixer.h"
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

// Kinematics, v (forward) and w (rotation) are converted to a motor
// command separately, each through its own measured gain, then added.
// Straight-line driving and in-place spinning were measured as having
// somewhat different gains (turning saturates sooner than driving),
// so one combined gain applied to an already-summed wheel speed would get
// both "pure" cases slightly wrong in opposite directions. Converting v and
// w through their own gains first and adding the results gets both "pure"
// cases right and treats combined v+w motion as a linear interpolation between
// them which should be better than reusing one gain for everything.

#define RESEND_S 0.5
// Max time drive_raw_stop_sync() will wait for bt_thread_fn to confirm the
// stop before giving up - see that function's own comment (2026-12-03,
// the real-hardware Ctrl+C-does-nothing incident).
#define DRIVE_STOP_SYNC_TIMEOUT_S 2
static double g_last_l = -1000, g_last_r = -1000;
// Use the open-loop path unless the ROBO_REGULATED
// environment variable is set to 1
static int g_use_regulated_speed = -1;

void drive_set_regulated_speed(int enabled) {
    g_use_regulated_speed = enabled;
}

int drive_get_regulated_speed(void) {
    if (g_use_regulated_speed < 0) {
        const char *e = getenv("ROBO_REGULATED");
        g_use_regulated_speed = (e && e[0] == '1') ? 1 : 0;
    }
    return g_use_regulated_speed;
}

// Kinds of blocking read request (BTCommand.read_pending)
enum { READ_WHEEL_COUNTS = 1, READ_BATTERY = 2, READ_PORT_COUNT = 3 };

// Omg, is this... B09?????
typedef struct {
    pthread_mutex_t lock;
    pthread_cond_t cond;
    int have_cmd;     // 1 once a command is waiting to be sent
    int is_stop;       // 0 = turn, 1 = all_stop
    char lpower, rpower;
    int brake;
    int use_regulated; // which BT_* call to issue for THIS command
    // Top motor (port C) on/off, queued through this SAME struct/thread
    // for the same reason the drive command is: exactly one thread may
    // touch the BT socket at a time. This used to call BT_motor_port_
    // start/stop directly from whatever thread called drive_set() (the
    // main AI loop, NOT this one) - a second thread doing its own
    // blocking socket I/O concurrently with bt_thread_fn's caused one
    // side's read() to consume the other side's reply, leaving a thread
    // blocked on a reply that was never coming - the exact "freezes,
    // Ctrl+C stops it" symptom (a thread stuck in a blocking syscall, not
    // a crash or a loop).
    int aux_pending;   // auxiliary motor (swinger) command waiting
    int aux_port;
    int aux_power;     // 0 = stop
    // Set by bt_thread_fn right after it finishes a do_drive command
    // (broadcast on g_gyro_done_cond, same "something finished" signal the
    // gyro read already uses). Only drive_raw_stop_sync() below waits on
    // it - everything else stays fire-and-forget on purpose, this exists
    // specifically for shutdown paths that need a GUARANTEE the stop
    // command actually reached the socket before the process exits.
    int drive_done;
    // Synchronous gyro read request - SEPARATE pre-existing bug found
    // 2026-12-01 while chasing the motor-C hang: gyro.c's gyro_read_rate()
    // called BT_read_gyro() directly from the MAIN thread (perception.c's
    // dropout fallback), completely bypassing this queue, racing
    // bt_thread_fn's drive commands on the same BT socket exactly like the
    // motor bug did - confirmed live via /proc/<pid>/task/*/wchan showing
    // TWO threads blocked in bt_sock_data_wait simultaneously. Unlike the
    // motor command (fire-and-forget), the caller needs the result back,
    // so this is request/response: caller sets gyro_pending + the args,
    // signals cond, then waits on gyro_done_cond until bt_thread_fn (the
    // only thread that ever touches the socket) has actually done the
    // read and filled in the result fields.
    int gyro_pending;
    char gyro_port;
    int gyro_reset;
    int gyro_done;
    int gyro_ok;
    int gyro_angle;
    int gyro_rate;
    // Tacho-count / battery read request (same request/response pattern as the gyro).
    int read_pending;    // a ReadKind (0 = none)
    int read_port;
    int read_done;
    int read_ok;
    int read_count_a, read_count_b;
    double read_volts;
    double read_ms;
} BTCommand;

static BTCommand g_cmd = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .cond = PTHREAD_COND_INITIALIZER,
    .have_cmd = 0
};
static pthread_cond_t g_gyro_done_cond = PTHREAD_COND_INITIALIZER;
static pthread_t g_bt_thread;
static int g_bt_thread_started = 0;

// ** BT delivery diagnostics (printed by the 'f' output in imageCapture.c) ***
// The command slot above holds one command and the newest overwrites an unsent
// one, so a short pulse (spin, then stop 2 frames later) relies on the speed of
// BT round trip. If the thread is mid-call the spin is overwritten by the stop
// and never reaches the bot.
static unsigned g_bt_calls = 0, g_bt_overwritten = 0;
static double g_bt_ms_sum = 0, g_bt_ms_max = 0;

void drive_get_bt_stats(unsigned *calls, unsigned *overwritten, double *avg_ms, double *max_ms) {
    pthread_mutex_lock(&g_cmd.lock);
    *calls = g_bt_calls;
    *overwritten = g_bt_overwritten;
    *avg_ms = g_bt_calls ? g_bt_ms_sum / g_bt_calls : 0;
    *max_ms = g_bt_ms_max;
    g_bt_ms_sum = 0;
    g_bt_ms_max = 0;
    g_bt_calls = 0;
    g_bt_overwritten = 0; // reset per readout
    pthread_mutex_unlock(&g_cmd.lock);
}

// ---- piggybacked sensor reads (2026-12-04) ----
// ROBO_SENSE=1: every OPEN-LOOP drive command goes out as ONE telegram that
// also returns both wheel tacho counts (and the EV3 gyro when
// ROBO_SENSE_GYRO=<sensor port index> is set): no extra blocking round trip.
// The newest reading is published with its send/receive times (mid-point =
// when the brick sampled), and every reading is appended to
// <log dir>/sensors.csv. If the combined call fails it falls back to the plain
// BT_turn for that command and, after 5 failures in a row, switches itself off
// (a stop is never combined with a read).
static int g_sense_on = -1, g_sense_gyro_port = -1, g_sense_fail_streak = 0;
static FILE *g_sense_file = NULL;
static DriveSensors g_sense_last;

// Motor bit mask (MOTOR_A = 1, MOTOR_B = 2, ...) -> port number (0, 1, ...)
static int mask_to_port_number(int mask) {
    int port = 0;
    while (mask > 1) {
        mask >>= 1;
        port++;
    }
    return port;
}

int drive_get_sensors(DriveSensors *out) {
    pthread_mutex_lock(&g_cmd.lock);
    *out = g_sense_last;
    pthread_mutex_unlock(&g_cmd.lock);
    return out->valid;
}

static void sense_init_once(void) {
    if (g_sense_on >= 0) return;

    const char *sense_env = getenv("ROBO_SENSE");
    g_sense_on = (sense_env && sense_env[0] == '1');

    // "on" = the project gyro port (roboAI.h GYRO_PORT = PORT_3 = index 2)
    const char *gyro_env = getenv("ROBO_SENSE_GYRO");
    if (gyro_env && gyro_env[0]) g_sense_gyro_port = (strcmp(gyro_env, "on") == 0) ? (int)GYRO_PORT : atoi(gyro_env);

    if (g_sense_on) {
        const char *dir = log_dir_get();
        char filename[400];
        snprintf(filename, sizeof filename, "%s/sensors.csv", (dir && dir[0]) ? dir : ".");
        g_sense_file = fopen(filename, "w");
        if (g_sense_file) {
            fprintf(g_sense_file, "seq,t_send,t_recv,count_l,count_r,gyro_angle_raw,gyro_rate_raw,cmd_l,cmd_r\n");
            fflush(g_sense_file);
        }
        fprintf(stderr, "[sense] piggybacked encoder%s reads ON -> %s\n", g_sense_gyro_port >= 0 ? "+gyro" : "", filename);
    }
}

// You know what would be really nice here? The never type `!` from Rust.
// It just got stablized in 1.100.0
// Lowk can we RIIR this entire project lol
void *bt_thread_fn(void *arg) {
    (void)arg;
    while (1) {
        pthread_mutex_lock(&g_cmd.lock);
        while (!g_cmd.have_cmd && !g_cmd.aux_pending && !g_cmd.gyro_pending && !g_cmd.read_pending)
            pthread_cond_wait(&g_cmd.cond, &g_cmd.lock);
        int do_drive = g_cmd.have_cmd;
        int is_stop = g_cmd.is_stop;
        char lp = g_cmd.lpower, rp = g_cmd.rpower;
        int brake = g_cmd.brake;
        int use_regulated = g_cmd.use_regulated;
        int do_aux = g_cmd.aux_pending;
        int aux_port = g_cmd.aux_port;
        int aux_power = g_cmd.aux_power;
        int do_gyro = g_cmd.gyro_pending;
        char gyro_port = g_cmd.gyro_port;
        int gyro_reset = g_cmd.gyro_reset;
        int do_read = g_cmd.read_pending;
        int read_port = g_cmd.read_port;
        g_cmd.read_pending = 0;
        g_cmd.have_cmd = 0;
        g_cmd.aux_pending = 0;
        g_cmd.gyro_pending = 0;
        pthread_mutex_unlock(&g_cmd.lock);

        // The actual blocking BT_* call(s) happen with the lock released,
        // so drive_set()/drive_stop()/drive_set_top_motor() aren't stuck
        // waiting on this - but still only ONE thread (this one) ever
        // touches the BT socket, which is the actual invariant that matters.
        double bt_t0 = maintenant() * 1e3;
        if (do_drive) {
            if (is_stop)
                BT_all_stop(brake);
            else if (use_regulated)
                BT_turn_speed(LEFT_MOTOR, lp, RIGHT_MOTOR, rp);
            else {
                sense_init_once();
                int sent = 0;
                if (g_sense_on) {
                    int count_l = 0, count_r = 0, gyro_angle_raw = 0, gyro_rate_raw = 0;
                    double t_send = maintenant();
                    int rc = BT_turn_read(LEFT_MOTOR, lp, RIGHT_MOTOR, rp,
                                          mask_to_port_number(LEFT_MOTOR), mask_to_port_number(RIGHT_MOTOR),
                                          g_sense_gyro_port, &count_l, &count_r, &gyro_angle_raw, &gyro_rate_raw);
                    double t_recv = maintenant();
                    if (rc == 0) {
                        sent = 1;
                        g_sense_fail_streak = 0;

                        pthread_mutex_lock(&g_cmd.lock);
                        g_sense_last.seq++;
                        g_sense_last.t_send = t_send;
                        g_sense_last.t_recv = t_recv;
                        g_sense_last.count_l = count_l;
                        g_sense_last.count_r = count_r;
                        g_sense_last.gyro_angle_raw = gyro_angle_raw;
                        g_sense_last.gyro_rate_raw = gyro_rate_raw;
                        g_sense_last.has_gyro = g_sense_gyro_port >= 0;
                        g_sense_last.valid = 1;
                        unsigned seq = g_sense_last.seq;
                        pthread_mutex_unlock(&g_cmd.lock);

                        if (g_sense_file) {
                            fprintf(g_sense_file, "%u,%.4f,%.4f,%d,%d,%d,%d,%d,%d\n", seq, t_send, t_recv,
                                    count_l, count_r, gyro_angle_raw, gyro_rate_raw, (int)lp, (int)rp);
                            fflush(g_sense_file);
                        }
                    } else if (++g_sense_fail_streak >= 5) {
                        g_sense_on = 0;
                        fprintf(stderr, "[sense] 5 combined reads failed in a row: switching piggyback OFF, plain BT_turn from now on\n");
                    }
                }
                // Plain command (flag off, or the combined call failed: make sure the motors still get it)
                if (!sent) BT_turn(LEFT_MOTOR, lp, RIGHT_MOTOR, rp);
            }
        }
        if (do_aux) {
            if (aux_power != 0) BT_motor_port_start((char)aux_port, (char)aux_power);
            else BT_motor_port_stop((char)aux_port, 1);
        }
        int gyro_angle = 0, gyro_rate = 0, gyro_ok = 0;
        if (do_gyro)
            gyro_ok = BT_read_gyro(gyro_port, gyro_reset, &gyro_angle, &gyro_rate);
        int read_ok = 0, read_count_a = 0, read_count_b = 0;
        double read_volts = 0, read_ms = 0;
        if (do_read) {
            double t0 = maintenant() * 1e3;
            if (do_read == READ_WHEEL_COUNTS)
                read_ok = (BT_motor_get_count_pair(MOTOR_NO_A, MOTOR_NO_D, &read_count_a, &read_count_b) == 0);
            else if (do_read == READ_PORT_COUNT)
                read_ok = (BT_motor_get_count((char)read_port, &read_count_a) == 0);
            else
                read_ok = (BT_read_battery_voltage(&read_volts) == 0);
            read_ms = maintenant() * 1e3 - t0;
        }
        double bt_dt = maintenant() * 1e3 - bt_t0;
        pthread_mutex_lock(&g_cmd.lock);
        if (do_read) {
            g_cmd.read_ok = read_ok;
            g_cmd.read_count_a = read_count_a;
            g_cmd.read_count_b = read_count_b;
            g_cmd.read_volts = read_volts;
            g_cmd.read_ms = read_ms;
            g_cmd.read_done = 1;
            pthread_cond_broadcast(&g_gyro_done_cond);
        }
        g_bt_calls++;
        g_bt_ms_sum += bt_dt;
        if (bt_dt > g_bt_ms_max) g_bt_ms_max = bt_dt;
        if (do_gyro) {
            g_cmd.gyro_ok = gyro_ok;
            g_cmd.gyro_angle = gyro_angle;
            g_cmd.gyro_rate = gyro_rate;
            g_cmd.gyro_done = 1;
            pthread_cond_broadcast(&g_gyro_done_cond);
        }
        if (do_drive) {
            g_cmd.drive_done = 1;
            pthread_cond_broadcast(&g_gyro_done_cond);
        }
        pthread_mutex_unlock(&g_cmd.lock);
    }
    return NULL;
}

void ensure_bt_thread_started(void) {
    if (g_bt_thread_started)
        return;
    g_bt_thread_started = 1;
    pthread_create(&g_bt_thread, NULL, bt_thread_fn, NULL);
}

// Real-hardware finding, 2026-12-03 (found by a bug-hunt pass right
// after min_move_power was raised 6->25, not yet observed live): the OLD
// per-wheel version of this clamped pl and pr INDEPENDENTLY toward
// +-min_move_power. For a mixed command (small net translate + a real
// turn - exactly what skill_drive_direct/skill_chase send whenever
// there's heading error but low commanded speed), pl=translate+rotate
// and pr=translate-rotate can have very different magnitudes and
// OPPOSITE signs. Concrete case already traced this session: v=4.8,
// w=1.4 -> translate~4.2, rotate~12.6 -> pl=16.8, pr=-8.4. Independently
// flooring each at the new, higher 25.0 would give pl=+25, pr=-25 - ZERO
// net translate ((pl+pr)/2=0) and MORE rotate than commanded (25 vs
// 12.6) - silently turning a "drive forward while turning" command into
// a pure in-place spin with no forward progress at all, while the FSM's
// own world-model keeps believing v=4.8 is happening. Fixed: scale the
// WHOLE PAIR up by one common factor instead, preserving the intended
// translate/rotate ratio and both signs - only pulls the pair up to
// where its larger-magnitude wheel reaches the floor, never flips or
// disproportionately inflates either component.
static double g_min_power = MIN_MOVE_POWER;
void drive_set_min_power(double p) {
    g_min_power = p > MIN_MOVE_POWER ? p : MIN_MOVE_POWER;
}
void apply_min_power_pair(double *pl, double *pr) {
    double min_move_power = g_min_power;
    double mag = fmax(fabs(*pl), fabs(*pr));
    if (mag > 1e-9 && mag < min_move_power) {
        double scale = min_move_power / mag;
        *pl *= scale;
        *pr *= scale;
    }
}

// Caps how much power can change from last frame to this one, so commands
// ramp smoothly instead of jumping (which makes the wheels skid/jolt).
double limit_power_step(double target, double last) {
    // this is the first call, so there's nothing to limit against
    if (last < -999)
        return target;
    // We make sure we don't speed up or slow down too fast or else,
    // very bad things might happen
    return clampd(target, last - MAX_POWER_STEP_PER_FRAME, last + MAX_POWER_STEP_PER_FRAME);
}

// No stiction-pulse rotation (removed 2026-12-04 per user decision: nobody else does it, and
// it made small turns intermittent and hard to model). A small rotate command is instead
// raised to the continuous minimum-move floor by apply_min_power_pair(), so the robot turns
// slowly but continuously and the closed loop stops it. Minimum continuous yaw rate and the
// coast angle after stopping are measured by the ident sequence (logic/ident.c).
static double g_plant_scale = 1.0;
void drive_set_plant_scale(double s) {
    if (s > 0.5 && s < 2.0) g_plant_scale = s;
}

void drive_shape_power(Motion m, int use_regulated, double *pl_out, double *pr_out) {
    double translate, rotate;
    if (use_regulated) {
        translate = m.v / SPEED_API_TO_CMPS_GAIN;
        rotate = (m.w * 180.0 / M_PI) / SPEED_API_TO_DEGPS_GAIN;
    } else {
        // measured V5 map (plantmap.h): affine speed (dead-band ~10), tabulated in-place spin curve, 1.5x more yaw per unit while driving
        translate = plantmap_v_to_power(m.v / (g_plant_scale * drive_gear()));
        rotate = plantmap_w_to_power(m.w / (g_plant_scale * drive_gear()), translate);
    }
    *pl_out = translate + rotate;
    *pr_out = translate - rotate;
}

// Auxiliary motor (the swinger) - queued through the same single BT thread as
// the drive command (exactly one thread may touch the BT socket). power 0 =
// stop. State-tracked so a BT call is issued only on a change. Port/power/
// range of the real swinger are NOT yet known - TODO(NewPlan): set them in
// config.h once measured, and add a timed swing skill on top of this.
static int g_aux_port = -1, g_aux_power = 0;
int drive_get_aux_motor_state(void) { return g_aux_power != 0; }
void drive_set_aux_motor(int port, int power) {
    if (port == g_aux_port && power == g_aux_power) return;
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

void drive_set(Motion m, int use_regulated) {
    // See drive_shape_power() in drive.h for the v/w -> power mapping, the
    // w sign convention (w>0 = angle_of(heading) increases = clockwise on
    // screen = physical RIGHT turn. The old mapping turned every command
    // AWAY from its target) and the in-place-spin static friction compensation.
    double pl, pr;
    // Top-motor control moved OUT of here and into mode_soccer_adapter.c,
    // gated on S_DRIBBLE specifically instead of "any nonzero v" - real
    // test 2026-12-01 found driving WITHOUT a ball (so the roller has
    // nothing between it and whatever it's otherwise touching) got
    // dramatically slower across the board (translation AND rotation both
    // ~15-35x below commanded) the moment the roller started spinning
    // unconditionally whenever moving. "Spin while moving" (this
    // function's old gate) was too broad for what was actually asked for
    // (counteract ball-ground friction while CARRYING it).
    drive_shape_power(m, use_regulated, &pl, &pr);
    pl += MOTOR_TRIM_L;
    pr += MOTOR_TRIM_R;

    apply_min_power_pair(&pl, &pr);

    // The per-frame power ramp would split a static friction pulse (0 -> MIN_SPIN_POWER
    // in one frame) into a weak n-frame ramp that never breaks static
    // friction, so in-place spins skip it.
    if (fabs((pl + pr) / 2.0) >= SPIN_TRANSLATE_MAX_POWER) {
        pl = limit_power_step(pl, g_last_l);
        pr = limit_power_step(pr, g_last_r);
    }

    // Priority mixing (M3-6, logic/mixer.h): when the pair exceeds MAX_POWER
    // the wheel DIFFERENCE (turn authority) is kept and the common-mode
    // translate gives way. The previous proportional scale-down shrank the
    // difference along with the translate, throwing away turn authority on
    // a plant that has very little of it.
    mixer_priority_clip(&pl, &pr, MAX_POWER);

    // TURNING ON THE SPOT BY REGULATED SPEED (ROBO_SPIN_REG=1, off by default): the brick holds each wheel's speed from its own encoder, so a turn happens at the rate asked for. With plain power a small
    // turn often barely moved (Dec 7 logs: 0.3-0.8 rad/s where 1-2 were expected). Dec 4 calibration runs, same call: speed 15-25 turned at 2.2-3.4 rad/s, power 15-25 at 0.1-0.9.
    if (!use_regulated && settings()->spin_reg && fabs((pl + pr) / 2.0) < SPIN_TRANSLATE_MAX_POWER && fabs(m.w) > 0.15) {
        double speed = clampd(fabs(m.w) / settings()->spin_reg_gain, 6.0, 35.0) * (m.w > 0 ? 1.0 : -1.0);
        pl = speed;
        pr = -speed;
        use_regulated = 1;
    }

    // Dedupe (don't call if values are similar to last time), but re-send
    // the identical command every RESEND_S anyway. A dropped/failed
    // BT write would otherwise never be retried, since the dedupe thinks
    // the bot already has it.
    static double last_send_t = -1;
    double now_t = maintenant(); // Delete, we have a maintenant call above
    static int last_regulated = 0;
    if (fabs(pl - g_last_l) < 1.0 && fabs(pr - g_last_r) < 1.0 && use_regulated == last_regulated &&
        now_t - last_send_t < RESEND_S)
        return;
    last_regulated = use_regulated;
    last_send_t = now_t;

    g_last_l = pl;
    g_last_r = pr;

    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    if (g_cmd.have_cmd) g_bt_overwritten++;
    g_cmd.is_stop = 0;
    g_cmd.lpower = (char) lround(pl);
    g_cmd.rpower = (char) lround(pr);
    g_cmd.use_regulated = use_regulated;
    g_cmd.have_cmd = 1;
    pthread_cond_signal(&g_cmd.cond);
    pthread_mutex_unlock(&g_cmd.lock);
}

static int bt_blocking_read(int kind, int *a, int *b, double *volts, double *ms) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    g_cmd.read_pending = kind;
    g_cmd.read_done = 0;
    pthread_cond_signal(&g_cmd.cond);
    while (!g_cmd.read_done)
        pthread_cond_wait(&g_gyro_done_cond, &g_cmd.lock);
    int ok = g_cmd.read_ok;
    if (ok) {
        if (a) *a = g_cmd.read_count_a;
        if (b) *b = g_cmd.read_count_b;
        if (volts) *volts = g_cmd.read_volts;
    }
    if (ms) *ms = g_cmd.read_ms;
    pthread_mutex_unlock(&g_cmd.lock);
    return ok;
}

int drive_bt_read_counts(int *left, int *right, double *ms) {
    return bt_blocking_read(READ_WHEEL_COUNTS, left, right, NULL, ms);
}

int drive_bt_read_battery(double *volts, double *ms) {
    return bt_blocking_read(READ_BATTERY, NULL, NULL, volts, ms);
}

int drive_bt_read_port_count(int port_no, int *count, double *ms) {
    pthread_mutex_lock(&g_cmd.lock);
    g_cmd.read_port = port_no;
    pthread_mutex_unlock(&g_cmd.lock);
    return bt_blocking_read(READ_PORT_COUNT, count, NULL, NULL, ms);
}

// See BTCommand's gyro_pending comment: routes gyro.c's read through the
// same single BT thread instead of calling BT_read_gyro() directly from
// whatever thread calls this (gyro_read_rate() is called from perception.c,
// i.e. the main thread). Blocks the CALLER (not the BT thread) until the
// result is ready - correct, since the caller actually needs the value,
// unlike the fire-and-forget motor-C command above.
int drive_bt_read_gyro(char port, int reset, int *angle, int *rate) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    g_cmd.gyro_pending = 1;
    g_cmd.gyro_port = port;
    g_cmd.gyro_reset = reset;
    g_cmd.gyro_done = 0;
    pthread_cond_signal(&g_cmd.cond);
    while (!g_cmd.gyro_done)
        pthread_cond_wait(&g_gyro_done_cond, &g_cmd.lock);
    int ok = g_cmd.gyro_ok;
    if (ok) {
        *angle = g_cmd.gyro_angle;
        *rate = g_cmd.gyro_rate;
    }
    pthread_mutex_unlock(&g_cmd.lock);
    return ok;
}

void drive_raw_turn(int lpower, int rpower) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    if (g_cmd.have_cmd) g_bt_overwritten++;
    g_cmd.is_stop = 0;
    g_cmd.lpower = (char)lpower;
    g_cmd.rpower = (char)rpower;
    g_cmd.use_regulated = 0;
    g_cmd.have_cmd = 1;
    pthread_cond_signal(&g_cmd.cond);
    pthread_mutex_unlock(&g_cmd.lock);
    g_last_l = lpower;
    g_last_r = rpower;
}

// Same as drive_raw_turn() but through BT_turn_speed: the BRICK regulates each wheel's speed from its own encoder
// (closed loop on the brick, battery-independent). Used by the ident sequence (ROBO_IDENT_REG=1) to measure it.
void drive_raw_turn_reg(int lspeed, int rspeed) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    if (g_cmd.have_cmd) g_bt_overwritten++;
    g_cmd.is_stop = 0;
    g_cmd.lpower = (char)lspeed;
    g_cmd.rpower = (char)rspeed;
    g_cmd.use_regulated = 1;
    g_cmd.have_cmd = 1;
    pthread_cond_signal(&g_cmd.cond);
    pthread_mutex_unlock(&g_cmd.lock);
    g_last_l = lspeed;
    g_last_r = rspeed;
}

void drive_raw_stop(int brake) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    if (g_cmd.have_cmd) g_bt_overwritten++;
    g_cmd.is_stop = 1;
    g_cmd.brake = brake;
    g_cmd.have_cmd = 1;
    pthread_cond_signal(&g_cmd.cond);
    pthread_mutex_unlock(&g_cmd.lock);
    g_last_l = 0;
    g_last_r = 0;
}

// Same as drive_raw_stop(), but waits (bounded, see below) until
// bt_thread_fn has actually sent the stop over the socket. Found needed
// 2026-12-02: imageCapture.c's 'q' (quit) key used to call BT_all_stop()
// directly (same concurrency bug as everywhere else fixed this session) -
// the obvious fix, routing it through drive_raw_stop() like every other
// key, is WRONG here specifically, because 'q' calls exit(0) immediately
// afterward, and drive_raw_stop() is fire-and-forget: exit(0) can tear
// down every thread, including bt_thread_fn, before it ever wakes up and
// sends the command, silently leaving the motors running on quit instead
// of freezing on quit - trading one real bug for a different real bug.
// This variant guarantees the command is actually out before returning,
// same proven wait-for-completion pattern drive_bt_read_gyro() already
// uses.
//
// Bounded wait added 2026-12-03: roboSoccer.c's SIGINT handler started
// calling this (to fix BT_all_stop()'s own direct-call race), but an
// UNCONDITIONAL wait here means Ctrl+C can no longer exit at all if
// bt_thread_fn is itself wedged on a hung BT call (no socket timeout on
// the EV3 link - a real, pre-existing risk, not hypothetical). Confirmed
// on real hardware: multiple Ctrl+C presses did nothing, had to
// pkill -9 to regain the terminal with the robot still moving. A
// shutdown path must always return control to the user within a bounded
// time, even in the worst case where the "clean" stop can't be
// confirmed - so this gives up after DRIVE_STOP_SYNC_TIMEOUT_S and
// returns anyway; _exit(0) runs right after in the caller either way.
void drive_raw_stop_sync(int brake) {
    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    if (g_cmd.have_cmd) g_bt_overwritten++;
    g_cmd.is_stop = 1;
    g_cmd.brake = brake;
    g_cmd.have_cmd = 1;
    g_cmd.drive_done = 0;
    pthread_cond_signal(&g_cmd.cond);
    struct timespec deadline;
    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += DRIVE_STOP_SYNC_TIMEOUT_S;
    while (!g_cmd.drive_done) {
        if (pthread_cond_timedwait(&g_gyro_done_cond, &g_cmd.lock, &deadline) != 0)
            break; // timed out - bt_thread_fn is wedged, give up and let the caller exit anyway
    }
    pthread_mutex_unlock(&g_cmd.lock);
    g_last_l = 0;
    g_last_r = 0;
}

void drive_get_last_power(double *left, double *right) {
    *left = g_last_l < -999 ? 0 : g_last_l;
    *right = g_last_r < -999 ? 0 : g_last_r;
}

void drive_stop(int brake) {
    g_last_l = 0;
    g_last_r = 0;
    if (g_aux_port >= 0) drive_set_aux_motor(g_aux_port, 0);

    ensure_bt_thread_started();
    pthread_mutex_lock(&g_cmd.lock);
    if (g_cmd.have_cmd) g_bt_overwritten++;
    g_cmd.is_stop = 1;
    g_cmd.brake = brake;
    g_cmd.have_cmd = 1;
    pthread_cond_signal(&g_cmd.cond);
    pthread_mutex_unlock(&g_cmd.lock);
}
