/***************************************************
 CSC C85 RoboSoccer - AI modes (NewPlan skeleton)

 All three modes are currently STUBS: they run perception, log the frame
 (so world.log keeps being produced exactly as before), and command zero
 motion. Replace the body of each with the new estimator/controller/strategy.
***************************************************/
#include "blitz.h"
#include "modes.h"
#include "../roboAI.h"
#include "drive.h"
#include "perception.h"
#include "clock.h"
#include "ident.h"
#include "soccer.h"
#include "../API/ev3_motor_ext.h"
#include <stdio.h>
#include <sys/select.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

extern int sx;
extern int sy;
extern int botCol;
extern int AIMode;


// ---------------------------------------------------------------------------------------------
// ROBO_IDENT=1: automatic plant-identification run (see logic/ident.h). Replaces the stub body.
// ROBO_IDENT_TACHO=1 additionally reads the wheel encoders before/after every event.
// ---------------------------------------------------------------------------------------------
extern const char *log_dir_get(void);

static int ident_enabled(void) {
    const char *env = getenv("ROBO_IDENT");
    return env && env[0] == '1';
}

// Everything recorded about one ident event (one row of ident_events.csv)
typedef struct {
    double t_cmd, t_stop, t_end;                   // when the command was sent / stopped / the event ended
    int start_count_l, start_count_r;              // wheel (or swinger) encoder counts before the event
    int end_count_l, end_count_r;                  // ... and after it
    int have_start, have_end;                      // whether those reads succeeded
    double start_read_ms, end_read_ms;             // how long each read took
} EventRecord;

static int is_swing_kind(const char *kind) { return kind && strncmp(kind, "swing", 5) == 0; }

static void ident_run_frame(const World *world) {
    static int inited = 0, read_tacho = 0, regulated = 0;
    static FILE *events_file = NULL;
    static EventRecord rec;
    static double battery_start = NAN, battery_read_ms = NAN;

    if (!inited) {
        inited = 1;
        {
            const char *push_env = getenv("ROBO_IDENT_PUSH"), *swing_env = getenv("ROBO_IDENT_SWING");
            const char *swing_ms_env = getenv("ROBO_IDENT_SWING_MS"), *extras_only_env = getenv("ROBO_IDENT_EXTRAS_ONLY");
            int do_push = push_env && push_env[0] == '1' ? 1 : (push_env && strcmp(push_env, "rev") == 0 ? 2 : 0);
            ident_init_ex(do_push, swing_env ? atoi(swing_env) : 0,
                          swing_ms_env ? atoi(swing_ms_env) / 1000.0 : 0.3,
                          extras_only_env && extras_only_env[0] == '1');
        }
        drive_raw_stop(1);   // the self-ID at startup leaves the wheels running: stop them before anything else

        const char *tacho_env = getenv("ROBO_IDENT_TACHO");
        read_tacho = tacho_env && tacho_env[0] == '1';
        const char *reg_env = getenv("ROBO_IDENT_REG");
        regulated = reg_env && reg_env[0] == '1';

        char filename[400];
        const char *dir = log_dir_get();
        snprintf(filename, sizeof filename, "%s/ident_events.csv", (dir && dir[0]) ? dir : ".");
        events_file = fopen(filename, "w");
        if (events_file) {
            fprintf(events_file, "id,kind,l,r,brake,leg_s,t_cmd,t_stop,t_end,c0l,c0r,c1l,c1r,rd_ms0,rd_ms1,status\n");
            fflush(events_file);
        }
        fprintf(stderr, "[ident] %d events -> %s (tacho reads %s, wheel mode %s)\n", ident_event_count(), filename,
                read_tacho ? "ON" : "off", regulated ? "REGULATED SPEED" : "open-loop power");

        double volts = NAN, ms = NAN;
        if (drive_bt_read_battery(&volts, &ms)) battery_start = volts;
        battery_read_ms = ms;
        fprintf(stderr, "[ident] battery %.2f V (read took %.1f ms)\n", battery_start, battery_read_ms);
    }

    {
        // ENTER from the terminal (non-blocking): releases a waiting ball swing
        fd_set read_set;
        FD_ZERO(&read_set);
        FD_SET(0, &read_set);
        struct timeval no_wait = {0, 0};
        if (select(1, &read_set, NULL, NULL, &no_wait) > 0) {
            char buf[256];
            ssize_t n = read(0, buf, sizeof buf);
            if (n > 0) ident_notify_enter();
            // n == 0: stdin closed, ignore
        }
    }

    IdentOut out;
    ident_step(world, &out);
    switch (out.act) {
    case ID_READ_START:
        memset(&rec, 0, sizeof rec);
        rec.t_cmd = rec.t_stop = rec.t_end = NAN;
        if (is_swing_kind(out.kind)) {
            double ms;
            rec.have_start = drive_bt_read_port_count(MOTOR_NO_C, &rec.start_count_l, &ms);
            rec.start_count_r = 0;
            rec.start_read_ms = ms;
        } else if (read_tacho) {
            double ms;
            rec.have_start = drive_bt_read_counts(&rec.start_count_l, &rec.start_count_r, &ms);
            rec.start_read_ms = ms;
        }
        break;

    case ID_PROMPT:
        fprintf(stderr, "\n[ident] >>> %s <<<\n", out.msg ? out.msg : "?");
        break;

    case ID_SWING:
        rec.t_cmd = maintenant();
        drive_set_aux_motor(SWINGER_PORT, out.l);
        break;

    case ID_SWING_POLL: {
        // Arm angle vs time during a swing: one encoder read (~40 ms) per poll
        static FILE *trace_file = NULL;
        if (!trace_file) {
            char filename[400];
            const char *dir = log_dir_get();
            snprintf(filename, sizeof filename, "%s/swing_trace.csv", (dir && dir[0]) ? dir : ".");
            trace_file = fopen(filename, "w");
            if (trace_file) fprintf(trace_file, "event,kind,t,count_c,rd_ms\n");
        }
        int count = 0;
        double read_ms = 0;
        double t = maintenant();
        int read_ok = drive_bt_read_port_count(MOTOR_NO_C, &count, &read_ms);
        if (trace_file && read_ok) {
            fprintf(trace_file, "%d,%s,%.3f,%d,%.1f\n", out.event_id, out.kind ? out.kind : "?", t, count, read_ms);
            fflush(trace_file);
        }
        break;
    }

    case ID_SWING_STOP:
        if (isnan(rec.t_stop) && !isnan(rec.t_cmd)) rec.t_stop = maintenant();
        drive_set_aux_motor(SWINGER_PORT, 0);
        break;

    case ID_COMMAND:
        if (out.new_event) rec.t_cmd = maintenant();
        if (regulated) drive_raw_turn_reg(out.l, out.r);
        else drive_raw_turn(out.l, out.r);
        break;

    case ID_RESEND:
        if (regulated) drive_raw_turn_reg(out.l, out.r);
        else drive_raw_turn(out.l, out.r);
        break;

    case ID_STOP: {
        static int hold_messages = 0;
        if (out.event_id < 0 && hold_messages < 4) {
            hold_messages++;
            fprintf(stderr, "[ident] holding the wheels stopped (all-stop sent)\n");
        }
        if (out.event_id >= 0 && isnan(rec.t_stop) && !isnan(rec.t_cmd)) rec.t_stop = maintenant();
        drive_raw_stop(out.brake);
        break;
    }

    case ID_READ_END:
        rec.t_end = maintenant();
        if (is_swing_kind(out.kind)) {
            double ms;
            rec.have_end = drive_bt_read_port_count(MOTOR_NO_C, &rec.end_count_l, &ms);
            rec.end_count_r = 0;
            rec.end_read_ms = ms;
        } else if (read_tacho) {
            double ms;
            rec.have_end = drive_bt_read_counts(&rec.end_count_l, &rec.end_count_r, &ms);
            rec.end_read_ms = ms;
        }
        break;

    case ID_RECORD_END:
        if (events_file) {
            fprintf(events_file, "%d,%s,%d,%d,%d,%.2f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%.1f,%.1f,%s\n",
                    out.event_id, out.kind ? out.kind : "?", out.l, out.r, out.brake, out.leg_s,
                    rec.t_cmd, rec.t_stop, rec.t_end,
                    rec.have_start ? rec.start_count_l : -999999, rec.have_start ? rec.start_count_r : -999999,
                    rec.have_end ? rec.end_count_l : -999999, rec.have_end ? rec.end_count_r : -999999,
                    rec.start_read_ms, rec.end_read_ms, out.status ? out.status : "ok");
            fflush(events_file);
        }
        break;

    case ID_FINISHED: {
        static int finished = 0;
        if (!finished) {
            finished = 1;
            drive_raw_stop(1);
            double volts = NAN, ms = NAN;
            int battery_ok = drive_bt_read_battery(&volts, &ms);
            unsigned calls, overwritten;
            double avg_ms, max_ms;
            drive_get_bt_stats(&calls, &overwritten, &avg_ms, &max_ms);

            char filename[400];
            const char *dir = log_dir_get();
            snprintf(filename, sizeof filename, "%s/ident_meta.txt", (dir && dir[0]) ? dir : ".");
            FILE *meta = fopen(filename, "w");
            if (meta) {
                fprintf(meta, "battery_start_V=%.3f\nbattery_end_V=%.3f\nbattery_read_ms=%.1f\nbt_calls=%u\nbt_overwritten=%u\n"
                              "bt_avg_ms=%.1f\nbt_max_ms=%.1f\ntacho=%d\nregulated=%d\ncomplete=%d\nevents_reached=%d\nevents_total=%d\n",
                        battery_start, battery_ok ? volts : NAN, ms, calls, overwritten, avg_ms, max_ms,
                        read_tacho, regulated, !ident_aborted(), ident_events_done(), ident_event_count());
                fclose(meta);
            }
            if (ident_aborted()) {
                fprintf(stderr, "\n[ident] *** ABORTED, NOT COMPLETE: robot lost from the camera for 15 s after event %d of %d. Data so far is saved; this run is PARTIAL. Re-run it. ***\n",
                        ident_events_done(), ident_event_count());
            } else {
                fprintf(stderr, "[ident] COMPLETE (%d events). Battery %.2f -> %.2f V. Stop the program (Ctrl+C) and copy the log folder.\n",
                        ident_event_count(), battery_start, battery_ok ? volts : NAN);
            }
        }
        break;
    }

    default:
        break;
    }
}

static void stub_step(struct RoboAI *ai, struct blob *blobs, const char *name) {
    static int warned = 0;
    if (!warned) {
        warned = 1;
        fprintf(stderr, "[NewPlan] %s mode is a stub: perception + logging only, robot will not move.\n", name);
    }
    track_agents(ai, blobs);
    World world;
    double now = maintenant();
    world_from_ai(ai, sx, sy, now, &world);
    Motion motion = {0, 0};
    Vec2 zero = {0, 0};
    WORLD_LOG_FRAME(ai, botCol, AIMode, ai->st.state, &world, motion, zero, zero, zero, zero, 0, 0);
    perception_set_last_cmd_v(motion.v);
    if (ident_enabled()) { ident_run_frame(&world); return; }
    drive_set(motion, drive_get_regulated_speed());
}

// ROBO_BRAIN=1 enables the new soccer brain (logic/soccer.c): world -> ball memory -> role -> shot planner
// -> controllers. UNTESTED ON HARDWARE and the controller constants (config.h "controllers") are
// placeholders until the ident calibration, so it is opt-in. ROBO_OPP_SPEED=<cm/s> sets the assumed
// opponent speed (the opponent configuration is set manually before a game). ROBO_IDENT=1 always takes
// priority (calibration run).
static int brain_enabled(void) {
    const char *env = getenv("ROBO_BRAIN");
    return env && env[0] == '1';
}

void mode_soccer_step(struct RoboAI *ai, struct blob *blobs) {
    if (ident_enabled() || !brain_enabled()) {
        stub_step(ai, blobs, "soccer");
        return;
    }

    static Brain brain;
    static int inited = 0;
    if (!inited) {
        inited = 1;
        brain_init(&brain);

        const char *opp_speed_env = getenv("ROBO_OPP_SPEED");
        if (opp_speed_env && atof(opp_speed_env) > 1.0) {
            brain.opp_speed = atof(opp_speed_env);
            brain.opp_speed_fixed = 1;
        }

        {
            // The plant map was measured at ~7.2 V; Run S at 8.08 V (2026-12-05): forward gain 0.715 vs 0.628
            // (+14 %), spin yaw +12..18 % at d=25..40: ~16 % per volt. Scale the demands by the battery
            // voltage. env ROBO_PLANT_SCALE=<x> overrides.
            double plant_scale = 1.0;
            const char *scale_env = getenv("ROBO_PLANT_SCALE");
            if (scale_env && atof(scale_env) > 0.5) {
                plant_scale = atof(scale_env);
            } else {
                double volts = NAN, ms = NAN;
                if (drive_bt_read_battery(&volts, &ms) && volts > 5.0 && volts < 10.0) {
                    plant_scale = 1.0 + 0.16 * (volts - 7.35);   // 7.35 V = the battery during the data motion.cal was fitted on
                    if (plant_scale < 0.85) plant_scale = 0.85;
                    if (plant_scale > 1.25) plant_scale = 1.25;
                    fprintf(stderr, "[brain] battery %.2f V -> plant scale %.3f (motion.cal fitted at about 7.35 V)\n", volts, plant_scale);
                }
            }
            drive_set_plant_scale(plant_scale);
            blitz_set_plant_scale(plant_scale);
        }

        // Online speed / turn-rate gain adaptation is OFF by default; ROBO_ADAPT=1 enables it (A/B on the robot)
        const char *adapt_env = getenv("ROBO_ADAPT");
        if (adapt_env && adapt_env[0] == '1') brain.adapt_on = 1;
        fprintf(stderr, "[brain] soccer brain ENABLED (opponent speed assumed %.0f cm/s, gain adaptation %s). Controller constants are placeholders.\n",
                brain.opp_speed, brain.adapt_on ? "ON" : "off");
    }

    track_agents(ai, blobs);
    World world;
    double now = maintenant();
    world_from_ai(ai, sx, sy, now, &world);

    Motion motion = {0, 0};
    BrainDbg debug;
    brain_step(&brain, &world, &motion, &debug);

    // Terminal: one line, only when some state changes (the full per-frame detail goes to world.log)
    char state_text[420];
    brain_describe(&debug, state_text, sizeof state_text);
    {
        static char last_state_text[420] = "";
        if (strcmp(state_text, last_state_text) != 0) {
            fprintf(stderr, "[brain] t=%.2f %s\n", now, state_text);
            strncpy(last_state_text, state_text, sizeof last_state_text - 1);
        }
    }

    // Swinger shot sequence (soccer.c): kick power, stop, return power, stop
    if (brain.swing_new) {
        brain.swing_new = 0;
        drive_set_aux_motor(SWINGER_PORT, brain.swing_out);
    }

    {
        WorldLogBrain lb;
        lb.defence = debug.defence;
        lb.defence_name = defence_state_name(debug.defence);
        lb.role = (int)debug.role;
        lb.phase = (int)debug.phase;
        lb.zone = debug.zone;
        lb.own_at_low_x = debug.own_at_low_x;
        lb.pushing = debug.defence_pushing;
        lb.ball_est = debug.ball_est;
        lb.ball_vel_filt = debug.ball_vel_filt;
        lb.opp_vel_filt = debug.opp_vel_filt;
        lb.self_pred = debug.self_pred;
        lb.defence_steer = debug.defence_steer;
        lb.target = debug.target;
        lb.psi_pred = debug.psi_pred;
        lb.opp_speed = debug.opp_speed;
        snprintf(lb.diag, sizeof lb.diag, "%s", state_text);
        world_log_set_brain(&lb);
    }
    Vec2 zero = {0, 0};
    WORLD_LOG_FRAME(ai, botCol, AIMode, ai->st.state, &world, motion, zero, zero, zero, debug.target, 0, 0);
    perception_set_last_cmd_v(motion.v);
    // NOT MOVING although told to: with mostly one wheel driving, the 25-power floor moved the robot in 8 % of cases (logs 2026-12-07). After 0.5 s without motion raise the floor for a moment.
    {
        static Vec2 ref;
        static double ref_psi, ref_t, boost_until;
        double psi = atan2(world.self.heading.y, world.self.heading.x);
        int wanted = fabs(motion.v) > 0.5 || fabs(motion.w) > 0.05;
        if (!wanted || !world.self.valid || hypot(world.self.pos.x - ref.x, world.self.pos.y - ref.y) > 1.5 || fabs(atan2(sin(psi - ref_psi), cos(psi - ref_psi))) > 0.1) {
            ref = world.self.pos;
            ref_psi = psi;
            ref_t = now;
        } else if (now - ref_t > 0.5)
            boost_until = now + 0.4;
        drive_set_min_power(now < boost_until ? 45.0 : 0.0);
    }
    drive_set(motion, drive_get_regulated_speed());
}

void mode_penalty_step(struct RoboAI *ai, struct blob *blobs) { stub_step(ai, blobs, "penalty"); }
void mode_chase_step(struct RoboAI *ai, struct blob *blobs) { stub_step(ai, blobs, "chase"); }
