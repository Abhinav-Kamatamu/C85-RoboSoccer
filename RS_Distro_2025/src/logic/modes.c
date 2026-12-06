/***************************************************
 CSC C85 RoboSoccer - AI modes (NewPlan skeleton)

 All three modes are currently STUBS: they run perception, log the frame
 (so world.log keeps being produced exactly as before), and command zero
 motion. Replace the body of each with the new estimator/controller/strategy.
***************************************************/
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
static int ident_enabled(void) { const char *e = getenv("ROBO_IDENT"); return e && e[0] == '1'; }

typedef struct { double t_cmd, t_stop, t_end; int c0l, c0r, c1l, c1r, have0, have1; double rd_ms0, rd_ms1; } EvRec;

static void ident_run_frame(const World *world) {
    static int inited = 0, tacho = 0, reg = 0;
    static FILE *fe = NULL;
    static EvRec rec;
    static double batt0 = NAN, batt0_ms = NAN;
    if (!inited) {
        inited = 1;
        { const char *pe = getenv("ROBO_IDENT_PUSH"), *se = getenv("ROBO_IDENT_SWING"), *sm = getenv("ROBO_IDENT_SWING_MS");
          const char *xe = getenv("ROBO_IDENT_EXTRAS_ONLY");
          ident_init_ex(pe && pe[0] == '1' ? 1 : (pe && strcmp(pe, "rev") == 0 ? 2 : 0), se ? atoi(se) : 0, sm ? atoi(sm) / 1000.0 : 0.3, xe && xe[0] == '1'); }
        drive_raw_stop(1);   // the self-ID at startup leaves the wheels running: stop them before anything else
        const char *te = getenv("ROBO_IDENT_TACHO"); tacho = te && te[0] == '1';
        const char *re = getenv("ROBO_IDENT_REG"); reg = re && re[0] == '1';
        char fn[400]; const char *dir = log_dir_get();
        snprintf(fn, sizeof fn, "%s/ident_events.csv", (dir && dir[0]) ? dir : ".");
        fe = fopen(fn, "w");
        if (fe) { fprintf(fe, "id,kind,l,r,brake,leg_s,t_cmd,t_stop,t_end,c0l,c0r,c1l,c1r,rd_ms0,rd_ms1,status\n"); fflush(fe); }
        fprintf(stderr, "[ident] %d events -> %s (tacho reads %s, wheel mode %s)\n", ident_event_count(), fn, tacho ? "ON" : "off", reg ? "REGULATED SPEED" : "open-loop power");
        double v = NAN, ms = NAN; if (drive_bt_read_battery(&v, &ms)) batt0 = v; batt0_ms = ms;
        fprintf(stderr, "[ident] battery %.2f V (read took %.1f ms)\n", batt0, batt0_ms);
    }
    {   // ENTER from the terminal (non-blocking): releases a waiting ball swing
        fd_set rfds; FD_ZERO(&rfds); FD_SET(0, &rfds); struct timeval tv = {0, 0};
        if (select(1, &rfds, NULL, NULL, &tv) > 0) { char buf[256]; ssize_t n = read(0, buf, sizeof buf); if (n > 0) ident_notify_enter(); else if (n == 0) { /* stdin closed: ignore */ } }
    }
    IdentOut o; ident_step(world, &o);
    switch (o.act) {
    case ID_READ_START:
        memset(&rec, 0, sizeof rec); rec.t_cmd = rec.t_stop = rec.t_end = NAN;
        if (o.kind && strncmp(o.kind, "swing", 5) == 0) { double ms; rec.have0 = drive_bt_read_port_count(MOTOR_NO_C, &rec.c0l, &ms); rec.c0r = 0; rec.rd_ms0 = ms; }
        else if (tacho) { double ms; rec.have0 = drive_bt_read_counts(&rec.c0l, &rec.c0r, &ms); rec.rd_ms0 = ms; }
        break;
    case ID_PROMPT: fprintf(stderr, "\n[ident] >>> %s <<<\n", o.msg ? o.msg : "?"); break;
    case ID_SWING: rec.t_cmd = maintenant(); drive_set_aux_motor(SWINGER_PORT, o.l); break;
    case ID_SWING_POLL: {   // arm angle vs time during a swing: one encoder read (~40 ms) per poll
        static FILE *ft = NULL; if (!ft) { char fn[400]; const char *dir = log_dir_get(); snprintf(fn, sizeof fn, "%s/swing_trace.csv", (dir && dir[0]) ? dir : "."); ft = fopen(fn, "w"); if (ft) fprintf(ft, "event,kind,t,count_c,rd_ms\n"); }
        int cc = 0; double ms = 0; double tt = maintenant(); int okr = drive_bt_read_port_count(MOTOR_NO_C, &cc, &ms);
        if (ft && okr) { fprintf(ft, "%d,%s,%.3f,%d,%.1f\n", o.event_id, o.kind ? o.kind : "?", tt, cc, ms); fflush(ft); } break; }
    case ID_SWING_STOP: if (isnan(rec.t_stop) && !isnan(rec.t_cmd)) rec.t_stop = maintenant(); drive_set_aux_motor(SWINGER_PORT, 0); break;
    case ID_COMMAND:
        if (o.new_event) rec.t_cmd = maintenant();
        if (reg) drive_raw_turn_reg(o.l, o.r); else drive_raw_turn(o.l, o.r);
        break;
    case ID_RESEND: if (reg) drive_raw_turn_reg(o.l, o.r); else drive_raw_turn(o.l, o.r); break;
    case ID_STOP:
        { static int n = 0; if (o.event_id < 0 && n < 4) { n++; fprintf(stderr, "[ident] holding the wheels stopped (all-stop sent)\n"); } }
        if (o.event_id >= 0 && isnan(rec.t_stop) && !isnan(rec.t_cmd)) rec.t_stop = maintenant();
        drive_raw_stop(o.brake);
        break;
    case ID_READ_END:
        rec.t_end = maintenant();
        if (o.kind && strncmp(o.kind, "swing", 5) == 0) { double ms; rec.have1 = drive_bt_read_port_count(MOTOR_NO_C, &rec.c1l, &ms); rec.c1r = 0; rec.rd_ms1 = ms; }
        else if (tacho) { double ms; rec.have1 = drive_bt_read_counts(&rec.c1l, &rec.c1r, &ms); rec.rd_ms1 = ms; }
        break;
    case ID_RECORD_END:
        if (fe) {
            fprintf(fe, "%d,%s,%d,%d,%d,%.2f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%.1f,%.1f,%s\n", o.event_id, o.kind ? o.kind : "?", o.l, o.r, o.brake, o.leg_s,
                    rec.t_cmd, rec.t_stop, rec.t_end, rec.have0 ? rec.c0l : -999999, rec.have0 ? rec.c0r : -999999,
                    rec.have1 ? rec.c1l : -999999, rec.have1 ? rec.c1r : -999999, rec.rd_ms0, rec.rd_ms1, o.status ? o.status : "ok");
            fflush(fe);
        }
        break;
    case ID_FINISHED: {
        static int done = 0;
        if (!done) {
            done = 1; drive_raw_stop(1);
            double v = NAN, ms = NAN; int ok = drive_bt_read_battery(&v, &ms);
            unsigned calls, ovw; double avg, mx; drive_get_bt_stats(&calls, &ovw, &avg, &mx);
            char fn[400]; const char *dir = log_dir_get(); snprintf(fn, sizeof fn, "%s/ident_meta.txt", (dir && dir[0]) ? dir : ".");
            FILE *fm = fopen(fn, "w");
            if (fm) { fprintf(fm, "battery_start_V=%.3f\nbattery_end_V=%.3f\nbattery_read_ms=%.1f\nbt_calls=%u\nbt_overwritten=%u\nbt_avg_ms=%.1f\nbt_max_ms=%.1f\ntacho=%d\nregulated=%d\ncomplete=%d\nevents_reached=%d\nevents_total=%d\n", batt0, ok ? v : NAN, ms, calls, ovw, avg, mx, tacho, reg, !ident_aborted(), ident_events_done(), ident_event_count()); fclose(fm); }
            if (ident_aborted()) fprintf(stderr, "\n[ident] *** ABORTED, NOT COMPLETE: robot lost from the camera for 15 s after event %d of %d. Data so far is saved; this run is PARTIAL. Re-run it. ***\n", ident_events_done(), ident_event_count());
            else fprintf(stderr, "[ident] COMPLETE (%d events). Battery %.2f -> %.2f V. Stop the program (Ctrl+C) and copy the log folder.\n", ident_event_count(), batt0, ok ? v : NAN);
        }
        break;
    }
    default: break;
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

// ROBO_BRAIN=1 enables the new soccer brain (logic/soccer.c): world -> ball memory -> role -> shot planner -> controllers. UNTESTED ON HARDWARE and the controller
// constants (config.h "controllers") are placeholders until the ident calibration, so it is opt-in. ROBO_OPP_SPEED=<cm/s> sets the assumed opponent speed
// (the opponent configuration is set manually before a game). ROBO_IDENT=1 always takes priority (calibration run).
static int brain_enabled(void) { const char *e = getenv("ROBO_BRAIN"); return e && e[0] == '1'; }
void mode_soccer_step(struct RoboAI *ai, struct blob *blobs) {
    if (ident_enabled() || !brain_enabled()) { stub_step(ai, blobs, "soccer"); return; }
    static Brain brain; static int inited = 0;
    if (!inited) {
        inited = 1; brain_init(&brain);
        const char *os = getenv("ROBO_OPP_SPEED"); if (os && atof(os) > 1.0) { brain.opp_speed = atof(os); brain.opp_speed_fixed = 1; }
        {   // the plant map was measured at ~7.2 V; Run S at 8.08 V (2026-12-05): forward gain 0.715 vs 0.628 (+14 %), spin yaw +12..18 % at d=25..40: ~16 % per volt. Scale the demands by the battery voltage. env ROBO_PLANT_SCALE=<x> overrides.
            double sc = 1.0; const char *pe = getenv("ROBO_PLANT_SCALE");
            if (pe && atof(pe) > 0.5) sc = atof(pe);
            else { double v = NAN, ms = NAN; if (drive_bt_read_battery(&v, &ms) && v > 5.0 && v < 10.0) { sc = 1.0 + 0.16 * (v - 7.2); if (sc < 0.85) sc = 0.85; if (sc > 1.25) sc = 1.25; fprintf(stderr, "[brain] battery %.2f V -> plant scale %.3f (map measured at 7.2 V)\n", v, sc); } }
            drive_set_plant_scale(sc);
        }
        const char *ad = getenv("ROBO_ADAPT"); if (ad && ad[0] == '1') brain.adapt_on = 1;   // online speed/turn-rate gain adaptation is ON by default; ROBO_ADAPT=0 disables it (A/B on the robot)
        fprintf(stderr, "[brain] soccer brain ENABLED (opponent speed assumed %.0f cm/s, gain adaptation %s). Controller constants are placeholders.\n", brain.opp_speed, brain.adapt_on ? "ON" : "off");
    }
    track_agents(ai, blobs);
    World world; double now = maintenant(); world_from_ai(ai, sx, sy, now, &world);
    Motion motion = {0, 0}; BrainDbg dbg; brain_step(&brain, &world, &motion, &dbg);
    if (brain.swing_new) { brain.swing_new = 0; drive_set_aux_motor(SWINGER_PORT, brain.swing_out); }   // swinger shot sequence (soccer.c): kick power, stop, return power, stop
    Vec2 zero = {0, 0};
    WORLD_LOG_FRAME(ai, botCol, AIMode, ai->st.state, &world, motion, zero, zero, zero, dbg.target, 0, 0);
    perception_set_last_cmd_v(motion.v);
    drive_set(motion, drive_get_regulated_speed());
}
void mode_penalty_step(struct RoboAI *ai, struct blob *blobs) { stub_step(ai, blobs, "penalty"); }
void mode_chase_step(struct RoboAI *ai, struct blob *blobs)   { stub_step(ai, blobs, "chase"); }
