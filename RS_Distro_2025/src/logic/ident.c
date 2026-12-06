#include "ident.h"
#include "vec2.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef IDENT_DEBUG
#define DBG(...) fprintf(stderr, __VA_ARGS__)
#else
#define DBG(...) ((void)0)
#endif

#define MAX_EVENTS 128
#define REST_S 1.5
#define MARGIN_CM 25.0       // soft box: keep this far inside the clicked field box (goal protrusions + the robot's own length)
#define HARD_MARGIN_CM 17.0  // abort an event when the robot goes outside this
#define REHOME_SPIN_POWER 40
#define REHOME_DRIVE_POWER 30
#define RESEND_S_DEFAULT 0.5
static double resend_s(void) { return RESEND_S_DEFAULT; }
// ROBO_SENSE: dense (70 ms) combined telegrams ONLY for the first 0.6 s of an event (the latency split needs the encoder around the onset); streaming them for the whole event stalled the brick for ~2.7 s around the stop, the STOP was lost and the robot drove into the wall (Run S reruns 150321, 151011, 2026-12-05)
static double event_resend_s(double age) { static int sense = -1; if (sense < 0) sense = getenv("ROBO_SENSE") != NULL; return (sense && age < 0.6) ? 0.07 : RESEND_S_DEFAULT; }   // with ROBO_SENSE the combined drive+encoder telegram must go out every ~45 ms or the latency split has no samples (Run S 2026-12-05: 1 sample per 0.5 s)
#define MAX_REHOME_TRIES 4
#define PUSH_BALL_CM 35.0    // ball placed this far ahead of the funnel front

typedef struct { const char *kind; int l, r, brake; double leg; double rest; } Ev;   // rest<=0 -> REST_S
static int g_aborted = 0;   // 1 = the sequence gave up (robot not seen for 15 s) before finishing all events
static Ev g_ev[MAX_EVENTS];
static int g_nev = 0;

typedef enum { S_INIT, S_WAIT_VISION, S_PRE, S_RH_TURN, S_RH_SETTLE, S_RH_DRIVE, S_READ0, S_WAITBALL, S_CMD, S_RUN,
               S_STOP, S_REST, S_READ1, S_END, S_DONE } St;
static St g_st = S_INIT;
static double g_t_stop_rep = 0, g_t_room = 0; static int g_room_prompted = 0, g_enter = 0, g_prompted_enter = 0;
void ident_notify_enter(void) { g_enter = 1; }
static int g_skip_main = 0; static double g_t_idle_stop = 0;
static int g_do_push = 0, g_swing_power = 0; static double g_swing_s = 0.3;
static int g_prompted = 0; static double g_ball_since = 0, g_contact_t = 0; static Vec2 g_ball_ref = {0, 0};
static int is_swing(const Ev *e) { return e && strncmp(e->kind, "swing", 5) == 0; }
static int needs_ball(const Ev *e) { return e && (strcmp(e->kind, "push") == 0 || strcmp(e->kind, "swing") == 0); }
static int g_i = 0, g_tries = 0;
static double g_t_state = 0, g_t_last_send = 0, g_t_invalid = 0, g_t_start = 0;
static int g_valid_frames = 0;
static double g_target_ang = 0;     // rehome target axis angle (rad)
static int g_rh_center = 0;         // rehome mode: drive to centre after turning
static double g_rh_stop_d = 15.0;   // centre-drive stops when this close to the centre (cm)
static double g_rh_tol = 0.35;      // rehome turn tolerance (rad)
static double g_rh_d0 = 0, g_rh_dmin = 1e9; static int g_rh_flipped = 0, g_rh_sign = 1;   // g_rh_sign persists: learned relation between vision heading sign and plant forward
static const char *g_status = "ok";

static unsigned g_rng = 12345u;
static unsigned rnd(void) { g_rng = g_rng * 1664525u + 1013904223u; return g_rng >> 8; }

static double wrap_pi(double a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
// axis error: heading is only trusted mod 180 deg (sign of a resting robot's heading is unreliable)
static double axis_err(double target, double cur) { double e = wrap_pi(target - cur); if (e > M_PI / 2) e -= M_PI; if (e < -M_PI / 2) e += M_PI; return e; }

static void add_ev_rest(const char *kind, int l, int r, int brake, double leg, double rest) {
    if (g_nev >= MAX_EVENTS) return;
    g_ev[g_nev].kind = kind; g_ev[g_nev].l = l; g_ev[g_nev].r = r; g_ev[g_nev].brake = brake; g_ev[g_nev].leg = leg; g_ev[g_nev].rest = rest; g_nev++;
}
static void add_ev(const char *kind, int l, int r, int brake, double leg) { add_ev_rest(kind, l, r, brake, leg, 0); }

// Events come in PAIRS (an event and its exact reverse right after it), shuffled as pairs, so the robot
// returns to where it started and does not random-walk into a wall: spin(+d) then spin(-d), drive(+u) then
// drive(-u), arc(l,r) then arc(-l,-r) (the time-reversed arc retraces the same path).
typedef struct { Ev a, b; int two; } Item;
void ident_init(void) { ident_init_ex(0, 0, 0.3, 0); }
void ident_init_ex(int do_push, int swing_power, double swing_s, int skip_main) {
    static Item items[MAX_EVENTS];
    g_do_push = do_push; g_swing_power = swing_power; g_swing_s = swing_s > 0.05 ? swing_s : 0.3;
    int n = 0;
    g_nev = 0; g_rng = 12345u;
    static const int spin_d[] = {15, 20, 25, 30, 40, 60, 100};
    static const int drive_u[] = {20, 30, 45, 60, 80, 100};
    static const int arc_u[] = {30, 50}, arc_d[] = {15, 25};
    for (int rep = 0; rep < 2; rep++) {
        for (unsigned k = 0; k < sizeof spin_d / sizeof *spin_d; k++) {
            int d = spin_d[k], br = (rep == 0), s = (k + rep) % 2 ? -1 : 1;
            items[n].a = (Ev){"spin", s * d, -s * d, br, 1.5}; items[n].b = (Ev){"spin", -s * d, s * d, br, 1.5}; items[n].two = 1; n++;
        }
        for (unsigned k = 0; k < sizeof drive_u / sizeof *drive_u; k++) {
            int u = drive_u[k], br = (rep == 0), s = (k + rep) % 2 ? -1 : 1;
            double leg = 40.0 / (0.5 * u); if (leg > 1.5) leg = 1.5; if (leg < 0.8) leg = 0.8;
            items[n].a = (Ev){"drive", s * u, s * u, br, leg}; items[n].b = (Ev){"drive", -s * u, -s * u, br, leg}; items[n].two = 1; n++;
        }
    }
    int idx = 0;
    for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) for (int sg = -1; sg <= 1; sg += 2) {
        int l = arc_u[a] + sg * arc_d[b], r = arc_u[a] - sg * arc_d[b], br = (idx++ % 2);
        items[n].a = (Ev){"arc", l, r, br, 1.0}; items[n].b = (Ev){"arc", -l, -r, br, 1.0}; items[n].two = 1; n++;
    }
    for (int i = n - 1; i > 0; i--) { int j = rnd() % (i + 1); Item t = items[i]; items[i] = items[j]; items[j] = t; }
    g_skip_main = skip_main;
    if (skip_main) n = 0;   // attended extras only (push / swinger), no unattended main events
    for (int i = 0; i < n; i++) { add_ev(items[i].a.kind, items[i].a.l, items[i].a.r, items[i].a.brake, items[i].a.leg);
                                  if (items[i].two) add_ev(items[i].b.kind, items[i].b.l, items[i].b.r, items[i].b.brake, items[i].b.leg); }
    // ---- optional extra phases, appended after the shuffled main events ----
    if (g_do_push == 1) {   // ball placed ~40 cm ahead of the funnel by the human before each trial; drive straight into it
        static const int pw[] = {30, 50, 70, 100};
        for (int rep = 0; rep < 3; rep++) for (unsigned k = 0; k < sizeof pw / sizeof *pw; k++) {
            double leg = 0.4 + (PUSH_BALL_CM + 8.0) / (0.5 * (pw[k] - 6.0));   // V4 speed estimate; contact detection below stops early/handles misestimates
            if (leg < 0.9) leg = 0.9; if (leg > 4.5) leg = 4.5;
            add_ev_rest("push", pw[k], pw[k], 1, leg, 3.0);
        }
    }
    if (g_do_push) {
        // reverse strikes (rear contact; the planner uses them): ball placed behind the robot, drive backwards into it. do_push==2 = reverse ONLY with more trials (re-test after the plate was moved)
        static const int rv[] = {-40, -70, -100};
        int nrv = (g_do_push == 2) ? 3 : 2, nrep = (g_do_push == 2) ? 4 : 3;
        for (int rep = 0; rep < nrep; rep++) for (int k = 0; k < nrv; k++) {
            double leg = 0.4 + (PUSH_BALL_CM + 8.0) / (0.5 * (fabs((double)rv[k]) - 6.0));
            if (leg < 0.9) leg = 0.9; if (leg > 4.5) leg = 4.5;
            add_ev_rest("push", rv[k], rv[k], 1, leg, 3.0);
        }
    }
    if (g_swing_power != 0) {   // swinger: first without a ball (range/time from the encoder), then with a ball placed at the strike spot
        static const double fr[] = {0.4, 0.6, 0.8, 1.0};
        // 2026-12-05 (real runs): the arm travels ~62-68 encoder degrees to a hard stop in under 0.3 s at ANY power from 16 up and does NOT come back by itself, so every later swing started at the stop
        // and did nothing. A "swingback" (opposite sign, slow, 0.8 s) before every swing brings it home; the arm angle is polled during each swing (swing_trace.csv).
        int back = g_swing_power > 0 ? -25 : 25;
        if (getenv("ROBO_IDENT_SWING_NOBALL"))   // the no-ball swings only measure arm travel/return (already known: ~85-98 encoder counts to the stop, home at -175); skipped unless asked for
            for (int rep = 0; rep < 3; rep++) for (unsigned k = 0; k < 4; k++) { int sp = (int)lround(g_swing_power * fr[k]); add_ev_rest("swingback", back, back, 1, 0.8, 0.4); add_ev_rest("swing0", sp, sp, 1, g_swing_s, 1.0); }
        for (int rep = 0; rep < 2; rep++) for (unsigned k = 0; k < 4; k++) { int sp = (int)lround(g_swing_power * fr[k]); add_ev_rest("swingback", back, back, 1, 0.8, 0.4); add_ev_rest("swing", sp, sp, 1, g_swing_s, 2.5); }
    }
    g_st = S_WAIT_VISION; g_i = 0; g_tries = 0; g_valid_frames = 0; g_t_invalid = 0; g_prompted = 0; g_ball_since = 0;
}
int ident_event_count(void) { return g_nev; }

// distance from p along unit direction (ux,uy) to the boundary of the box [lo,hi]
static double ray_room(Vec2 p, double ux, double uy, Vec2 lo, Vec2 hi) {
    double d = 1e9;
    if (ux > 1e-9) d = fmin(d, (hi.x - p.x) / ux); else if (ux < -1e-9) d = fmin(d, (lo.x - p.x) / ux);
    if (uy > 1e-9) d = fmin(d, (hi.y - p.y) / uy); else if (uy < -1e-9) d = fmin(d, (lo.y - p.y) / uy);
    return d;
}
static double room_axis(const World *w, double ang) {   // min(room forward, room backward) along an axis
    Vec2 lo = {w->field_min.x + MARGIN_CM, w->field_min.y + MARGIN_CM}, hi = {w->field_max.x - MARGIN_CM, w->field_max.y - MARGIN_CM};
    double ux = cos(ang), uy = sin(ang);
    return fmin(ray_room(w->self.pos, ux, uy, lo, hi), ray_room(w->self.pos, -ux, -uy, lo, hi));
}
static int outside_hard(const World *w) {
    Vec2 p = w->self.pos;
    return p.x < w->field_min.x + HARD_MARGIN_CM || p.x > w->field_max.x - HARD_MARGIN_CM ||
           p.y < w->field_min.y + HARD_MARGIN_CM || p.y > w->field_max.y - HARD_MARGIN_CM;
}
// travel estimate: ~0.4 cm per power unit per second of leg (real plant: ~0.5 cm/s per unit minus lag/dead-band); wall_abort is the safety net
static double needed_room(const Ev *e) {
    double u = fmax(fabs(e->l), fabs(e->r));
    if (strcmp(e->kind, "swing") == 0) return 55.0;   // the struck ball travels ~50 cm: keep it off the wall
    if (strcmp(e->kind, "push") == 0) return 0.5 * fmax(u - 6.0, 1.0) * fmax(e->leg - 0.4, 0.0) + 10.0;   // travel to the ball + margin
    return 0.4 * u * e->leg + 8.0;
}

static void emit(IdentOut *o, IdentAct a) { o->act = a; }

void ident_step(const World *w_in, IdentOut *o) {
    static Vec2 last_pos = {0, 0}, last_head = {1, 0};
    static double last_valid_t = -1e9;
    memset(o, 0, sizeof *o);
    o->event_id = g_i; o->act = ID_NONE;
    double now = w_in->now;
    // Bridge short vision dropouts with the last good pose (up to 0.5 s) so one missed frame does not abort a manoeuvre.
    World wc = *w_in; const World *w = &wc;
    if (w_in->self.valid) { last_pos = w_in->self.pos; last_head = w_in->self.heading; last_valid_t = now; }
    int valid = w_in->self.valid || (now - last_valid_t < 0.5);
    if (!w_in->self.valid && valid) { wc.self.pos = last_pos; wc.self.heading = last_head; }
    if (w_in->self.valid) { g_valid_frames++; g_t_invalid = 0; } else { g_valid_frames = 0; if (g_t_invalid == 0) g_t_invalid = now; }
    // global vision timeout: give up after 15 s without the robot (robot stopped)
    if (g_st != S_DONE && g_t_invalid > 0 && now - g_t_invalid > 15.0) { g_st = S_DONE; g_aborted = 1; o->act = ID_STOP; o->brake = 1; return; }
    const Ev *e = (g_i < g_nev) ? &g_ev[g_i] : NULL;
    if (e) { o->kind = e->kind; o->leg_s = e->leg; o->l = e->l; o->r = e->r; o->brake = e->brake; }   // default: describe the current event; rehome moves overwrite
    double ang = atan2(w->self.heading.y, w->self.heading.x);

    // 2026-12-05: the self-ID at program start drives the wheels (power 30). A swing-only run has no wheel event to cancel it (its first event is an arm move), so the robot kept driving until it left
    // the board. In a swing-only run the wheels are therefore stopped at the start and every 0.5 s while idle/waiting; nothing in this mode ever sends a wheel command.
    if (g_skip_main && (g_st == S_WAIT_VISION || g_st == S_PRE || g_st == S_WAITBALL || g_st == S_READ0 || g_st == S_END) && now - g_t_idle_stop >= 0.5) {
        static int alt = 0; g_t_idle_stop = now; alt ^= 1;
        if (alt) { o->act = ID_STOP; o->brake = 1; o->event_id = -1; }                          // all-stop (brake) ...
        else { o->act = ID_COMMAND; o->l = 0; o->r = 0; o->new_event = 0; o->event_id = -1; }   // ... and, alternately, an explicit zero-POWER wheel command (a different telegram: if one of the two does not take, the other does)
        return; }
    switch (g_st) {
    case S_DONE: emit(o, ID_FINISHED); return;
    case S_INIT: ident_init(); return;
    case S_WAIT_VISION:
        if (g_valid_frames >= 15 && valid) { g_st = S_PRE; g_tries = 0; g_t_state = now; }
        return;
    case S_PRE: {
        if (g_i >= g_nev) { g_st = S_DONE; o->act = ID_STOP; o->brake = 1; return; }
        if (!valid) return;
        if (strcmp(e->kind, "spin") == 0 || (is_swing(e) && !needs_ball(e)) || room_axis(w, ang) >= needed_room(e)) { g_st = S_READ0; g_t_state = now; g_room_prompted = 0; return; }
        if (strcmp(e->kind, "swing") == 0) { g_st = S_READ0; g_t_state = now; return; }   // a swing never moves the robot and the human places the ball: no room check, no re-home, NO movement at all
        if (0) {   // (old: a swing does not move the robot, so NEVER drive it around to make room (the old re-home drove the robot to the wall, 2026-12-05): ask the human to move it and wait
            if (!g_room_prompted) { g_room_prompted = 1; g_t_room = now; o->act = ID_PROMPT; o->msg = "NOT ENOUGH FREE BOARD IN FRONT OF THE ROBOT'S NOSE for the swing (needs ~60 cm of clear board ahead). MOVE THE ROBOT (nose along the long axis, away from the wall it faces) and let go; the run continues by itself."; return; }
            if (now - g_t_room > 120.0) { g_status = "skipped_room"; g_st = S_END; g_t_state = now; }
            return;
        }
        if (g_tries >= MAX_REHOME_TRIES) { g_status = "skipped_room"; g_st = S_END; g_t_state = now; return; }
        g_tries++;
        // choose the axis with the most room; if we are far from the centre, centre first, then align
        double best = -1, best_a = 0;
        for (int k = 0; k < 24; k++) { double a = k * M_PI / 12; double r = room_axis(w, a); if (r > best) { best = r; best_a = a; } }
        Vec2 c = {0.5 * (w->field_min.x + w->field_max.x), 0.5 * (w->field_min.y + w->field_max.y)};
        double dc = hypot(c.x - w->self.pos.x, c.y - w->self.pos.y);
        g_rh_center = (dc > 25.0) || g_tries >= 2;   // from the 2nd failed try on, always (re)centre more tightly
        g_rh_stop_d = g_tries >= 2 ? 6.0 : 15.0;
        if (g_rh_center) { g_target_ang = atan2(c.y - w->self.pos.y, c.x - w->self.pos.x); g_rh_tol = 20.0 * M_PI / 180; }
        else { g_target_ang = best_a; g_rh_tol = 8.0 * M_PI / 180; }
        DBG("[PRE t=%.1f ev=%d %s try=%d] pos=(%.0f,%.0f) head=%.0f best_room=%.0f@%.0f need=%.0f center=%d dc=%.0f\n", now, g_i, e->kind, g_tries, w->self.pos.x, w->self.pos.y, ang*57.3, best, best_a*57.3, needed_room(e), g_rh_center, dc);
        g_st = S_RH_TURN; g_t_state = now; g_t_last_send = -1e9;
        return;
    }
    case S_RH_TURN: {
        if (!valid) { o->act = ID_STOP; o->brake = 1; o->event_id = -1; return; }
        double err = axis_err(g_target_ang, ang);
        if (fabs(err) < g_rh_tol || now - g_t_state > 7.0) {
            o->act = ID_STOP; o->brake = 1; o->event_id = -1; g_st = S_RH_SETTLE; g_t_state = now; return;
        }
        int pw = fabs(err) > 25.0 * M_PI / 180 ? REHOME_SPIN_POWER : 25;   // slow down near the target (25 = continuous minimum)
        int p = err > 0 ? pw : -pw;   // err>0: heading angle must increase = (l-r)>0
        if (now - g_t_last_send >= resend_s()) { g_t_last_send = now; o->act = ID_COMMAND; o->l = p; o->r = -p; o->event_id = -1; }
        return;
    }
    case S_RH_SETTLE:
        if (now - g_t_state < 1.0) return;
        if (g_rh_center && valid) {
            Vec2 c = {0.5 * (w->field_min.x + w->field_max.x), 0.5 * (w->field_min.y + w->field_max.y)};
            g_rh_d0 = hypot(c.x - w->self.pos.x, c.y - w->self.pos.y); g_rh_dmin = g_rh_d0; g_rh_flipped = 0;
            g_st = S_RH_DRIVE; g_t_state = now; g_t_last_send = -1e9;
        } else g_st = S_PRE;
        return;
    case S_RH_DRIVE: {
        Vec2 c = {0.5 * (w->field_min.x + w->field_max.x), 0.5 * (w->field_min.y + w->field_max.y)};
        double d = valid ? hypot(c.x - w->self.pos.x, c.y - w->self.pos.y) : g_rh_d0;
        double dt = now - g_t_state;
        if (valid && d < g_rh_dmin) g_rh_dmin = d;
        // probe: ~0.7 s of slow driving; if the distance to the centre grew, the vision heading sign was the wrong way round
        if (valid && !g_rh_flipped && dt > 0.7 && d > g_rh_d0 + 1.5) { g_rh_sign = -g_rh_sign; g_rh_flipped = 1; g_t_last_send = -1e9; g_t_state = now; g_rh_d0 = d; g_rh_dmin = d; }
        int moving_away_outside = outside_hard(w) && g_rh_flipped && d > g_rh_dmin + 1.0;
        int past_closest = (g_rh_flipped || dt > 1.2) && d > g_rh_dmin + 6.0;   // drove past the closest approach to the centre
        if (!valid || d < g_rh_stop_d || dt > 7.0 || moving_away_outside || past_closest) {
            DBG("[RH_DRIVE end t=%.1f] pos=(%.0f,%.0f) d=%.0f d0=%.0f dt=%.1f valid=%d outside=%d sign=%d\n", now, w->self.pos.x, w->self.pos.y, d, g_rh_d0, dt, valid, outside_hard(w), g_rh_sign);
            o->act = ID_STOP; o->brake = 1; o->event_id = -1; g_st = S_PRE; g_t_state = now; g_rh_center = 0;
            // let it settle one more cycle via S_RH_SETTLE-like wait
            g_st = S_RH_SETTLE; g_t_state = now; return;
        }
        if (now - g_t_last_send >= resend_s()) { g_t_last_send = now; o->act = ID_COMMAND; o->l = o->r = g_rh_sign * (g_rh_flipped ? REHOME_DRIVE_POWER : 25); o->event_id = -1; }
        return;
    }
    case S_READ0:
        o->act = ID_READ_START; g_contact_t = 0; g_st = needs_ball(e) ? S_WAITBALL : S_CMD; g_t_state = now; g_prompted = 0; g_ball_since = 0; return;
    case S_WAITBALL: {
        int push = strcmp(e->kind, "push") == 0;
        if (!g_prompted) {
            g_prompted = 1; g_t_state = now; o->act = ID_PROMPT;
            o->msg = push ? (e->l < 0 ? "PLACE THE BALL 35 cm STRAIGHT BEHIND THE ROBOT (behind the REAR, on the centre line), then let go. It must be at rest."
                                      : "PLACE THE BALL 35 cm STRAIGHT AHEAD OF THE FUNNEL FRONT (on the centre line), then let go. It must be at rest.")
                          : "PLACE THE BALL RIGHT IN FRONT OF THE SWINGER FINGERS (touching them), take your hand away, then press ENTER in this terminal: it swings. The robot will not move. (ROBO_IDENT_SWING_TIMED=<s> swings s seconds after this message instead.)";
            return;
        }
        if (strcmp(e->kind, "swing") == 0) {   // ENTER mode (default for the ball swings): no vision condition, no movement. Place the ball touching the fingers, press ENTER in the terminal, it swings. ROBO_IDENT_SWING_TIMED=<s>: swing s seconds after the prompt instead.
            static double timed = -2; if (timed < -1) { const char *te = getenv("ROBO_IDENT_SWING_TIMED"); timed = te ? (atof(te) > 0 ? atof(te) : 8.0) : 0.0; }
            if (!g_prompted_enter) { g_prompted_enter = 1; g_enter = 0; }
            if ((timed > 0 && now - g_t_state >= timed) || (timed <= 0 && g_enter)) { g_enter = 0; g_prompted_enter = 0; g_st = S_CMD; g_t_state = now; }
            return; }
        if (now - g_t_state > 90.0) { g_status = "no_ball"; g_st = S_END; g_t_state = now; return; }
        int ok = 0;
        if (valid && w->ball.valid) {
            Vec2 d = vec2_sub(w->ball.pos, w->self.pos); double dist = vec2_len(d);
            double cosang = dist > 1e-6 ? vec2_dot(vec2_scale(d, 1.0 / dist), w->self.heading) : 0;
            if (push) ok = (dist >= 30 && dist <= 65 && fabs(cosang) >= 0.94);   // on the robot's long axis; front/rear is the HUMAN's placement (sign-free: the vision heading sign can be wrong at rest)
            else {   // swinger: the ball must sit right in front of the swinger fingers. 2026-12-05: the old test was "anywhere within 45 cm", so it swung at balls 30 cm away / off to the side.
                double fwd = vec2_dot(d, w->self.heading), lat = -d.x * w->self.heading.y + d.y * w->self.heading.x;   // blob frame (the jersey blob is 7.85 cm behind the axle: the comb face is ~19 cm ahead of it)
                ok = fabs(lat) <= 6.0 && fabs(fwd) >= 12.0 && fabs(fwd) <= 30.0;   // on the axis, either side (the vision heading sign is unreliable at rest; if it is behind the robot the swing simply misses)
                static double t_hint = 0; if (!ok && now - t_hint > 6.0) { t_hint = now; static char hint[200]; snprintf(hint, sizeof hint, "ball is %.0f cm %s and %.0f cm to the side of the red plate: put it touching the swinger fingers, ON the robot's axis (12-30 cm from the plate centre, within 6 cm of the axis). The robot will NOT move.", fabs(fwd), fwd >= 0 ? "ahead" : "behind", fabs(lat)); o->act = ID_PROMPT; o->msg = hint; }
            }
        }
        if (ok) {
            if (g_ball_since == 0 || vec2_dist(w->ball.pos, g_ball_ref) > 1.5) { g_ball_since = now; g_ball_ref = w->ball.pos; }
            else if (now - g_ball_since >= 1.0) { g_st = S_CMD; g_t_state = now; }
        } else g_ball_since = 0;
        return;
    }
    case S_CMD:
        if (is_swing(e)) { o->act = ID_SWING; o->new_event = 1; o->l = e->l; o->r = e->r; o->brake = e->brake; g_t_start = now; g_status = "ok"; g_st = S_RUN; return; }
        o->act = ID_COMMAND; o->new_event = 1; o->l = e->l; o->r = e->r; o->brake = e->brake;
        g_t_last_send = now; g_t_start = now; g_contact_t = 0; g_status = "ok"; g_st = S_RUN; return;
    case S_RUN: {
        int stop = 0;
        if (now - g_t_start >= e->leg) stop = 1;
        if (strcmp(e->kind, "push") == 0 && w->ball.valid) {   // stop 0.3 s after the ball has clearly moved (contact)
            if (g_contact_t == 0 && vec2_dist(w->ball.pos, g_ball_ref) > 8.0) g_contact_t = now;
            if (g_contact_t > 0 && now - g_contact_t > 0.3) stop = 1;
        }
        if (is_swing(e)) {   // the robot does not move for a swing: only the timer matters
            if (stop) { o->act = ID_SWING_STOP; g_st = S_REST; g_t_state = now; return; }
            // (a mid-swing encoder poll was tried 2026-12-05: every swing then lasted 1.1 s instead of 0.3 s and left one trace row per event - removed; ROBO_SWING_POLL=1 re-enables it for debugging)
            { static int poll = -1; if (poll < 0) poll = getenv("ROBO_SWING_POLL") != NULL; static double t_poll = 0; if (poll && now - t_poll >= 0.04) { t_poll = now; o->act = ID_SWING_POLL; o->event_id = g_i; o->kind = e->kind; } }
            return;
        }
        if (strcmp(e->kind, "spin") != 0 && valid && outside_hard(w)) { g_status = "wall_abort"; stop = 1; }
        if (!valid) { g_status = "vision_loss"; stop = 1; }
        if (stop) { o->act = ID_STOP; o->brake = e->brake; g_st = S_REST; g_t_state = now; g_t_stop_rep = now; return; }
        if (now - g_t_last_send >= event_resend_s(now - g_t_start)) { g_t_last_send = now; o->act = ID_RESEND; o->l = e->l; o->r = e->r; }
        return;
    }
    case S_REST:
        if (now - g_t_state >= (e && e->rest > 0 ? e->rest : REST_S)) { o->act = ID_READ_END; g_st = S_END; g_t_state = now; return; }
        // 2026-12-05 (Run S rerun with gyro + 45 ms telegrams): the brick stopped answering for ~2.7 s right when the event ended, the STOP never reached the robot and it drove into the wall. Repeat the stop
        // every 0.3 s while resting (idempotent; event_id -1 so the recorded stop time stays the first one). Not for swings (their stop is the aux motor).
        if (e && !is_swing(e) && now - g_t_stop_rep >= 0.3) { g_t_stop_rep = now; o->act = ID_STOP; o->brake = e->brake; o->event_id = -1; }
        return;
    case S_END:
        o->act = ID_RECORD_END; o->status = g_status; g_i++; g_tries = 0; g_st = S_PRE; g_status = "ok"; return;
    case S_READ1: return;
    }
}

int ident_aborted(void) { return g_aborted; }
int ident_events_done(void) { return g_i; }
