#include "ident.h"
#include "config.h"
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
#define MAX_REHOME_TRIES 4
#define PUSH_BALL_CM 35.0    // ball placed this far ahead of the funnel front

static double resend_s(void) { return RESEND_S_DEFAULT; }

// How often to re-send the command during an event.
// ROBO_SENSE: dense (70 ms) combined telegrams ONLY for the first 0.6 s of an
// event (the latency split needs the encoder around the onset); streaming them
// for the whole event stalled the brick for ~2.7 s around the stop, the STOP
// was lost and the robot drove into the wall (Run S reruns 150321, 151011,
// 2026-12-05). With ROBO_SENSE the combined drive+encoder telegram must go out
// every ~45 ms or the latency split has no samples (Run S 2026-12-05: 1 sample
// per 0.5 s).
static double event_resend_s(double event_age) {
    static int sense = -1;
    if (sense < 0) sense = getenv("ROBO_SENSE") != NULL;
    return (sense && event_age < 0.6) ? 0.07 : RESEND_S_DEFAULT;
}

// One measurement event: wheel powers held for `leg` seconds, then a rest.
typedef struct {
    const char *kind;
    int l, r, brake;
    double leg;
    double rest;   // <= 0 -> REST_S
} Event;

// Sequencer states
typedef enum {
    S_INIT,
    S_WAIT_VISION,   // wait for a stable sighting of the robot
    S_PRE,           // check there is room for the next event; re-home if not
    S_RH_TURN,       // re-home: turn to the target axis
    S_RH_SETTLE,     // re-home: wait for the robot to settle
    S_RH_DRIVE,      // re-home: drive toward the board centre
    S_READ0,         // read the encoders before the event
    S_WAITBALL,      // wait for the human to place the ball
    S_CMD,           // issue the event's command
    S_RUN,           // event running
    S_STOP,
    S_REST,          // rest after the event
    S_READ1,
    S_END,           // record the event and move on
    S_DONE
} IdentState;

static int g_aborted = 0;   // 1 = the sequence gave up (robot not seen for 15 s) before finishing all events
static Event g_events[MAX_EVENTS];
static int g_event_count = 0;

static IdentState g_state = S_INIT;
static double g_t_stop_repeat = 0, g_t_room_prompt = 0;
static int g_room_prompted = 0, g_enter_pressed = 0, g_prompted_enter = 0;

void ident_notify_enter(void) { g_enter_pressed = 1; }

static int g_skip_main = 0;
static double g_t_idle_stop = 0;
static int g_do_push = 0, g_swing_power = 0;
static double g_swing_s = 0.3;
static int g_prompted = 0;
static double g_ball_still_since = 0, g_contact_t = 0;
static Vec2 g_ball_ref = {0, 0};

static int is_swing(const Event *e) { return e && strncmp(e->kind, "swing", 5) == 0; }

static int needs_ball(const Event *e) {
    return e && (strcmp(e->kind, "push") == 0 || strcmp(e->kind, "swing") == 0);
}

static int g_event_index = 0, g_rehome_tries = 0;
static double g_t_state = 0, g_t_last_send = 0, g_t_invalid = 0, g_t_event_start = 0;
static int g_valid_frames = 0;

// Re-home state
static double g_target_angle = 0;          // target axis angle (rad)
static int g_rehome_to_centre = 0;         // drive to the centre after turning
static double g_rehome_stop_dist = 15.0;   // centre-drive stops when this close to the centre (cm)
static double g_rehome_turn_tol = 0.35;    // turn tolerance (rad)
static double g_rehome_dist0 = 0, g_rehome_dist_min = 1e9;
static int g_rehome_flipped = 0;
static int g_rehome_sign = 1;              // persists: learned relation between vision heading sign and plant forward

static const char *g_status = "ok";

// Fixed-seed LCG so the shuffled event order is the same on every run
static unsigned g_rng = 12345u;
static unsigned next_random(void) {
    g_rng = g_rng * 1664525u + 1013904223u;
    return g_rng >> 8;
}

static double wrap_pi(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

// Axis error: heading is only trusted mod 180 deg (the sign of a resting robot's heading is unreliable)
static double axis_err(double target, double current) {
    double err = wrap_pi(target - current);
    if (err > M_PI / 2) err -= M_PI;
    if (err < -M_PI / 2) err += M_PI;
    return err;
}

static void add_event_with_rest(const char *kind, int l, int r, int brake, double leg, double rest) {
    if (g_event_count >= MAX_EVENTS) return;
    g_events[g_event_count].kind = kind;
    g_events[g_event_count].l = l;
    g_events[g_event_count].r = r;
    g_events[g_event_count].brake = brake;
    g_events[g_event_count].leg = leg;
    g_events[g_event_count].rest = rest;
    g_event_count++;
}

static void add_event(const char *kind, int l, int r, int brake, double leg) {
    add_event_with_rest(kind, l, r, brake, leg, 0);
}

// Events come in PAIRS (an event and its exact reverse right after it),
// shuffled as pairs, so the robot returns to where it started and does not
// random-walk into a wall: spin(+d) then spin(-d), drive(+u) then drive(-u),
// arc(l,r) then arc(-l,-r) (the time-reversed arc retraces the same path).
typedef struct {
    Event first, second;
    int has_second;
} EventPair;

void ident_init(void) { ident_init_ex(0, 0, 0.3, 0); }

void ident_init_ex(int do_push, int swing_power, double swing_s, int skip_main) {
    static EventPair pairs[MAX_EVENTS];
    g_do_push = do_push;
    g_swing_power = swing_power;
    g_swing_s = swing_s > 0.05 ? swing_s : 0.3;
    int pair_count = 0;
    g_event_count = 0;
    g_rng = 12345u;

    static const int spin_diffs[] = {15, 20, 25, 30, 40, 60, 100};
    static const int drive_powers[] = {20, 30, 45, 60, 80, 100};
    static const int arc_translate[] = {30, 50}, arc_diff[] = {15, 25};

    // Spins and straight drives, twice (first with brake, then coasting), alternating direction
    for (int rep = 0; rep < 2; rep++) {
        for (unsigned k = 0; k < sizeof spin_diffs / sizeof *spin_diffs; k++) {
            int diff = spin_diffs[k], brake = (rep == 0), sign = (k + rep) % 2 ? -1 : 1;
            pairs[pair_count].first = (Event){"spin", sign * diff, -sign * diff, brake, 1.5};
            pairs[pair_count].second = (Event){"spin", -sign * diff, sign * diff, brake, 1.5};
            pairs[pair_count].has_second = 1;
            pair_count++;
        }
        for (unsigned k = 0; k < sizeof drive_powers / sizeof *drive_powers; k++) {
            int power = drive_powers[k], brake = (rep == 0), sign = (k + rep) % 2 ? -1 : 1;
            double leg = 40.0 / (0.5 * power);   // ~40 cm of travel
            if (leg > 1.5) leg = 1.5;
            if (leg < 0.8) leg = 0.8;
            leg = fmax(leg / drive_gear(), 0.5);   // faster gearing: same distance, less time
            pairs[pair_count].first = (Event){"drive", sign * power, sign * power, brake, leg};
            pairs[pair_count].second = (Event){"drive", -sign * power, -sign * power, brake, leg};
            pairs[pair_count].has_second = 1;
            pair_count++;
        }
    }

    // Arcs: every translate x differential x turn direction
    int arc_index = 0;
    for (int a = 0; a < 2; a++) {
        for (int b = 0; b < 2; b++) {
            for (int sign = -1; sign <= 1; sign += 2) {
                int l = arc_translate[a] + sign * arc_diff[b];
                int r = arc_translate[a] - sign * arc_diff[b];
                int brake = (arc_index++ % 2);
                pairs[pair_count].first = (Event){"arc", l, r, brake, fmax(1.0 / drive_gear(), 0.55)};
                pairs[pair_count].second = (Event){"arc", -l, -r, brake, fmax(1.0 / drive_gear(), 0.55)};
                pairs[pair_count].has_second = 1;
                pair_count++;
            }
        }
    }

    // Fisher-Yates shuffle of the pairs
    for (int i = pair_count - 1; i > 0; i--) {
        int j = next_random() % (i + 1);
        EventPair tmp = pairs[i];
        pairs[i] = pairs[j];
        pairs[j] = tmp;
    }

    g_skip_main = skip_main;
    if (skip_main) pair_count = 0;   // attended extras only (push / swinger), no unattended main events
    for (int i = 0; i < pair_count; i++) {
        add_event(pairs[i].first.kind, pairs[i].first.l, pairs[i].first.r, pairs[i].first.brake, pairs[i].first.leg);
        if (pairs[i].has_second)
            add_event(pairs[i].second.kind, pairs[i].second.l, pairs[i].second.r, pairs[i].second.brake, pairs[i].second.leg);
    }

    // ---- optional extra phases, appended after the shuffled main events ----

    if (g_do_push == 1) {
        // Ball placed ~40 cm ahead of the funnel by the human before each trial; drive straight into it
        static const int push_powers[] = {30, 50, 70, 100};
        for (int rep = 0; rep < 3; rep++) {
            for (unsigned k = 0; k < sizeof push_powers / sizeof *push_powers; k++) {
                // V4 speed estimate; contact detection below stops early / handles misestimates
                double leg = 0.4 + (PUSH_BALL_CM + 8.0) / (0.5 * drive_gear() * (push_powers[k] - 6.0));
                if (leg < 0.7) leg = 0.7;
                if (leg > 4.5) leg = 4.5;
                add_event_with_rest("push", push_powers[k], push_powers[k], 1, leg, 3.0);
            }
        }
    }

    if (g_do_push) {
        // Reverse strikes (rear contact; the planner uses them): ball placed behind the robot, drive backwards into it.
        // do_push == 2 = reverse ONLY with more trials (re-test after the plate was moved)
        static const int reverse_powers[] = {-40, -70, -100};
        int power_count = (g_do_push == 2) ? 3 : 2, rep_count = (g_do_push == 2) ? 4 : 3;
        for (int rep = 0; rep < rep_count; rep++) {
            for (int k = 0; k < power_count; k++) {
                double leg = 0.4 + (PUSH_BALL_CM + 8.0) / (0.5 * drive_gear() * (fabs((double)reverse_powers[k]) - 6.0));
                if (leg < 0.7) leg = 0.7;
                if (leg > 4.5) leg = 4.5;
                add_event_with_rest("push", reverse_powers[k], reverse_powers[k], 1, leg, 3.0);
            }
        }
    }

    if (g_swing_power != 0) {
        // Swinger: first without a ball (range/time from the encoder), then with a ball placed at the strike spot
        static const double power_fractions[] = {0.4, 0.6, 0.8, 1.0};
        // 2026-12-05 (real runs): the arm travels ~62-68 encoder degrees to a hard stop in under 0.3 s at
        // ANY power from 16 up and does NOT come back by itself, so every later swing started at the stop
        // and did nothing. A "swingback" (opposite sign, slow, 0.8 s) before every swing brings it home;
        // the arm angle is polled during each swing (swing_trace.csv).
        int back_power = g_swing_power > 0 ? -25 : 25;

        // The no-ball swings only measure arm travel/return (already known: ~85-98 encoder counts to the
        // stop, home at -175); skipped unless asked for
        if (getenv("ROBO_IDENT_SWING_NOBALL")) {
            for (int rep = 0; rep < 3; rep++) {
                for (unsigned k = 0; k < 4; k++) {
                    int power = (int)lround(g_swing_power * power_fractions[k]);
                    add_event_with_rest("swingback", back_power, back_power, 1, 0.8, 0.4);
                    add_event_with_rest("swing0", power, power, 1, g_swing_s, 1.0);
                }
            }
        }
        for (int rep = 0; rep < 2; rep++) {
            for (unsigned k = 0; k < 4; k++) {
                int power = (int)lround(g_swing_power * power_fractions[k]);
                add_event_with_rest("swingback", back_power, back_power, 1, 0.8, 0.4);
                add_event_with_rest("swing", power, power, 1, g_swing_s, 2.5);
            }
        }
    }

    g_state = S_WAIT_VISION;
    g_event_index = 0;
    g_rehome_tries = 0;
    g_valid_frames = 0;
    g_t_invalid = 0;
    g_prompted = 0;
    g_ball_still_since = 0;
}

int ident_event_count(void) { return g_event_count; }

// Distance from p along unit direction (ux, uy) to the boundary of the box [lo, hi]
static double ray_room(Vec2 p, double ux, double uy, Vec2 lo, Vec2 hi) {
    double room = 1e9;
    if (ux > 1e-9) room = fmin(room, (hi.x - p.x) / ux);
    else if (ux < -1e-9) room = fmin(room, (lo.x - p.x) / ux);
    if (uy > 1e-9) room = fmin(room, (hi.y - p.y) / uy);
    else if (uy < -1e-9) room = fmin(room, (lo.y - p.y) / uy);
    return room;
}

// min(room forward, room backward) along an axis
static double room_along_axis(const World *w, double angle) {
    Vec2 lo = {w->field_min.x + MARGIN_CM, w->field_min.y + MARGIN_CM};
    Vec2 hi = {w->field_max.x - MARGIN_CM, w->field_max.y - MARGIN_CM};
    double ux = cos(angle), uy = sin(angle);
    return fmin(ray_room(w->self.pos, ux, uy, lo, hi), ray_room(w->self.pos, -ux, -uy, lo, hi));
}

static int outside_hard_box(const World *w) {
    Vec2 p = w->self.pos;
    return p.x < w->field_min.x + HARD_MARGIN_CM || p.x > w->field_max.x - HARD_MARGIN_CM ||
           p.y < w->field_min.y + HARD_MARGIN_CM || p.y > w->field_max.y - HARD_MARGIN_CM;
}

// Travel estimate: ~0.4 cm per power unit per second of leg (real plant: ~0.5 cm/s per unit minus
// lag/dead-band); wall_abort is the safety net
static double needed_room(const Event *e) {
    double power = fmax(fabs(e->l), fabs(e->r));
    if (strcmp(e->kind, "swing") == 0) return 55.0;   // the struck ball travels ~50 cm: keep it off the wall
    if (strcmp(e->kind, "push") == 0)                 // travel to the ball + margin
        return 0.5 * drive_gear() * fmax(power - 6.0, 1.0) * fmax(e->leg - 0.4, 0.0) + 10.0;
    return 0.4 * drive_gear() * power * e->leg + 8.0;
}

static void emit(IdentOut *o, IdentAct act) { o->act = act; }

void ident_step(const World *w_in, IdentOut *o) {
    static Vec2 last_pos = {0, 0}, last_heading = {1, 0};
    static double last_valid_t = -1e9;
    memset(o, 0, sizeof *o);
    o->event_id = g_event_index;
    o->act = ID_NONE;
    double now = w_in->now;

    // Bridge short vision dropouts with the last good pose (up to 0.5 s) so one missed frame does not abort a manoeuvre.
    World world_copy = *w_in;
    const World *w = &world_copy;
    if (w_in->self.valid) {
        last_pos = w_in->self.pos;
        last_heading = w_in->self.heading;
        last_valid_t = now;
    }
    int valid = w_in->self.valid || (now - last_valid_t < 0.5);
    if (!w_in->self.valid && valid) {
        world_copy.self.pos = last_pos;
        world_copy.self.heading = last_heading;
    }
    if (w_in->self.valid) {
        g_valid_frames++;
        g_t_invalid = 0;
    } else {
        g_valid_frames = 0;
        if (g_t_invalid == 0) g_t_invalid = now;
    }

    // Global vision timeout: give up after 15 s without the robot (robot stopped)
    if (g_state != S_DONE && g_t_invalid > 0 && now - g_t_invalid > 15.0) {
        g_state = S_DONE;
        g_aborted = 1;
        o->act = ID_STOP;
        o->brake = 1;
        return;
    }

    const Event *e = (g_event_index < g_event_count) ? &g_events[g_event_index] : NULL;
    if (e) {
        // Default: describe the current event; re-home moves overwrite
        o->kind = e->kind;
        o->leg_s = e->leg;
        o->l = e->l;
        o->r = e->r;
        o->brake = e->brake;
    }
    double heading_angle = atan2(w->self.heading.y, w->self.heading.x);

    // 2026-12-05: the self-ID at program start drives the wheels (power 30). A swing-only run has no
    // wheel event to cancel it (its first event is an arm move), so the robot kept driving until it
    // left the board. In a swing-only run the wheels are therefore stopped at the start and every
    // 0.5 s while idle/waiting; nothing in this mode ever sends a wheel command.
    if (g_skip_main
        && (g_state == S_WAIT_VISION || g_state == S_PRE || g_state == S_WAITBALL || g_state == S_READ0 || g_state == S_END)
        && now - g_t_idle_stop >= 0.5) {
        static int alternate = 0;
        g_t_idle_stop = now;
        alternate ^= 1;
        if (alternate) {
            // All-stop (brake) ...
            o->act = ID_STOP;
            o->brake = 1;
            o->event_id = -1;
        } else {
            // ... and, alternately, an explicit zero-POWER wheel command (a different telegram:
            // if one of the two does not take, the other does)
            o->act = ID_COMMAND;
            o->l = 0;
            o->r = 0;
            o->new_event = 0;
            o->event_id = -1;
        }
        return;
    }

    switch (g_state) {
    case S_DONE:
        emit(o, ID_FINISHED);
        return;

    case S_INIT:
        ident_init();
        return;

    case S_WAIT_VISION:
        if (g_valid_frames >= 15 && valid) {
            g_state = S_PRE;
            g_rehome_tries = 0;
            g_t_state = now;
        }
        return;

    case S_PRE: {
        if (g_event_index >= g_event_count) {
            g_state = S_DONE;
            o->act = ID_STOP;
            o->brake = 1;
            return;
        }
        if (!valid) return;
        if (strcmp(e->kind, "spin") == 0 || (is_swing(e) && !needs_ball(e)) || room_along_axis(w, heading_angle) >= needed_room(e)) {
            g_state = S_READ0;
            g_t_state = now;
            g_room_prompted = 0;
            return;
        }
        if (strcmp(e->kind, "swing") == 0) {
            // A swing never moves the robot and the human places the ball: no room check, no re-home, NO movement at all
            g_state = S_READ0;
            g_t_state = now;
            return;
        }
        if (0) {
            // (Old: a swing does not move the robot, so NEVER drive it around to make room (the old re-home drove
            // the robot to the wall, 2026-12-05): ask the human to move it and wait)
            if (!g_room_prompted) {
                g_room_prompted = 1;
                g_t_room_prompt = now;
                o->act = ID_PROMPT;
                o->msg = "NOT ENOUGH FREE BOARD IN FRONT OF THE ROBOT'S NOSE for the swing (needs ~60 cm of clear board ahead). MOVE THE ROBOT (nose along the long axis, away from the wall it faces) and let go; the run continues by itself.";
                return;
            }
            if (now - g_t_room_prompt > 120.0) {
                g_status = "skipped_room";
                g_state = S_END;
                g_t_state = now;
            }
            return;
        }
        if (g_rehome_tries >= MAX_REHOME_TRIES) {
            g_status = "skipped_room";
            g_state = S_END;
            g_t_state = now;
            return;
        }
        g_rehome_tries++;

        // Choose the axis with the most room; if we are far from the centre, centre first, then align
        double best_room = -1, best_angle = 0;
        for (int k = 0; k < 24; k++) {
            double angle = k * M_PI / 12;
            double room = room_along_axis(w, angle);
            if (room > best_room) {
                best_room = room;
                best_angle = angle;
            }
        }
        Vec2 centre = {0.5 * (w->field_min.x + w->field_max.x), 0.5 * (w->field_min.y + w->field_max.y)};
        double dist_to_centre = hypot(centre.x - w->self.pos.x, centre.y - w->self.pos.y);
        g_rehome_to_centre = (dist_to_centre > 25.0) || g_rehome_tries >= 2;   // from the 2nd failed try on, always (re)centre more tightly
        g_rehome_stop_dist = g_rehome_tries >= 2 ? 6.0 : 15.0;
        if (g_rehome_to_centre) {
            g_target_angle = atan2(centre.y - w->self.pos.y, centre.x - w->self.pos.x);
            g_rehome_turn_tol = 20.0 * M_PI / 180;
        } else {
            g_target_angle = best_angle;
            g_rehome_turn_tol = 8.0 * M_PI / 180;
        }
        DBG("[PRE t=%.1f ev=%d %s try=%d] pos=(%.0f,%.0f) head=%.0f best_room=%.0f@%.0f need=%.0f center=%d dc=%.0f\n",
            now, g_event_index, e->kind, g_rehome_tries, w->self.pos.x, w->self.pos.y, heading_angle*57.3,
            best_room, best_angle*57.3, needed_room(e), g_rehome_to_centre, dist_to_centre);
        g_state = S_RH_TURN;
        g_t_state = now;
        g_t_last_send = -1e9;
        return;
    }

    case S_RH_TURN: {
        if (!valid) {
            o->act = ID_STOP;
            o->brake = 1;
            o->event_id = -1;
            return;
        }
        double err = axis_err(g_target_angle, heading_angle);
        if (fabs(err) < g_rehome_turn_tol || now - g_t_state > 7.0) {
            o->act = ID_STOP;
            o->brake = 1;
            o->event_id = -1;
            g_state = S_RH_SETTLE;
            g_t_state = now;
            return;
        }
        // Slow down near the target (25 = continuous minimum)
        int power_abs = fabs(err) > 25.0 * M_PI / 180 ? REHOME_SPIN_POWER : 25;
        int power = err > 0 ? power_abs : -power_abs;   // err > 0: heading angle must increase = (l - r) > 0
        if (now - g_t_last_send >= resend_s()) {
            g_t_last_send = now;
            o->act = ID_COMMAND;
            o->l = power;
            o->r = -power;
            o->event_id = -1;
        }
        return;
    }

    case S_RH_SETTLE:
        if (now - g_t_state < 1.0) return;
        if (g_rehome_to_centre && valid) {
            Vec2 centre = {0.5 * (w->field_min.x + w->field_max.x), 0.5 * (w->field_min.y + w->field_max.y)};
            g_rehome_dist0 = hypot(centre.x - w->self.pos.x, centre.y - w->self.pos.y);
            g_rehome_dist_min = g_rehome_dist0;
            g_rehome_flipped = 0;
            g_state = S_RH_DRIVE;
            g_t_state = now;
            g_t_last_send = -1e9;
        } else {
            g_state = S_PRE;
        }
        return;

    case S_RH_DRIVE: {
        Vec2 centre = {0.5 * (w->field_min.x + w->field_max.x), 0.5 * (w->field_min.y + w->field_max.y)};
        double dist = valid ? hypot(centre.x - w->self.pos.x, centre.y - w->self.pos.y) : g_rehome_dist0;
        double elapsed = now - g_t_state;
        if (valid && dist < g_rehome_dist_min) g_rehome_dist_min = dist;

        // Probe: ~0.7 s of slow driving; if the distance to the centre grew, the vision heading sign was the wrong way round
        if (valid && !g_rehome_flipped && elapsed > 0.7 && dist > g_rehome_dist0 + 1.5) {
            g_rehome_sign = -g_rehome_sign;
            g_rehome_flipped = 1;
            g_t_last_send = -1e9;
            g_t_state = now;
            g_rehome_dist0 = dist;
            g_rehome_dist_min = dist;
        }
        int moving_away_outside = outside_hard_box(w) && g_rehome_flipped && dist > g_rehome_dist_min + 1.0;
        // Drove past the closest approach to the centre
        int past_closest = (g_rehome_flipped || elapsed > 1.2) && dist > g_rehome_dist_min + 6.0;

        if (!valid || dist < g_rehome_stop_dist || elapsed > 7.0 || moving_away_outside || past_closest) {
            DBG("[RH_DRIVE end t=%.1f] pos=(%.0f,%.0f) d=%.0f d0=%.0f dt=%.1f valid=%d outside=%d sign=%d\n",
                now, w->self.pos.x, w->self.pos.y, dist, g_rehome_dist0, elapsed, valid, outside_hard_box(w), g_rehome_sign);
            o->act = ID_STOP;
            o->brake = 1;
            o->event_id = -1;
            g_state = S_PRE;
            g_t_state = now;
            g_rehome_to_centre = 0;
            // Let it settle one more cycle via S_RH_SETTLE-like wait
            g_state = S_RH_SETTLE;
            g_t_state = now;
            return;
        }
        if (now - g_t_last_send >= resend_s()) {
            g_t_last_send = now;
            o->act = ID_COMMAND;
            o->l = o->r = g_rehome_sign * (g_rehome_flipped ? REHOME_DRIVE_POWER : 25);
            o->event_id = -1;
        }
        return;
    }

    case S_READ0:
        o->act = ID_READ_START;
        g_contact_t = 0;
        g_state = needs_ball(e) ? S_WAITBALL : S_CMD;
        g_t_state = now;
        g_prompted = 0;
        g_ball_still_since = 0;
        return;

    case S_WAITBALL: {
        int push = strcmp(e->kind, "push") == 0;
        if (!g_prompted) {
            g_prompted = 1;
            g_t_state = now;
            o->act = ID_PROMPT;
            o->msg = push ? (e->l < 0 ? "PLACE THE BALL 35 cm STRAIGHT BEHIND THE ROBOT (behind the REAR, on the centre line), then let go. It must be at rest."
                                      : "PLACE THE BALL 35 cm STRAIGHT AHEAD OF THE FUNNEL FRONT (on the centre line), then let go. It must be at rest.")
                          : "PLACE THE BALL RIGHT IN FRONT OF THE SWINGER FINGERS (touching them), take your hand away, then press ENTER in this terminal: it swings. The robot will not move. (ROBO_IDENT_SWING_TIMED=<s> swings s seconds after this message instead.)";
            return;
        }

        if (strcmp(e->kind, "swing") == 0) {
            // ENTER mode (default for the ball swings): no vision condition, no movement. Place the ball touching
            // the fingers, press ENTER in the terminal, it swings.
            // ROBO_IDENT_SWING_TIMED=<s>: swing s seconds after the prompt instead.
            static double timed_delay = -2;
            if (timed_delay < -1) {
                const char *timed_env = getenv("ROBO_IDENT_SWING_TIMED");
                timed_delay = timed_env ? (atof(timed_env) > 0 ? atof(timed_env) : 8.0) : 0.0;
            }
            if (!g_prompted_enter) {
                g_prompted_enter = 1;
                g_enter_pressed = 0;
            }
            if ((timed_delay > 0 && now - g_t_state >= timed_delay) || (timed_delay <= 0 && g_enter_pressed)) {
                g_enter_pressed = 0;
                g_prompted_enter = 0;
                g_state = S_CMD;
                g_t_state = now;
            }
            return;
        }

        if (now - g_t_state > 90.0) {
            g_status = "no_ball";
            g_state = S_END;
            g_t_state = now;
            return;
        }

        int ball_ok = 0;
        if (valid && w->ball.valid) {
            Vec2 to_ball = vec2_sub(w->ball.pos, w->self.pos);
            double dist = vec2_len(to_ball);
            double cos_angle = dist > 1e-6 ? vec2_dot(vec2_scale(to_ball, 1.0 / dist), w->self.heading) : 0;
            if (push) {
                // On the robot's long axis; front/rear is the HUMAN's placement (sign-free: the vision heading sign can be wrong at rest)
                ball_ok = (dist >= 30 && dist <= 65 && fabs(cos_angle) >= 0.94);
            } else {
                // Swinger: the ball must sit right in front of the swinger fingers.
                // 2026-12-05: the old test was "anywhere within 45 cm", so it swung at balls 30 cm away / off to the side.
                // Blob frame (the jersey blob is 7.85 cm behind the axle: the comb face is ~19 cm ahead of it)
                double forward = vec2_dot(to_ball, w->self.heading);
                double lateral = -to_ball.x * w->self.heading.y + to_ball.y * w->self.heading.x;
                // On the axis, either side (the vision heading sign is unreliable at rest; if it is behind the robot the swing simply misses)
                ball_ok = fabs(lateral) <= 6.0 && fabs(forward) >= 12.0 && fabs(forward) <= 30.0;

                static double t_last_hint = 0;
                if (!ball_ok && now - t_last_hint > 6.0) {
                    t_last_hint = now;
                    static char hint[200];
                    snprintf(hint, sizeof hint, "ball is %.0f cm %s and %.0f cm to the side of the red plate: put it touching the swinger fingers, ON the robot's axis (12-30 cm from the plate centre, within 6 cm of the axis). The robot will NOT move.",
                             fabs(forward), forward >= 0 ? "ahead" : "behind", fabs(lateral));
                    o->act = ID_PROMPT;
                    o->msg = hint;
                }
            }
        }

        // The ball must stay put for 1 s before the event starts
        if (ball_ok) {
            if (g_ball_still_since == 0 || vec2_dist(w->ball.pos, g_ball_ref) > 1.5) {
                g_ball_still_since = now;
                g_ball_ref = w->ball.pos;
            } else if (now - g_ball_still_since >= 1.0) {
                g_state = S_CMD;
                g_t_state = now;
            }
        } else {
            g_ball_still_since = 0;
        }
        return;
    }

    case S_CMD:
        if (is_swing(e)) {
            o->act = ID_SWING;
            o->new_event = 1;
            o->l = e->l;
            o->r = e->r;
            o->brake = e->brake;
            g_t_event_start = now;
            g_status = "ok";
            g_state = S_RUN;
            return;
        }
        o->act = ID_COMMAND;
        o->new_event = 1;
        o->l = e->l;
        o->r = e->r;
        o->brake = e->brake;
        g_t_last_send = now;
        g_t_event_start = now;
        g_contact_t = 0;
        g_status = "ok";
        g_state = S_RUN;
        return;

    case S_RUN: {
        int stop = 0;
        if (now - g_t_event_start >= e->leg) stop = 1;
        if (strcmp(e->kind, "push") == 0 && w->ball.valid) {
            // Stop 0.3 s after the ball has clearly moved (contact)
            if (g_contact_t == 0 && vec2_dist(w->ball.pos, g_ball_ref) > 8.0) g_contact_t = now;
            if (g_contact_t > 0 && now - g_contact_t > 0.3) stop = 1;
        }
        if (is_swing(e)) {
            // The robot does not move for a swing: only the timer matters
            if (stop) {
                o->act = ID_SWING_STOP;
                g_state = S_REST;
                g_t_state = now;
                return;
            }
            // (A mid-swing encoder poll was tried 2026-12-05: every swing then lasted 1.1 s instead of 0.3 s and
            // left one trace row per event - removed; ROBO_SWING_POLL=1 re-enables it for debugging)
            {
                static int poll = -1;
                if (poll < 0) poll = getenv("ROBO_SWING_POLL") != NULL;
                static double t_last_poll = 0;
                if (poll && now - t_last_poll >= 0.04) {
                    t_last_poll = now;
                    o->act = ID_SWING_POLL;
                    o->event_id = g_event_index;
                    o->kind = e->kind;
                }
            }
            return;
        }
        if (strcmp(e->kind, "spin") != 0 && valid && outside_hard_box(w)) {
            g_status = "wall_abort";
            stop = 1;
        }
        if (!valid) {
            g_status = "vision_loss";
            stop = 1;
        }
        if (stop) {
            o->act = ID_STOP;
            o->brake = e->brake;
            g_state = S_REST;
            g_t_state = now;
            g_t_stop_repeat = now;
            return;
        }
        if (now - g_t_last_send >= event_resend_s(now - g_t_event_start)) {
            g_t_last_send = now;
            o->act = ID_RESEND;
            o->l = e->l;
            o->r = e->r;
        }
        return;
    }

    case S_REST:
        if (now - g_t_state >= (e && e->rest > 0 ? e->rest : REST_S)) {
            o->act = ID_READ_END;
            g_state = S_END;
            g_t_state = now;
            return;
        }
        // 2026-12-05 (Run S rerun with gyro + 45 ms telegrams): the brick stopped answering for ~2.7 s right
        // when the event ended, the STOP never reached the robot and it drove into the wall. Repeat the stop
        // every 0.3 s while resting (idempotent; event_id -1 so the recorded stop time stays the first one).
        // Not for swings (their stop is the aux motor).
        if (e && !is_swing(e) && now - g_t_stop_repeat >= 0.3) {
            g_t_stop_repeat = now;
            o->act = ID_STOP;
            o->brake = e->brake;
            o->event_id = -1;
        }
        return;

    case S_END:
        o->act = ID_RECORD_END;
        o->status = g_status;
        g_event_index++;
        g_rehome_tries = 0;
        g_state = S_PRE;
        g_status = "ok";
        return;

    case S_READ1:
        return;
    }
}

int ident_aborted(void) { return g_aborted; }
int ident_events_done(void) { return g_event_index; }
