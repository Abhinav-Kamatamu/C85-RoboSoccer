/***************************************************
 CSC C85 RoboSoccer - time-optimal approach path (no pivots). See tpath.h.

 A* over (x, y, heading). Each node keeps the continuous pose that reached it (hybrid-A* style), so
 the path is drivable and not snapped to the grid. Heuristic = straight-line distance / top speed.
***************************************************/
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "tpath.h"

#define NX 58
#define NY 40
#define NT 36
#define CELL 3.0
#define NCELL (NX * NY * NT)
#define STEP_S 0.2          // length of one arc
#define HEAP_MAX 400000
#define EXPAND_MAX 30000    // safety bound on the work per frame

typedef struct {
    float x, y, th, g;
    int parent;
    short prim;
    unsigned short stamp;
    char closed;
} Node;

static Node nodes[NCELL];
static struct { float f; int i; } heap[HEAP_MAX];
static int heap_n;
static unsigned short stamp_now;

static double wrap_angle(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

static void heap_push(float f, int i) {
    if (heap_n >= HEAP_MAX) return;
    int k = heap_n++;
    while (k > 0) {
        int p = (k - 1) / 2;
        if (heap[p].f <= f) break;
        heap[k] = heap[p];
        k = p;
    }
    heap[k].f = f;
    heap[k].i = i;
}

static int heap_pop(void) {
    int top = heap[0].i;
    float f = heap[--heap_n].f;
    int i = heap[heap_n].i, k = 0;
    for (;;) {
        int a = 2 * k + 1;
        if (a >= heap_n) break;
        if (a + 1 < heap_n && heap[a + 1].f < heap[a].f) a++;
        if (heap[a].f >= f) break;
        heap[k] = heap[a];
        k = a;
    }
    if (heap_n) {
        heap[k].f = f;
        heap[k].i = i;
    }
    return top;
}

// The arcs. v is never 0: no turning on the spot. Turn rates at each speed stay inside what the wheels can do.
static double PRIM_V[] = {TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST,
                                TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW,
                                -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV};
static const double PRIM_W[] = {-1.8, -0.8, 0.0, 0.8, 1.8,
                                -2.5, -1.2, 0.0, 1.2, 2.5,
                                -2.2, -1.0, 0.0, 1.0, 2.2};
#define NPRIM ((int)(sizeof PRIM_V / sizeof PRIM_V[0]))

typedef struct {
    const TpathIn *in;
    double wall_margin;   // required clearance (relaxed if we already start closer than that)
    double opp_radius;
    double ball_radius;
    double shot_psi;
} Checks;

static double wall_clearance(const Field *f, Vec2 p) {
    return field_wall_dist(f, p);
}

static int pose_ok(const Checks *c, double x, double y, double th) {
    const TpathIn *in = c->in;
    Vec2 p = {x, y};
    if (!field_robot_ok(&in->f, p, c->wall_margin)) return 0;
    if (in->opp_valid) {
        double ox = x - in->opp.x, oy = y - in->opp.y;
        if (c->opp_radius > 0 && ox * ox + oy * oy < c->opp_radius * c->opp_radius) return 0;
    }
    double rx = x - in->ball.x, ry = y - in->ball.y;
    if (c->ball_radius > 0 && rx * rx + ry * ry < c->ball_radius * c->ball_radius) {
        // only the straight corridor behind the ball, roughly facing along the shot, may come this close
        double along = rx * in->shot_dir.x + ry * in->shot_dir.y, lat = -rx * in->shot_dir.y + ry * in->shot_dir.x;
        double off = fabs(wrap_angle(th - c->shot_psi));
        if (!(along < -8.0 && fabs(lat) < 3.5 && off < 0.4)) return 0;
    }
    return 1;
}

static int cell_of(double x, double y, double th) {
    int ix = (int)floor(x / CELL), iy = (int)floor(y / CELL);
    int it = (int)floor((wrap_angle(th) + M_PI) / (2 * M_PI) * NT);
    if (it >= NT) it = NT - 1;
    if (it < 0) it = 0;
    if (ix < 0 || iy < 0 || ix >= NX || iy >= NY) return -1;
    return (ix * NY + iy) * NT + it;
}

// Each arc is applied by ROTATING the heading vector (cos, sin) with constants worked out once per primitive. Profiling (valgrind cachegrind, 2026-12-06) showed 43 % of all instructions in sin/cos: they were
// recomputed for every one of the 15 arcs tried at every node. Now: one sin/cos per node, a few multiplications per arc.
typedef struct {
    double cd, sd;   // cos / sin of the heading change over half a step
    double radius;   // v / w (0 for a straight arc)
    double ds;       // v * half step, used when straight
    double dth;      // heading change over half a step
} HalfArc;
static HalfArc half_arc[32];
static double env_speed(const char *name, double dflt) {
    const char *env = getenv(name);
    return (env && atof(env) > 0) ? atof(env) : dflt;
}
static void prepare_arcs(void) {
    static int done = 0;
    if (done) return;
    // env ROBO_TP_VFAST / VSLOW / VREV override the arc speeds (the first five arcs are fast, the next five slow, the last five reverse)
    double fast = env_speed("ROBO_TP_VFAST", TPATH_V_FAST), slow = env_speed("ROBO_TP_VSLOW", TPATH_V_SLOW), rev = env_speed("ROBO_TP_VREV", TPATH_V_REV);
    for (int k = 0; k < NPRIM; k++) PRIM_V[k] = k < 5 ? fast : (k < 10 ? slow : -rev);
    for (int k = 0; k < NPRIM; k++) {
        double h = STEP_S * 0.5, dth = PRIM_W[k] * h;
        half_arc[k] = (HalfArc){cos(dth), sin(dth), fabs(PRIM_W[k]) < 1e-6 ? 0.0 : PRIM_V[k] / PRIM_W[k], PRIM_V[k] * h, dth};
    }
    done = 1;
}
// advance half a step along arc k from (x, y) with heading vector (c, s) and angle th
static inline void arc_half(const HalfArc *a, double *x, double *y, double *th, double *c, double *s) {
    double c1 = *c * a->cd - *s * a->sd, s1 = *s * a->cd + *c * a->sd;
    if (a->radius == 0.0) {
        *x += a->ds * *c;
        *y += a->ds * *s;
    } else {
        *x += a->radius * (s1 - *s);
        *y -= a->radius * (c1 - *c);
    }
    *c = c1;
    *s = s1;
    *th += a->dth;
    if (*th > M_PI) *th -= 2 * M_PI;
    else if (*th < -M_PI) *th += 2 * M_PI;
}

static float heuristic(double x, double y, Vec2 goal) {
    double d = hypot(x - goal.x, y - goal.y) - TPATH_GOAL_CM;
    return (float)(d > 0 ? d / PRIM_V[0] : 0.0);
}

int tpath_plan(const TpathIn *in, Vec2 start, double psi, Vec2 goal, double goal_psi, Motion prev, TpathOut *out) {
    memset(out, 0, sizeof *out);

    Checks c = {in, TPATH_WALL_CM, OPP_RADIUS_CM + BOT_RADIUS_CM + 1.0, TPATH_BALL_CM, atan2(in->shot_dir.y, in->shot_dir.x)};
    prepare_arcs();
    // if we already stand closer to something than allowed, only forbid getting closer still
    double wall_now = wall_clearance(&in->f, start);
    if (wall_now < c.wall_margin) c.wall_margin = wall_now - 1.0;
    if (in->opp_valid) {
        double d = hypot(start.x - in->opp.x, start.y - in->opp.y);
        if (d < c.opp_radius) c.opp_radius = d - 1.0;
    }
    {
        double d = hypot(start.x - in->ball.x, start.y - in->ball.y);
        if (d < c.ball_radius) c.ball_radius = d - 0.5;
    }

    if (++stamp_now == 0) {
        memset(nodes, 0, sizeof nodes);
        stamp_now = 1;
    }
    heap_n = 0;
    int s0 = cell_of(start.x, start.y, psi);
    if (s0 < 0) return 0;
    nodes[s0] = (Node){(float)start.x, (float)start.y, (float)psi, 0.0f, -1, -1, stamp_now, 0};
    heap_push(heuristic(start.x, start.y, goal), s0);

    int found = -1;
    while (heap_n && out->expanded < EXPAND_MAX) {
        int i = heap_pop();
        Node *n = &nodes[i];
        if (n->closed) continue;
        n->closed = 1;
        out->expanded++;

        if (n->prim >= 0 && PRIM_V[n->prim] > 0 && hypot(n->x - goal.x, n->y - goal.y) < TPATH_GOAL_CM
            && fabs(wrap_angle(n->th - goal_psi)) < (in->goal_rad > 0 ? in->goal_rad : TPATH_GOAL_RAD)) {
            // straightened out: the last straight_arcs arcs drive forward without turning
            int straight = 0;
            for (int j = i; j >= 0 && nodes[j].prim >= 0 && straight < in->straight_arcs; j = nodes[j].parent, straight++)
                if (PRIM_V[nodes[j].prim] <= 0 || PRIM_W[nodes[j].prim] != 0.0) break;
            if (straight >= in->straight_arcs) {
                found = i;
                break;
            }
        }
        int prev_gear = n->prim >= 0 ? (PRIM_V[n->prim] > 0 ? 1 : -1) : (prev.v > 3 ? 1 : prev.v < -3 ? -1 : 0);

        double node_c = cos((double)n->th), node_s = sin((double)n->th);
        for (int k = 0; k < NPRIM; k++) {
            double x = n->x, y = n->y, th = n->th, cc = node_c, ss = node_s;
            arc_half(&half_arc[k], &x, &y, &th, &cc, &ss);
            if (!pose_ok(&c, x, y, th)) continue;
            arc_half(&half_arc[k], &x, &y, &th, &cc, &ss);
            if (!pose_ok(&c, x, y, th)) continue;

            double cost = STEP_S;
            int gear = PRIM_V[k] > 0 ? 1 : -1;
            // committed gear: a PENALTY, not a ban, so one search still finds the other way when it is the only (or a much faster) one
            if (n->prim < 0 && in->first_gear && gear != in->first_gear) cost += TPATH_SWITCH_PENALTY_S;
            if (prev_gear && gear != prev_gear) cost += TPATH_GEAR_COST_S;           // stopping and reversing takes real time
            if (gear < 0) cost *= 1.08;                                               // reversing is a little less trusted
            if (n->prim >= 0) cost += 0.006 * fabs(PRIM_W[k] - PRIM_W[n->prim]);      // prefer smooth turn rates
            else cost += 0.012 * fabs(PRIM_W[k] - prev.w);                            // do not flip-flop frame to frame

            int j = cell_of(x, y, th);
            if (j < 0) continue;
            Node *m = &nodes[j];
            float g = n->g + (float)cost;
            if (m->stamp == stamp_now && (m->closed || m->g <= g)) continue;
            *m = (Node){(float)x, (float)y, (float)th, g, i, (short)k, stamp_now, 0};
            heap_push(g + heuristic(x, y, goal), j);
        }
    }
    if (found < 0) return 0;

    static int chain[1024];
    int len = 0;
    for (int i = found; i >= 0 && len < 1024; i = nodes[i].parent) chain[len++] = i;
    out->ok = 1;
    out->time_s = nodes[found].g;
    out->n = 0;
    for (int q = len - 1; q >= 0 && out->n < TPATH_MAX_PTS; q--) out->pts[out->n++] = (Vec2){nodes[chain[q]].x, nodes[chain[q]].y};

    if (len >= 2) {
        int k1 = nodes[chain[len - 2]].prim;
        double v = PRIM_V[k1], w = PRIM_W[k1];
        // blend with the second arc (same gear) so the command does not jump between the discrete turn rates
        if (len >= 3) {
            int k2 = nodes[chain[len - 3]].prim;
            if ((PRIM_V[k2] > 0) == (v > 0)) w = 0.65 * w + 0.35 * PRIM_W[k2];
        }
        out->first = (Motion){v, w};
    }
    return 1;
}
