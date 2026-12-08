// finds the quickest way in on arcs without stopping to pivot

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ai_config.h"
#include "geometry.h"
#include "tpath.h"

#define NX 58
#define NY 40
#define NT 36
#define CELL 3.0
#define NCELL (NX * NY * NT)
#define STEP_S 0.2
#define HEAP_MAX 400000
#define EXPAND_MAX 30000

typedef struct {
    float x, y, angle, g;
    int parent;
    short prim;
    unsigned short stamp;
    char closed;
} Node;

static Node nodes[NCELL];
static struct {
    float field;
    int i;
} heap[HEAP_MAX];
static int heap_n;
static unsigned short stamp_now;

static void heap_push(float f, int i) {
    if (heap_n >= HEAP_MAX)
        return;
    int k = heap_n++;
    while (k > 0) {
        int p = (k - 1) / 2;
        if (heap[p].field <= f)
            break;
        heap[k] = heap[p];
        k = p;
    }
    heap[k].field = f;
    heap[k].i = i;
}

static int heap_pop(void) {
    int top = heap[0].i;
    float f = heap[--heap_n].field;
    int i = heap[heap_n].i, k = 0;
    for (;;) {
        int a = 2 * k + 1;
        if (a >= heap_n)
            break;
        if (a + 1 < heap_n && heap[a + 1].field < heap[a].field)
            a++;
        if (heap[a].field >= f)
            break;
        heap[k] = heap[a];
        k = a;
    }
    if (heap_n) {
        heap[k].field = f;
        heap[k].i = i;
    }
    return top;
}

// the moves we search over, a speed and a turn rate each
static const double PRIM_V[] = {TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST,
                                TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW,
                                -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV};
static const double PRIM_W[] = {-1.8, -0.8, 0.0,  0.8,  1.8, -2.5, -1.2, 0.0,
                                1.2,  2.5,  -2.2, -1.0, 0.0, 1.0,  2.2};
#define NPRIM ((int)(sizeof PRIM_V / sizeof PRIM_V[0]))

typedef struct {
    const TpathIn *in;
    double wall_margin;
    double opp_radius;
    double ball_radius;
    double shot_heading;
} Checks;

static int pose_ok(const Checks *c, double x, double y, double angle) {
    const TpathIn *in = c->in;
    Vec2 p = {x, y};
    if (!field_robot_ok(&in->field, p, c->wall_margin))
        return 0;
    if (in->opp_valid) {
        double ox = x - in->opp.x, oy = y - in->opp.y;
        if (c->opp_radius > 0 && ox * ox + oy * oy < c->opp_radius * c->opp_radius)
            return 0;
    }
    double rx = x - in->ball.x, ry = y - in->ball.y;
    if (c->ball_radius > 0 && rx * rx + ry * ry < c->ball_radius * c->ball_radius) {
        double along = rx * in->shot_dir.x + ry * in->shot_dir.y,
               lat = -rx * in->shot_dir.y + ry * in->shot_dir.x;
        double off = fabs(wrap(angle - c->shot_heading));
        if (!(along < -8.0 && fabs(lat) < 3.5 && off < 0.4))
            return 0;
    }
    return 1;
}

static int cell_of(double x, double y, double angle) {
    int ix = (int)floor(x / CELL), iy = (int)floor(y / CELL);
    int it = (int)floor((wrap(angle) + M_PI) / (2 * M_PI) * NT);
    if (it >= NT)
        it = NT - 1;
    if (it < 0)
        it = 0;
    if (ix < 0 || iy < 0 || ix >= NX || iy >= NY)
        return -1;
    return (ix * NY + iy) * NT + it;
}

typedef struct {
    double cd, sd;
    double radius;
    double ds;
    double dth;
} HalfArc;
static HalfArc half_arc[32];
static void prepare_arcs(void) {
    static int done = 0;
    if (done)
        return;

    for (int k = 0; k < NPRIM; k++) {
        double h = STEP_S * 0.5, dth = PRIM_W[k] * h;
        half_arc[k] = (HalfArc){cos(dth), sin(dth), fabs(PRIM_W[k]) < 1e-6 ? 0.0 : PRIM_V[k] / PRIM_W[k],
                                PRIM_V[k] * h, dth};
    }
    done = 1;
}

static inline void arc_half(const HalfArc *a, double *x, double *y, double *angle, double *c, double *s) {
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
    *angle += a->dth;
    if (*angle > M_PI)
        *angle -= 2 * M_PI;
    else if (*angle < -M_PI)
        *angle += 2 * M_PI;
}

// lower bound on the time left, keeps the search small
static float heuristic(double x, double y, Vec2 goal) {
    double d = hypot(x - goal.x, y - goal.y) - TPATH_GOAL_CM;
    return (float)(d > 0 ? d / PRIM_V[0] : 0.0);
}

// if we already start too close to something, shrink that margin so we can still move
static Checks make_checks(const TpathIn *in, Vec2 start) {
    Checks c = {in, TPATH_WALL_CM, OPP_RADIUS_CM + BOT_RADIUS_CM + 1.0, TPATH_BALL_CM,
                atan2(in->shot_dir.y, in->shot_dir.x)};
    double wall_now = field_wall_dist(&in->field, start);
    if (wall_now < c.wall_margin)
        c.wall_margin = wall_now - 1.0;
    if (in->opp_valid) {
        double opp_dist = hypot(start.x - in->opp.x, start.y - in->opp.y);
        if (opp_dist < c.opp_radius)
            c.opp_radius = opp_dist - 1.0;
    }
    double ball_dist = hypot(start.x - in->ball.x, start.y - in->ball.y);
    if (ball_dist < c.ball_radius)
        c.ball_radius = ball_dist - 0.5;
    return c;
}

// at the goal pose, driving forward, with enough straight at the end
static int goal_reached(const TpathIn *in, int index, Vec2 goal, double goal_heading) {
    const Node *node = &nodes[index];
    double tolerance = in->goal_rad > 0 ? in->goal_rad : TPATH_GOAL_RAD;
    if (!(node->prim >= 0 && PRIM_V[node->prim] > 0 &&
          hypot(node->x - goal.x, node->y - goal.y) < TPATH_GOAL_CM &&
          fabs(wrap(node->angle - goal_heading)) < tolerance))
        return 0;
    int straight = 0;
    for (int j = index; j >= 0 && nodes[j].prim >= 0 && straight < in->straight_arcs;
         j = nodes[j].parent, straight++)
        if (PRIM_V[nodes[j].prim] <= 0 || PRIM_W[nodes[j].prim] != 0.0)
            break;
    return straight >= in->straight_arcs;
}

// time for one move, with extra for changing direction and jerky steering
static double move_cost(const TpathIn *in, const Node *node, int k, int prev_gear, Motion prev) {
    double cost = STEP_S;
    int gear = PRIM_V[k] > 0 ? 1 : -1;
    if (node->prim < 0 && in->first_gear && gear != in->first_gear)
        cost += TPATH_SWITCH_PENALTY_S;
    if (prev_gear && gear != prev_gear)
        cost += TPATH_GEAR_COST_S;
    if (gear < 0)
        cost *= 1.08;
    if (node->prim >= 0)
        cost += 0.006 * fabs(PRIM_W[k] - PRIM_W[node->prim]);
    else
        cost += 0.012 * fabs(PRIM_W[k] - prev.w);
    return cost;
}

// try every move from one node and queue the ones that are better than what we had
static void expand(const Checks *checks, int index, Vec2 goal, Motion prev) {
    const Node *node = &nodes[index];
    int prev_gear = node->prim >= 0 ? (PRIM_V[node->prim] > 0 ? 1 : -1)
                                    : (prev.v > 3    ? 1
                                       : prev.v < -3 ? -1
                                                     : 0);
    double node_cos = cos((double)node->angle), node_sin = sin((double)node->angle);
    for (int k = 0; k < NPRIM; k++) {
        double x = node->x, y = node->y, angle = node->angle, cos_th = node_cos, sin_th = node_sin;
        // check the middle and the end of the arc
        arc_half(&half_arc[k], &x, &y, &angle, &cos_th, &sin_th);
        if (!pose_ok(checks, x, y, angle))
            continue;
        arc_half(&half_arc[k], &x, &y, &angle, &cos_th, &sin_th);
        if (!pose_ok(checks, x, y, angle))
            continue;

        double cost = move_cost(checks->in, node, k, prev_gear, prev);
        int j = cell_of(x, y, angle);
        if (j < 0)
            continue;
        Node *next = &nodes[j];
        float total = node->g + (float)cost;
        if (next->stamp == stamp_now && (next->closed || next->g <= total))
            continue;
        *next = (Node){(float)x, (float)y, (float)angle, total, index, (short)k, stamp_now, 0};
        heap_push(total + heuristic(x, y, goal), j);
    }
}

// walk back from the goal to get the path and the move to send now
static void read_path(int found, TpathOut *out) {
    static int chain[1024];
    int len = 0;
    for (int i = found; i >= 0 && len < 1024; i = nodes[i].parent)
        chain[len++] = i;
    out->ok = 1;
    out->time_s = nodes[found].g;
    out->n = 0;
    for (int q = len - 1; q >= 0 && out->n < TPATH_MAX_PTS; q--)
        out->pts[out->n++] = (Vec2){nodes[chain[q]].x, nodes[chain[q]].y};
    if (len < 2)
        return;
    int first = nodes[chain[len - 2]].prim;
    double v = PRIM_V[first], w = PRIM_W[first];
    // blend in the turn of the next move so steering is smoother
    if (len >= 3) {
        int second = nodes[chain[len - 3]].prim;
        if ((PRIM_V[second] > 0) == (v > 0))
            w = 0.65 * w + 0.35 * PRIM_W[second];
    }
    out->first = (Motion){v, w};
}

// search over short arcs and return the first move
int tpath_plan(const TpathIn *in, Vec2 start, double heading, Vec2 goal, double goal_heading, Motion prev,
               TpathOut *out) {
    memset(out, 0, sizeof *out);
    prepare_arcs();
    Checks checks = make_checks(in, start);

    // the stamp marks which nodes belong to this search so we do not clear them all each time
    if (++stamp_now == 0) {
        memset(nodes, 0, sizeof nodes);
        stamp_now = 1;
    }
    heap_n = 0;
    int start_cell = cell_of(start.x, start.y, heading);
    if (start_cell < 0)
        return 0;
    nodes[start_cell] = (Node){(float)start.x, (float)start.y, (float)heading, 0.0f, -1, -1, stamp_now, 0};
    heap_push(heuristic(start.x, start.y, goal), start_cell);

    while (heap_n && out->expanded < EXPAND_MAX) {
        int i = heap_pop();
        if (nodes[i].closed)
            continue;
        nodes[i].closed = 1;
        out->expanded++;
        if (goal_reached(in, i, goal, goal_heading)) {
            read_path(i, out);
            return 1;
        }
        expand(&checks, i, goal, prev);
    }
    return 0;
}
