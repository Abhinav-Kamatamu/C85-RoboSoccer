// finds the quickest way in on arcs without stopping to pivot

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ai_config.h"
#include "geometry.h"
#include "tpath.h"

#define CELLS_X 58
#define CELLS_Y 40
#define N_HEADINGS 36
#define CELL 3.0
#define N_CELLS (CELLS_X * CELLS_Y * N_HEADINGS)
#define STEP_S 0.2
#define HEAP_MAX 400000
#define EXPAND_MAX 30000

// one cell of the search, a position and heading we have reached
typedef struct {
    float x, y, angle, cost_so_far;
    int parent;
    short move;
    unsigned short stamp;
    char closed;
} Node;

static Node nodes[N_CELLS];
static struct {
    float priority; // cost so far plus the guess of what is left
    int cell;
} heap[HEAP_MAX];
static int heap_n;
static unsigned short stamp_now;

// add a cell to the priority queue, cheapest stays on top
static void heap_push(float priority, int cell) {
    if (heap_n >= HEAP_MAX)
        return;
    int slot = heap_n++;
    while (slot > 0) {
        int parent = (slot - 1) / 2;
        if (heap[parent].priority <= priority)
            break;
        heap[slot] = heap[parent];
        slot = parent;
    }
    heap[slot].priority = priority;
    heap[slot].cell = cell;
}

// take the cheapest cell off the queue
static int heap_pop(void) {
    int top = heap[0].cell;
    // move the last entry down from the top until it is in order again
    float priority = heap[--heap_n].priority;
    int cell = heap[heap_n].cell, slot = 0;
    for (;;) {
        int child = 2 * slot + 1;
        if (child >= heap_n)
            break;
        if (child + 1 < heap_n && heap[child + 1].priority < heap[child].priority)
            child++;
        if (heap[child].priority >= priority)
            break;
        heap[slot] = heap[child];
        slot = child;
    }
    if (heap_n) {
        heap[slot].priority = priority;
        heap[slot].cell = cell;
    }
    return top;
}

// the moves we search over, a speed and a turn rate each
static const double MOVE_V[] = {TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST, TPATH_V_FAST,
                                TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW, TPATH_V_SLOW,
                                -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV, -TPATH_V_REV};
static const double MOVE_W[] = {-1.8, -0.8, 0.0,  0.8,  1.8, -2.5, -1.2, 0.0,
                                1.2,  2.5,  -2.2, -1.0, 0.0, 1.0,  2.2};
#define N_MOVES ((int)(sizeof MOVE_V / sizeof MOVE_V[0]))

// how close we may come to walls, them and the ball
typedef struct {
    const TpathIn *in;
    double wall_margin;
    double opp_radius;
    double ball_radius;
    double shot_heading;
} Checks;

// may the robot be here
static int pose_ok(const Checks *checks, double x, double y, double angle) {
    const TpathIn *in = checks->in;
    Vec2 p = {x, y};
    // walls first, then the opponent
    if (!field_robot_ok(&in->field, p, checks->wall_margin))
        return 0;
    if (in->opp_valid) {
        double from_opp_x = x - in->opp.x, from_opp_y = y - in->opp.y;
        if (checks->opp_radius > 0 &&
            from_opp_x * from_opp_x + from_opp_y * from_opp_y < checks->opp_radius * checks->opp_radius)
            return 0;
    }
    // stay off the ball, except coming in straight from behind it
    double from_ball_x = x - in->ball.x, from_ball_y = y - in->ball.y;
    if (checks->ball_radius > 0 &&
        from_ball_x * from_ball_x + from_ball_y * from_ball_y < checks->ball_radius * checks->ball_radius) {
        double along = from_ball_x * in->shot_dir.x + from_ball_y * in->shot_dir.y,
               side = -from_ball_x * in->shot_dir.y + from_ball_y * in->shot_dir.x;
        double heading_off = fabs(wrap(angle - checks->shot_heading));
        if (!(along < -8.0 && fabs(side) < 3.5 && heading_off < 0.4))
            return 0;
    }
    return 1;
}

// which search cell a position and heading falls in
static int cell_of(double x, double y, double angle) {
    int cell_x = (int)floor(x / CELL), cell_y = (int)floor(y / CELL);
    int cell_heading = (int)floor((wrap(angle) + M_PI) / (2 * M_PI) * N_HEADINGS);
    if (cell_heading >= N_HEADINGS)
        cell_heading = N_HEADINGS - 1;
    if (cell_heading < 0)
        cell_heading = 0;
    if (cell_x < 0 || cell_y < 0 || cell_x >= CELLS_X || cell_y >= CELLS_Y)
        return -1;
    return (cell_x * CELLS_Y + cell_y) * N_HEADINGS + cell_heading;
}

// precomputed half of one move so the search does no trigonometry per step
typedef struct {
    double cos_step, sin_step;
    double radius;
    double step_len;
    double step_angle;
} HalfArc;
static HalfArc half_arc[32];
// work the moves out once
static void prepare_arcs(void) {
    static int done = 0;
    if (done)
        return;

    for (int k = 0; k < N_MOVES; k++) {
        double half_step = STEP_S * 0.5, turn = MOVE_W[k] * half_step;
        half_arc[k] = (HalfArc){cos(turn), sin(turn), fabs(MOVE_W[k]) < 1e-6 ? 0.0 : MOVE_V[k] / MOVE_W[k],
                                MOVE_V[k] * half_step, turn};
    }
    done = 1;
}

// advance a pose by half of one move
static inline void arc_half(const HalfArc *arc, double *x, double *y, double *angle, double *cos_now,
                            double *sin_now) {
    double next_cos = *cos_now * arc->cos_step - *sin_now * arc->sin_step,
           next_sin = *sin_now * arc->cos_step + *cos_now * arc->sin_step;
    if (arc->radius == 0.0) {
        *x += arc->step_len * *cos_now;
        *y += arc->step_len * *sin_now;
    } else {
        *x += arc->radius * (next_sin - *sin_now);
        *y -= arc->radius * (next_cos - *cos_now);
    }
    *cos_now = next_cos;
    *sin_now = next_sin;
    *angle += arc->step_angle;
    if (*angle > M_PI)
        *angle -= 2 * M_PI;
    else if (*angle < -M_PI)
        *angle += 2 * M_PI;
}

// lower bound on the time left, keeps the search small
static float heuristic(double x, double y, Vec2 goal) {
    double d = hypot(x - goal.x, y - goal.y) - TPATH_GOAL_CM;
    return (float)(d > 0 ? d / MOVE_V[0] : 0.0);
}

// if we already start too close to something, shrink that margin so we can still move
static Checks make_checks(const TpathIn *in, Vec2 start) {
    Checks checks = {in, TPATH_WALL_CM, OPP_RADIUS_CM + BOT_RADIUS_CM + 1.0, TPATH_BALL_CM,
                     atan2(in->shot_dir.y, in->shot_dir.x)};
    double wall_now = field_wall_dist(&in->field, start);
    if (wall_now < checks.wall_margin)
        checks.wall_margin = wall_now - 1.0;
    if (in->opp_valid) {
        double opp_dist = hypot(start.x - in->opp.x, start.y - in->opp.y);
        if (opp_dist < checks.opp_radius)
            checks.opp_radius = opp_dist - 1.0;
    }
    double ball_dist = hypot(start.x - in->ball.x, start.y - in->ball.y);
    if (ball_dist < checks.ball_radius)
        checks.ball_radius = ball_dist - 0.5;
    return checks;
}

// at the goal pose, driving forward, with enough straight at the end
static int goal_reached(const TpathIn *in, int index, Vec2 goal, double goal_heading) {
    const Node *node = &nodes[index];
    double tolerance = in->goal_rad > 0 ? in->goal_rad : TPATH_GOAL_RAD;
    if (!(node->move >= 0 && MOVE_V[node->move] > 0 &&
          hypot(node->x - goal.x, node->y - goal.y) < TPATH_GOAL_CM &&
          fabs(wrap(node->angle - goal_heading)) < tolerance))
        return 0;
    // count the straight forward moves leading into this cell
    int straight = 0;
    for (int j = index; j >= 0 && nodes[j].move >= 0 && straight < in->straight_arcs;
         j = nodes[j].parent, straight++)
        if (MOVE_V[nodes[j].move] <= 0 || MOVE_W[nodes[j].move] != 0.0)
            break;
    return straight >= in->straight_arcs;
}

// time for one move, with extra for changing direction and jerky steering
static double move_cost(const TpathIn *in, const Node *node, int k, int prev_gear, Motion prev) {
    double cost = STEP_S;
    int gear = MOVE_V[k] > 0 ? 1 : -1;
    if (node->move < 0 && in->first_gear && gear != in->first_gear)
        cost += TPATH_SWITCH_PENALTY_S;
    if (prev_gear && gear != prev_gear)
        cost += TPATH_GEAR_COST_S;
    if (gear < 0)
        cost *= 1.08;
    if (node->move >= 0)
        cost += 0.006 * fabs(MOVE_W[k] - MOVE_W[node->move]);
    else
        cost += 0.012 * fabs(MOVE_W[k] - prev.w);
    return cost;
}

// try every move from one node and queue the ones that are better than what we had
static void expand(const Checks *checks, int index, Vec2 goal, Motion prev) {
    const Node *node = &nodes[index];
    int prev_gear = node->move >= 0 ? (MOVE_V[node->move] > 0 ? 1 : -1)
                                    : (prev.v > 3    ? 1
                                       : prev.v < -3 ? -1
                                                     : 0);
    double node_cos = cos((double)node->angle), node_sin = sin((double)node->angle);
    for (int k = 0; k < N_MOVES; k++) {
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
        float total = node->cost_so_far + (float)cost;
        if (next->stamp == stamp_now && (next->closed || next->cost_so_far <= total))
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
    out->time_s = nodes[found].cost_so_far;
    out->n = 0;
    for (int q = len - 1; q >= 0 && out->n < TPATH_MAX_PTS; q--)
        out->pts[out->n++] = (Vec2){nodes[chain[q]].x, nodes[chain[q]].y};
    if (len < 2)
        return;
    int first = nodes[chain[len - 2]].move;
    double v = MOVE_V[first], w = MOVE_W[first];
    // blend in the turn of the next move so steering is smoother
    if (len >= 3) {
        int second = nodes[chain[len - 3]].move;
        if ((MOVE_V[second] > 0) == (v > 0))
            w = 0.65 * w + 0.35 * MOVE_W[second];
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
