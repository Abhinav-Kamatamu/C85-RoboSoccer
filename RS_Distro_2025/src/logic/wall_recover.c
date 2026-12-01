/***************************************************
 CSC C85 RoboSoccer wall recovery decision logic
***************************************************/
#include "wall_recover.h"
#include "ai_config.h"
#include "geometry.h"
#include "stall.h"
#include <math.h>
#include <stddef.h>

// What the trigger saw on the frame it fired. plan_wall_recover uses it once.
typedef struct {
    int fresh;         // set by the trigger, cleared once the plan reads it
    int corner_stuck;  // on an end wall (goal line included) or in a corner
    int ns_wall_stuck; // on the north or south wall away from the corners
    int ew_wall_stuck; // on the east or west wall away from the corners
    int nose;          // pushing with the prongs, not the tail
    Vec2 in;           // direction from the wall we pushed back into the field
    Vec2 ns_in;        // off the closer north or south wall, whether we touch it or not
    Vec2 ew_in;        // off the closer east or west wall, whether we touch it or not
} WallStuck;

static WallStuck g_stuck;

// Pushing but not moving history for the trigger. Only one mode runs at a
// time so one is enough.
static StallDetector g_wall_stall;

// ========================================================================
// HELPERS FOR WALL_STUCK_UPDATE
// ========================================================================

void wall_stuck_reset(void) {
    stall_reset(&g_wall_stall);
}

// Gap from our closest body corner to one pair of walls only. ns = 1 keeps the
// north and south walls, ns = 0 keeps the east and west walls.
static double wall_dist(const World *w, int ns, Vec2 *in) {
    Vec2 lo = w->field_min, hi = w->field_max; // copy of the real field, lo is top left and hi is bottom right
    if (ns) {
        lo.x = -1e6;      // move the west wall a million cm left
        hi.x = 1e6;       // and the east wall a million cm right so they can never be the nearest
    } else {
        lo.y = -1e6;      // move the north wall a million cm up
        hi.y = 1e6;       // and the south wall a million cm down
    }
    return footprint_wall_dist(w->self.pos, w->self.heading, lo, hi, in);
}

// 1 if we touch the wall and are driving into it. Driving forward pushes
// with the nose, reversing pushes with the tail
static int pushing_wall(const World *w, double gap, Vec2 in, double cmd_v) {
    double out_dot = -vec2_dot(w->self.heading, in);
    if (cmd_v < 0)
        out_dot = -out_dot;
    return gap <= WALL_CONTACT_CM && out_dot >= WALL_OUTWARD_DOT;
}

// ========================================================================
// HELPERS FOR PLAN_WALL_RECOVER
// ========================================================================

// Pose after a reverse pivot by turn_rad (+ = clockwise on screen). The wheel
// on the far side of the turn holds still and the other one reverses, so the
// nose swings toward the turn and the body backs away from what it hit.
static void pivot_pose(
    Vec2 pos, Vec2 heading, double turn_rad, Vec2 *pos_out, Vec2 *heading_out)
{
    double s = (turn_rad >= 0) ? 1.0 : -1.0;
    Vec2 right = {-heading.y, heading.x};
    Vec2 pivot = vec2_add(pos, vec2_scale(right, -s * WHEEL_TRACK_CM / 2.0));
    double c = cos(turn_rad), sn = sin(turn_rad);
    Vec2 r = vec2_sub(pos, pivot);
    *pos_out = vec2_add(pivot, (Vec2){r.x * c - r.y * sn, r.x * sn + r.y * c});
    *heading_out = (Vec2){heading.x * c - heading.y * sn, heading.x * sn + heading.y * c};
}

// 1 if pivoting by turn_rad never brings the body closer to a wall or the
// opponent than ROTATE_CLEAR_CM (or than it already is, if it starts closer).
// The opponent is treated as a disc about our own half width.
static int pivot_has_room(const World *w, double turn_rad)
{
    double wall0 = footprint_wall_dist(
        w->self.pos, w->self.heading, w->field_min, w->field_max, NULL);
    double wall_min = fmin(wall0, ROTATE_CLEAR_CM) - 0.5;
    double opp0 = 1e9;
    if (w->opp.valid)
        opp0 = footprint_point_dist(w->self.pos, w->self.heading, w->opp.pos);
    double opp_min = BOT_HALF_WIDTH_CM + ROTATE_CLEAR_CM;
    for (int i = 1; i <= 9; i++)
    {
        Vec2 p, h;
        pivot_pose(w->self.pos, w->self.heading, turn_rad * i / 9.0, &p, &h);
        if (footprint_wall_dist(p, h, w->field_min, w->field_max, NULL) < wall_min)
            return 0;
        if (w->opp.valid)
        {
            double d = footprint_point_dist(p, h, w->opp.pos);
            if (d < opp_min && d < opp0 - 0.5)
                return 0;
        }
    }
    return 1;
}

// How much is left to turn from hdg to target going in direction s, in [0, 2pi)
double turn_left_rad(double target, double hdg, double s)
{
    double r = fmod(s * (target - hdg), 2.0 * M_PI);
    return (r < 0) ? r + 2.0 * M_PI : r;
}

// Splits the arrow from us to p into how far it is along our path to dest
// (ahead, negative if behind us) and how far it is off to the side of that
// path (sideways, always positive). Both in cm.
static void path_split(Vec2 self, Vec2 dest, Vec2 p, double *ahead, double *sideways)
{
    Vec2 dir = vec2_normalize(vec2_sub(dest, self)); // unit arrow along the path
    Vec2 to_p = vec2_sub(p, self);
    *ahead = vec2_dot(to_p, dir);
    *sideways = fabs(dir.x * to_p.y - dir.y * to_p.x); // cross product
}


// ========================================================================
// WALL_STUCK_UPDATE
// ========================================================================

// Builds a stall detector, building on top of 0.5 seconds stalled
// Stuck on a wall checks broken into two scenarios:
// 1. Corner stuck case
// 2. North/South wall stuck case
// 3. East/West wall stuck case
//
// Sets following flags for the plan to read: 
//  - corner_stuck
//  - ns_wall_stuck
//  - nose
//  - in
//  - fresh
int wall_stuck_update(const World *w, double cmd_v) {

    if (!w->self.valid)
    {
        wall_stuck_reset();
        return 0;
    }

    Vec2 in; Vec2 ns_in; Vec2 ew_in;
    double ns_gap = wall_dist(w, 1, &ns_in);    // distance to closer of north or south wall
    double ew_gap = wall_dist(w, 0, &ew_in); // distance to closer ofeast or west wall
    int corner = 0;
    int ns_wall = 0;
    int ew_wall = 0;
    int touching = 0;
    
    // Corner case including E/W walls.
    if (ns_gap <= WALL_CONTACT_CM &&  ew_gap <= WALL_CONTACT_CM 
        && (pushing_wall(w, ns_gap, ns_in, cmd_v) || pushing_wall(w, ew_gap, ew_in, cmd_v))) { // touching a corner and bot heaading into wall => stuck on corner
        touching = 1;
        corner = 1;
        in = (ns_gap < ew_gap) ? ns_in : ew_in;
    }
    // North/South wall case
    else if (ns_gap <= WALL_CONTACT_CM && pushing_wall(w, ns_gap, ns_in, cmd_v)) {
        touching =1;
        ns_wall = 1;
        in = ns_in;
    }
    // East/West wall case
    else if (ew_gap <= WALL_CONTACT_CM && pushing_wall(w, ew_gap, ew_in, cmd_v)) {
        touching = 1;
        ew_wall = 1;
        in = ew_in;
    }

    if (!touching) {
        wall_stuck_reset(); // reset timer for next possible contact
        return 0; // do this before calling stall_update_window
    }
    if (!stall_update_window(&g_wall_stall, w->now, w->self.pos, 1, cmd_v, WALL_STALL_S))
        return 0;

    // Write every flag so none are left over from the last trigger
    g_stuck.corner_stuck = corner;
    g_stuck.ns_wall_stuck = ns_wall;
    g_stuck.ew_wall_stuck = ew_wall;

    g_stuck.nose = cmd_v >= 0;
    g_stuck.in = in;
    g_stuck.ns_in = ns_in;
    g_stuck.ew_in = ew_in;
    g_stuck.fresh = 1;
    wall_stuck_reset(); // so the next trigger needs a full WALL_STALL_S again
    return 1;
}

// ========================================================================
// PLAN_WALL_RECOVER
// ========================================================================

// Reads flags from wall_stuck_update and returns a mode for skill_leave_wall to run => go to skills.c
int plan_wall_recover(const World *w, int carry, double *sign, double *target) {
    // Only prongs on the wall get a plan. Tail contact, or getting here
    // without the trigger firing, keeps the old drive straight out logic.
    WallStuck stuck = g_stuck;
    g_stuck.fresh = 0;

    if (!stuck.fresh || !stuck.nose)
        return WR_LEGACY;

    Vec2 in = stuck.in;
    double hdg = angle_of(w->self.heading);
    double mid_x = (w->field_min.x + w->field_max.x) / 2.0;
    double end_x = (w->self.pos.x < mid_x) ? w->field_min.x : w->field_max.x;

    if (stuck.corner_stuck || stuck.ew_wall_stuck) {

        if (!carry)
            return WR_BACKUP; // no ball, back out

        // Check bot-opp-ball-goal positions relative to each other...
        //
        // If ball wih us && on enemy goal side
        //      If enemy in between us and goal
        //          Rotate in place away from goal
        //      Rotate towards goal
        // If ball with us & on our goal side
        //      If we are between enemy and goal
        //          Rotate in place toward our goal 
        //      Rotate away from goal
        
        // check which goal we are by
        int opp_side = fabs(w->their_goal.x - end_x) < 1.0;

        // Ball with us on opponent's side
        if (opp_side && carry) {

            Vec2 to_goal = vec2_sub(w->their_goal, w->self.pos); // us to their goal
            double toward = angle_of(to_goal); // heading that faces opp goal

            // Check if opponent is between us and the goal => blocked. It is
            // if it sits ahead of us on the path, before the goal, and close
            // enough to the side that our bodies would hit driving straight there
            int blocked = 0;
            Vec2 to_opp = {0, 0};
            if (w->opp.valid) {
                to_opp = vec2_sub(w->opp.pos, w->self.pos);
                double ahead, sideways;
                path_split(w->self.pos, w->their_goal, w->opp.pos, &ahead, &sideways);
                blocked = ahead > 0 && ahead < vec2_len(to_goal) &&
                          sideways < BOT_HALF_WIDTH_CM + OPP_WIDTH_CM / 2.0;
            }

            if (blocked) {
                // Rotate in place away from enemy. Turn the opposite way to the
                // side it is on and stop once we face one of ew, parallel to ns wall
                *sign = (angle_diff_rad(angle_of(to_opp), hdg) >= 0) ? -1.0 : 1.0;
                *target = angle_of(stuck.ew_in);
                return WR_TURN;
            }

            // Else rotate towards goal, the short way
            *sign = (angle_diff_rad(toward, hdg) >= 0) ? 1.0 : -1.0;
            *target = toward;
            return WR_TURN;
        }

        // Ball is with us on our side
        if (!opp_side && carry) {
            Vec2 to_goal = vec2_sub(w->own_goal, w->self.pos); // us to our goal
            double toward = angle_of(to_goal); // heading that faces our goal

            // Check if we are between the opponent and our goal => we_block.
            // We are if the opponent sits behind us on the path to our goal
            // and close enough to the side of it to be in line with us
            int we_block = 0;
            if (w->opp.valid) {
                double ahead, sideways;
                path_split(w->self.pos, w->own_goal, w->opp.pos, &ahead, &sideways);
                we_block = ahead < 0 && sideways < BOT_HALF_WIDTH_CM + OPP_WIDTH_CM / 2.0;
            }

            if (we_block) {
                // Rotate until parallel with our goal line, 
                // facing along the end wall away from the north or south wall, 
                // and keep the ball shielded against the end wall
                *target = angle_of(stuck.ns_in);
            } else {
                // Else rotate away from our goal until we face their half,
                // straight off the end wall
                *target = angle_of(stuck.ew_in);
            }

            // Always rotate away from our goal, so the nose and ball never
            // point at it on the way round
            *sign = (angle_diff_rad(toward, hdg) >= 0) ? -1.0 : 1.0;
            return WR_TURN;
        }
    }

    // Straight wall. Each pivot direction ends parallel to the wall, facing
    // whichever way along it that direction reaches first.
    Vec2 along = {-in.y, in.x};
    Vec2 tgt[2];
    double turn[2];
    int ok[2];
    for (int k = 0; k < 2; k++)
    {
        double s = k ? -1.0 : 1.0;
        double ra = turn_left_rad(angle_of(along), hdg, s);
        double rb = turn_left_rad(angle_of(vec2_scale(along, -1.0)), hdg, s);
        tgt[k] = (ra < rb) ? along : vec2_scale(along, -1.0);
        turn[k] = s * fmin(ra, rb);
        ok[k] = pivot_has_room(w, turn[k]);
    }
    // Which way along the wall we'd rather end up facing. Away from a close
    // opponent first, then toward their goal with the ball, else toward the
    // nearer corner so the booty swings away from it.
    Vec2 want;
    if (w->opp.valid && vec2_dist(w->opp.pos, w->self.pos) < OPP_DANGER_CM)
        want = vec2_sub(w->self.pos, w->opp.pos);
    else if (carry)
        want = vec2_sub(w->their_goal, w->self.pos);
    else
        want = (Vec2){end_x - w->self.pos.x, 0};
    int k = (vec2_dot(tgt[0], want) >= vec2_dot(tgt[1], want)) ? 0 : 1;
    if (!ok[k])
        k = 1 - k;
    if (!ok[k])
        return WR_BACKUP;
    *sign = k ? -1.0 : 1.0;
    *target = angle_of(tgt[k]);
    return WR_PIVOT;
}
