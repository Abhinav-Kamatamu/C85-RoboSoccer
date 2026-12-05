#!/usr/bin/env python3
"""
world_log_replay.py - offline analyzer for world.log, the always-on per-frame
log written by logic/perception.c's world_log_frame() (one line per frame,
living at <run>/.local/logs/<timestamp>/world.log - see log_dir_get()).

Why this exists: nothing in the repo parses world.log today. On hardware
test day, "the robot did something weird around minute 3" otherwise means
manually grepping a multi-thousand-line text file against a stopwatch. This
turns that into three questions you can actually ask:

    python3 world_log_replay.py world.log                  # summary report
    python3 world_log_replay.py world.log --around 183.4    # what happened near t=183.4s
    python3 world_log_replay.py world.log --csv out.csv     # for plotting elsewhere

No dependencies beyond the standard library - meant to run on a laptop
during a live test session, not on the EV3.
"""
import argparse
import csv
import re
import sys

STATE_NAMES = {
    0: "S_IDENTIFY",
    1: "S_READY",
    10: "S_ATTACK",
    11: "S_DRIBBLE",
    20: "S_DEFEND",
    91: "S_UNSTICK",
    95: "S_LOST",
}

FLOAT = r"(-?[\d.]+(?:[eE][-+]?\d+)?)"

RE_T_STATE = re.compile(r"t=" + FLOAT + r" state=(-?\d+)")
RE_AGENT = {
    name: re.compile(
        name + r"\[valid=(-?\d+) lost=(-?\d+) pos=\(" + FLOAT + r"," + FLOAT +
        r"\) vel=\(" + FLOAT + r"," + FLOAT + r"\) heading=\(" + FLOAT + r"," + FLOAT + r"\)\]"
    )
    for name in ("self", "opp", "ball")
}
RE_MOTION = re.compile(r"motion\[v=" + FLOAT + r" w=" + FLOAT + r"\]")
RE_PLAN = re.compile(r"plan\[staging=\(" + FLOAT + r"," + FLOAT + r"\) aim=\(" + FLOAT + r"," + FLOAT + r"\)\]")
RE_PLAN2 = re.compile(
    r"plan2\[push_dir=\(" + FLOAT + r"," + FLOAT + r"\) steer_to=\(" + FLOAT + r"," + FLOAT +
    r"\) committed=(-?\d+) dubins=(-?\d+)\]"
)
RE_SENT = re.compile(r"sent\[prev_l=" + FLOAT + r" prev_r=" + FLOAT + r"\]")
RE_BLOB = {
    name: re.compile(name + r"\[(null|cx=.*?)\] ?")
    for name in ("blob_self", "blob_opp", "blob_ball")
}


def parse_agent(line, name):
    m = RE_AGENT[name].search(line)
    if not m:
        return None
    g = [float(x) for x in m.groups()]
    return {
        "valid": int(g[0]), "lost": int(g[1]),
        "pos": (g[2], g[3]), "vel": (g[4], g[5]), "heading": (g[6], g[7]),
    }


def parse_line(line):
    m = RE_T_STATE.search(line)
    if not m:
        return None
    t, state = float(m.group(1)), int(m.group(2))
    rec = {"t": t, "state": state}
    for name in ("self", "opp", "ball"):
        rec[name] = parse_agent(line, name)
    mm = RE_MOTION.search(line)
    rec["motion"] = (float(mm.group(1)), float(mm.group(2))) if mm else None
    mp = RE_PLAN.search(line)
    rec["plan"] = ((float(mp.group(1)), float(mp.group(2))), (float(mp.group(3)), float(mp.group(4)))) if mp else None
    mp2 = RE_PLAN2.search(line)
    rec["plan2"] = {
        "push_dir": (float(mp2.group(1)), float(mp2.group(2))),
        "steer_to": (float(mp2.group(3)), float(mp2.group(4))),
        "committed": int(mp2.group(5)),
        "dubins": int(mp2.group(6)),
    } if mp2 else None
    ms = RE_SENT.search(line)
    rec["sent"] = (float(ms.group(1)), float(ms.group(2))) if ms else None
    for name in ("blob_self", "blob_opp", "blob_ball"):
        mb = RE_BLOB[name].search(line)
        rec[name] = None if (not mb or mb.group(1) == "null") else mb.group(1)
    return rec


def load(path):
    recs = []
    bad = 0
    with open(path, "r", errors="replace") as f:
        for line in f:
            rec = parse_line(line)
            if rec is None:
                if line.strip():
                    bad += 1
                continue
            recs.append(rec)
    if bad:
        print(f"[warn] {bad} line(s) did not match the expected format and were skipped "
              f"(truncated write, or world.log's format changed since this script was written)",
              file=sys.stderr)
    return recs


def state_name(s):
    return STATE_NAMES.get(s, f"UNKNOWN({s})")


def fmt_t(t):
    return f"{t:8.3f}s"


def summarize(recs):
    if not recs:
        print("No frames parsed.")
        return
    t0, t1 = recs[0]["t"], recs[-1]["t"]
    print(f"=== {len(recs)} frames, t={t0:.3f}s..{t1:.3f}s (span {t1 - t0:.1f}s) ===\n")

    # State transitions
    print("-- state transitions --")
    prev = None
    for r in recs:
        if r["state"] != prev:
            print(f"  {fmt_t(r['t'])}  -> {state_name(r['state'])}")
            prev = r["state"]
    print()

    # Lost/valid streaks per agent
    for name in ("self", "opp", "ball"):
        print(f"-- {name}: lost-tracking streaks --")
        streak_start = None
        n_lost_frames = 0
        longest = (0.0, None)
        for r in recs:
            a = r[name]
            lost_now = a is not None and a["valid"] == 0
            if lost_now:
                n_lost_frames += 1
                if streak_start is None:
                    streak_start = r["t"]
            else:
                if streak_start is not None:
                    dur = r["t"] - streak_start
                    print(f"  lost {fmt_t(streak_start)} .. {fmt_t(r['t'])}  ({dur:.2f}s)")
                    if dur > longest[0]:
                        longest = (dur, streak_start)
                    streak_start = None
        if streak_start is not None:
            dur = recs[-1]["t"] - streak_start
            print(f"  lost {fmt_t(streak_start)} .. end  ({dur:.2f}s, still lost at end of log)")
            if dur > longest[0]:
                longest = (dur, streak_start)
        pct = 100.0 * n_lost_frames / len(recs)
        print(f"  summary: {n_lost_frames}/{len(recs)} frames lost ({pct:.1f}%), "
              f"longest streak {longest[0]:.2f}s starting {fmt_t(longest[1]) if longest[1] is not None else 'n/a'}")
        print()

    # Implausible-jump rejections: blob present but valid=0 for an agent.
    # fill_agent() (logic/perception.c) sets valid=0 either because the
    # vision pipeline didn't find a blob at all, OR because it found one but
    # MAX_PLAUSIBLE_SPEED_CMPS rejected the implied motion as noise. Only the
    # second case has a blob_* entry alongside valid=0 - that distinction is
    # otherwise invisible in the self/opp/ball[] block alone.
    for name, blobkey in (("self", "blob_self"), ("opp", "blob_opp"), ("ball", "blob_ball")):
        flagged = [r for r in recs if r[name] is not None and r[name]["valid"] == 0 and r[blobkey] is not None]
        if flagged:
            print(f"-- {name}: {len(flagged)} frame(s) where a blob WAS seen but got marked invalid "
                  f"(likely MAX_PLAUSIBLE_SPEED_CMPS rejecting an implausible jump, not a real dropout) --")
            for r in flagged[:10]:
                print(f"  {fmt_t(r['t'])}  {blobkey}[{r[blobkey]}]")
            if len(flagged) > 10:
                print(f"  ... and {len(flagged) - 10} more")
            print()

    # Stall-like episodes: commanded nonzero but self.vel ~0 for a while.
    print("-- possible actuation stalls (commanded motion, self not moving) --")
    STALL_V_THRESH_CMPS = 3.0
    STALL_MIN_S = 1.0
    run_start = None
    for r in recs:
        s = r["self"]
        mot = r["motion"]
        moving_cmd = mot is not None and (abs(mot[0]) > 1.0 or abs(mot[1]) > 0.1)
        self_still = s is not None and s["valid"] == 1 and (s["vel"][0] ** 2 + s["vel"][1] ** 2) ** 0.5 < STALL_V_THRESH_CMPS
        if moving_cmd and self_still:
            if run_start is None:
                run_start = r["t"]
        else:
            if run_start is not None:
                dur = r["t"] - run_start
                if dur >= STALL_MIN_S:
                    print(f"  {fmt_t(run_start)} .. {fmt_t(r['t'])}  ({dur:.2f}s)")
                run_start = None
    if run_start is not None:
        dur = recs[-1]["t"] - run_start
        if dur >= STALL_MIN_S:
            print(f"  {fmt_t(run_start)} .. end  ({dur:.2f}s, ongoing at end of log)")
    print()


def dump_around(recs, t_center, span):
    lo, hi = t_center - span, t_center + span
    window = [r for r in recs if lo <= r["t"] <= hi]
    if not window:
        print(f"No frames in [{lo:.3f}, {hi:.3f}]s.")
        return
    print(f"=== {len(window)} frame(s) in t=[{lo:.3f}, {hi:.3f}]s (around {t_center:.3f}s) ===\n")
    for r in window:
        s, o, b = r["self"], r["opp"], r["ball"]
        mot, plan, plan2, sent = r["motion"], r["plan"], r["plan2"], r["sent"]
        print(
            f"{fmt_t(r['t'])} {state_name(r['state']):10s} "
            f"self(v={s['valid']} l={s['lost']} pos={s['pos']} vel={s['vel']} hdg={s['heading']}) "
            f"ball(v={b['valid']} l={b['lost']} pos={b['pos']} vel={b['vel']}) "
            f"motion={mot} plan(stage={plan[0] if plan else None} aim={plan[1] if plan else None}) "
            f"sent={sent}"
        )
        if plan2 is not None:
            print(
                f"    plan2: push_dir={plan2['push_dir']} steer_to={plan2['steer_to']} "
                f"committed={plan2['committed']} dubins={plan2['dubins']}"
            )
        for name, blobkey in (("self", "blob_self"), ("opp", "blob_opp"), ("ball", "blob_ball")):
            if r[blobkey] is not None and r[name] is not None and r[name]["valid"] == 0:
                print(f"    [!] {blobkey} present but marked invalid: {r[blobkey]}")


def write_csv(recs, path):
    fields = ["t", "state",
              "self_valid", "self_lost", "self_x", "self_y", "self_vx", "self_vy", "self_hx", "self_hy",
              "opp_valid", "opp_lost", "opp_x", "opp_y", "opp_vx", "opp_vy",
              "ball_valid", "ball_lost", "ball_x", "ball_y", "ball_vx", "ball_vy",
              "cmd_v", "cmd_w", "stage_x", "stage_y", "aim_x", "aim_y", "sent_l", "sent_r",
              "push_dir_x", "push_dir_y", "steer_to_x", "steer_to_y", "committed", "dubins"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(fields)
        for r in recs:
            s, o, b = r["self"], r["opp"], r["ball"]
            mot = r["motion"] or (None, None)
            plan = r["plan"] or ((None, None), (None, None))
            sent = r["sent"] or (None, None)
            plan2 = r["plan2"] or {"push_dir": (None, None), "steer_to": (None, None), "committed": None, "dubins": None}
            w.writerow([
                r["t"], r["state"],
                s["valid"], s["lost"], s["pos"][0], s["pos"][1], s["vel"][0], s["vel"][1], s["heading"][0], s["heading"][1],
                o["valid"], o["lost"], o["pos"][0], o["pos"][1], o["vel"][0], o["vel"][1],
                b["valid"], b["lost"], b["pos"][0], b["pos"][1], b["vel"][0], b["vel"][1],
                mot[0], mot[1], plan[0][0], plan[0][1], plan[1][0], plan[1][1], sent[0], sent[1],
                plan2["push_dir"][0], plan2["push_dir"][1], plan2["steer_to"][0], plan2["steer_to"][1],
                plan2["committed"], plan2["dubins"],
            ])
    print(f"wrote {len(recs)} rows to {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logfile")
    ap.add_argument("--around", type=float, default=None, help="dump raw per-frame detail around this timestamp (seconds)")
    ap.add_argument("--span", type=float, default=2.0, help="+/- seconds around --around (default 2.0)")
    ap.add_argument("--csv", default=None, help="also write all parsed frames to this CSV path")
    args = ap.parse_args()

    recs = load(args.logfile)
    if args.csv:
        write_csv(recs, args.csv)
    if args.around is not None:
        dump_around(recs, args.around, args.span)
    else:
        summarize(recs)


if __name__ == "__main__":
    main()
