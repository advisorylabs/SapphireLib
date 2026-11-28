#!/usr/bin/env python3
"""Motion digest: an SLT log's drivetrain motions in a few lines each, for tuning
how the drive moves and stops without reading the CSV. Standard library only.

    python motion_digest.py SL000042.CSV [SL000043.CSV ...]
    python motion_digest.py --selftest

For each motion (slt_read.motions()): how it ended; its top speed and its speed
when it ended (odometry's raw pose, along the robot's heading); the hardest
deceleration around its end, from odometry and from the IMU's forward axis, in
g; the biggest tilt (pitch or roll, from its level just before the motion,
through 0.6 s after the end: a wheelie) and the fastest tilt rate; chatter in
the commanded volts ("chassis"): the RMS of their tick-to-tick second
difference, and how many times a jump of over 0.25 V reversed; the overshoot of
a driveDistance()/turnToHeading(); and a followTrajectory()'s worst tracking
errors ("traj").

The IMU is in its own axes, however it's mounted: gravity's axis is the one
that reads about 1 g, and the forward axis is the level one whose reading
follows odometry's acceleration (its correlation, r, is printed).

Team 96671H - Hitmen
"""
import bisect
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import slt_read  # noqa: E402

G_IN_PER_S2 = 386.09
TAIL_S = 0.6          # after a motion's end, for the stop and any wheelie
STOP_WINDOW_S = 0.4   # before a motion's end, where its stop starts
JUMP_V = 0.25         # a tick-to-tick volts change that counts toward reversals
AXES = "xyz"


class Series:
    """A channel's columns as plain lists, time in seconds."""

    def __init__(self, channel, names):
        self.t = [t / 1e6 for t, _ in channel.rows]
        self.cols = {n: [v[channel.columns.index(n)] for _, v in channel.rows] for n in names}

    def span(self, t0, t1):
        """Index range of the rows in [t0, t1]."""
        return bisect.bisect_left(self.t, t0), bisect.bisect_right(self.t, t1)

    def at(self, name, t):
        """name's value at t, linearly interpolated; None outside the rows."""
        ts, vs = self.t, self.cols[name]
        i = bisect.bisect_left(ts, t)
        if i == 0 or i >= len(ts):
            return vs[i] if i < len(ts) and ts[i] == t else None
        t0, t1 = ts[i - 1], ts[i]
        return vs[i - 1] + (vs[i] - vs[i - 1]) * (t - t0) / (t1 - t0) if t1 > t0 else vs[i]


def _finite(values):
    return [v for v in values if v is not None and math.isfinite(v)]


def _central(ts, vs, k):
    """Central differences over +-k rows: [(t, dv/dt)]."""
    out = []
    for i in range(k, len(ts) - k):
        dt = ts[i + k] - ts[i - k]
        if dt > 0 and math.isfinite(vs[i + k]) and math.isfinite(vs[i - k]):
            out.append((ts[i], (vs[i + k] - vs[i - k]) / dt))
    return out


def kinematics(log):
    """Forward speed (in/s) and acceleration (in/s^2) from the odometry pose, as Series-like
    (t, v, a) lists, or None without an odom channel. The raw pose, when there is one: the
    localizer's correction moves the corrected pose without the robot moving."""
    odom = log.get("odom")
    if odom is None or len(odom.rows) < 10:
        return None
    xs, ys = ("raw_x", "raw_y") if "raw_x" in odom.columns else ("x", "y")
    s = Series(odom, [xs, ys, "heading"])
    t, x, y, h = s.t, s.cols[xs], s.cols[ys], s.cols["heading"]
    k = 2  # +-20 ms at 100 Hz
    tv, v = [], []
    for i in range(k, len(t) - k):
        dt = t[i + k] - t[i - k]
        if dt <= 0:
            continue
        rad = math.radians(h[i])
        # heading 0 is +y, clockwise positive (odometry_math.cpp)
        tv.append(t[i])
        v.append(((x[i + k] - x[i - k]) * math.sin(rad) + (y[i + k] - y[i - k]) * math.cos(rad)) /
                 dt)
    acc = _central(tv, v, 3)
    return tv, v, [a for _, a in acc], [ta for ta, _ in acc]


def _interp(ts, vs, t):
    i = bisect.bisect_left(ts, t)
    if i == 0 or i >= len(ts):
        return None
    t0, t1 = ts[i - 1], ts[i]
    return vs[i - 1] + (vs[i] - vs[i - 1]) * (t - t0) / (t1 - t0) if t1 > t0 else vs[i]


def _pearson(a, b):
    if len(a) < 20:
        return 0.0
    ma, mb = statistics.fmean(a), statistics.fmean(b)
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((y - mb) ** 2 for y in b))
    if sa == 0 or sb == 0:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)


class ImuAxes:
    """Which of the IMU's axes is vertical and which is forward, from the data."""

    def __init__(self, imu, kin):
        self.imu = imu
        means = {c: statistics.fmean(_finite(imu.cols["a" + c]) or [0.0]) for c in AXES}
        self.up = max(AXES, key=lambda c: abs(means[c]))
        self.up_g = means[self.up]
        self.level = [c for c in AXES if c != self.up]
        self.forward, self.sign, self.r = None, 1.0, 0.0
        if kin is None:
            return
        _, _, acc, tacc = kin
        if len(acc) < 20 or statistics.pstdev(acc) < 10.0:
            return  # hardly moved: nothing to tell the axes apart by
        best = None
        for c in self.level:
            pairs = []
            for t, a in zip(imu.t, imu.cols["a" + c]):
                odom_a = _interp(tacc, acc, t)
                if odom_a is not None and math.isfinite(a):
                    pairs.append((a, odom_a))
            r = _pearson([p[0] for p in pairs], [p[1] for p in pairs])
            if best is None or abs(r) > abs(best[1]):
                best = (c, r)
        if best is not None and abs(best[1]) >= 0.3:
            self.forward, self.r = best
            self.sign = 1.0 if best[1] > 0 else -1.0

    def describe(self):
        text = f"gravity on {self.up} ({self.up_g:+.2f} g)"
        if self.forward is None:
            return text + ", forward axis unknown (too little driving to tell)"
        return text + f", forward = {'+' if self.sign > 0 else '-'}{self.forward} (r={self.r:.2f})"


def _earliest(pair):
    """max() key for (value, t) pairs: the biggest value, the first time it's reached."""
    return pair[0], -pair[1]


def _wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def _chatter(values):
    """(RMS of the second difference, reversals of jumps over JUMP_V)."""
    v = _finite(values)
    if len(v) < 3:
        return None
    d2 = [v[i + 1] - 2 * v[i] + v[i - 1] for i in range(1, len(v) - 1)]
    jumps = [b - a for a, b in zip(v, v[1:]) if abs(b - a) > JUMP_V]
    reversals = sum(1 for a, b in zip(jumps, jumps[1:]) if (a > 0) != (b > 0))
    return math.sqrt(statistics.fmean(x * x for x in d2)), reversals


def _overshoot(log, motion):
    """(overshoot, zero crossings) of the PID that drives this kind of motion, or None."""
    name = {"driveDistance": "drive", "turnToHeading": "turn"}.get(motion.kind)
    channel = log.get(name) if name else None
    if channel is None:
        return None
    err = [v[channel.columns.index("err")] for _, v in motion.rows(channel)]
    err = _finite(err)
    if not err:
        return None
    first = next((e for e in err if abs(e) > 0.05), None)
    if first is None:
        return 0.0, 0
    sign = 1.0 if first > 0 else -1.0
    over = max(0.0, max(-e * sign for e in err))
    signs = [e > 0 for e in err if abs(e) > 0.05]
    return over, sum(1 for a, b in zip(signs, signs[1:]) if a != b)


def _tracking(traj, pose, start, end):
    """A followTrajectory()'s worst errors against its reference ("traj"): lag (behind the plan,
    as the follower measured it), cross-track and heading against the pose nearest each row (the
    corrected pose, which the follower steers by), and how long the plan paused for the robot."""
    t0, t1 = traj.span(start, end)
    if t1 <= t0:
        return None
    c = traj.cols
    lag = max((abs(x) for x in _finite(c["lag"][t0:t1])), default=0.0)
    cross = heading = 0.0
    for i in range(t0, t1):
        j = min(bisect.bisect_left(pose.t, traj.t[i]), len(pose.t) - 1)
        rad = math.radians(c["ref_hdg"][i])
        dx, dy = c["ref_x"][i] - pose.cols["x"][j], c["ref_y"][i] - pose.cols["y"][j]
        # the reference's offset to the robot's right, across the path's direction
        cross = max(cross, abs(dx * math.cos(rad) - dy * math.sin(rad)))
        heading = max(heading, abs(_wrap180(c["ref_hdg"][i] - pose.cols["heading"][j])))
    paused = sum(1 for x in c["paused"][t0:t1] if x) * 0.01
    return (f"track lag {lag:.2f} cross {cross:.2f} in, hdg {heading:.1f} deg, paused "
            f"{paused:.2f}s")


def digest(log, name=""):
    """The digest's lines for one Log."""
    lines = []
    rec = next((m.split(",", 1)[1] for _, tag, m in log.events
                if tag == "rec" and m.startswith("start,")), "?")
    autons = [m.split(",", 1)[1] for _, tag, m in log.events
              if tag == "auton" and m.startswith("start,")]
    span = (log.last_us - min((t for t, _, _ in log.events), default=log.last_us)) / 1e6
    head = f"{name or log.meta.get('file', '?')} ({log.meta.get('robot', '?')}), rec={rec}"
    if autons:
        head += ", auton " + " + ".join(f'"{a}"' for a in autons)
    head += f", {span:.1f} s"
    batt = log.get("batt")
    if batt is not None and batt.rows:
        volts = _finite(v[batt.columns.index("volts")] for _, v in batt.rows)
        if volts:
            head += f", batt {max(volts):.2f} V, min {min(volts):.2f} V"
    drops = {c.name: sum(c.dropped) for c in log.channels.values() if sum(c.dropped)}
    head += ", drops " + (", ".join(f"{k} {v}" for k, v in drops.items()) if drops else "0")
    lines.append(head)

    kin = kinematics(log)
    imu_channel = log.get("imu")
    imu = None
    axes = None
    if imu_channel is not None and len(imu_channel.rows) >= 10:
        imu = Series(imu_channel, imu_channel.columns)
        axes = ImuAxes(imu, kin)
        lines.append("  imu: " + axes.describe())
    else:
        lines.append("  imu: not in this log")
    chassis = log.get("chassis")
    volts = Series(chassis, ["fwd_v", "turn_v"]) if chassis is not None else None
    traj = log.get("traj")
    traj_s = Series(traj, traj.columns) if traj is not None and traj.rows else None
    odom = log.get("odom")
    pose = Series(odom, ["x", "y", "heading"]) if odom is not None and odom.rows else None

    moves = slt_read.motions(log)
    if not moves:
        lines.append("  no motions")
    for n, m in enumerate(moves, 1):
        start, end = m.start_us / 1e6, m.stop_us / 1e6
        # the next motion to start once this one stops: a chained one leaves no stop to see
        following = next((o.start_us / 1e6 for o in moves[n:] if o.start_us >= m.stop_us), None)
        tail_end = end + TAIL_S if following is None else min(end + TAIL_S, following)
        params = " ".join(f"{k}={v}" for k, v in m.params.items()
                          if k in ("target_in", "target_deg", "x", "y", "length_in", "law"))
        outcome = (f"{m.reason} {m.ms} ms err {m.error}" if m.ended else "cut short")
        parts = [f"  {n:2} {start:7.2f}s {m.kind}{' ' + params if params else ''}: {outcome}"]

        if kin is not None:
            tv, v, acc, tacc = kin
            i0, i1 = bisect.bisect_left(tv, start), bisect.bisect_right(tv, end)
            if i1 > i0:
                vmax = max(abs(x) for x in v[i0:i1])
                vend = _interp(tv, v, end)
                lead = [x for t, x in zip(tv, v) if end - 0.3 <= t <= end]
                way = statistics.fmean(lead) if lead else 0.0
                text = f"v max {vmax:.1f} end {abs(vend or 0.0):.1f} in/s"
                if abs(way) > 2.0:  # it was driving, not turning on the spot, into the end
                    s = 1.0 if way > 0 else -1.0
                    j0 = bisect.bisect_left(tacc, end - STOP_WINDOW_S)
                    j1 = bisect.bisect_right(tacc, tail_end)
                    if j1 > j0:
                        decel = [(-a * s, t) for t, a in zip(tacc[j0:j1], acc[j0:j1])]
                        d, td = max(decel, key=_earliest)
                        text += f" | decel {d / G_IN_PER_S2:.2f} g odom at end{td - end:+.2f}s"
                    if axes is not None and axes.forward is not None:
                        k0, k1 = imu.span(end - STOP_WINDOW_S, tail_end)
                        col = imu.cols["a" + axes.forward]
                        r0, r1 = imu.span(start - 0.2, start)
                        base = statistics.median(_finite(col[r0:r1]) or [0.0])
                        g = [(-(col[i] - base) * axes.sign * s, imu.t[i]) for i in range(k0, k1)
                             if math.isfinite(col[i])]
                        if g:
                            gd, tg = max(g, key=_earliest)
                            text += f", {gd:.2f} g imu at end{tg - end:+.2f}s"
                parts.append(text)

        if imu is not None:
            b0, b1 = imu.span(start - 0.2, start)
            w0, w1 = imu.span(start, tail_end)
            best = None
            for ang in ("pitch", "roll"):
                col = imu.cols[ang]
                base = _finite(col[b0:b1]) or _finite(col[w0:w0 + 3])
                if not base:
                    continue
                b = statistics.median(base)
                for i in range(w0, w1):
                    if math.isfinite(col[i]):
                        d = abs(_wrap180(col[i] - b))
                        if best is None or d > best[0]:
                            best = (d, ang, imu.t[i])
            rates = [(abs(imu.cols["g" + c][i]), c) for c in axes.level for i in range(w0, w1)
                     if math.isfinite(imu.cols["g" + c][i])]
            if best is not None:
                text = f"tilt {best[1]} {best[0]:.1f} deg at end{best[2] - end:+.2f}s"
                if rates:
                    r, c = max(rates)
                    text += f", rate {r:.0f} deg/s on g{c}"
                parts.append(text)

        if volts is not None:
            c0, c1 = volts.span(start, end)
            fwd = _chatter(volts.cols["fwd_v"][c0:c1])
            turn = _chatter(volts.cols["turn_v"][c0:c1])
            if fwd and turn:
                parts.append(f"chatter fwd {fwd[0]:.2f} V {fwd[1]} rev, turn {turn[0]:.2f} V "
                             f"{turn[1]} rev")

        over = _overshoot(log, m)
        if over is not None:
            unit = "deg" if m.kind == "turnToHeading" else "in"
            parts.append(f"overshoot {over[0]:.2f} {unit}, crossed {over[1]}x")

        if traj_s is not None and pose is not None and m.kind == "followTrajectory":
            text = _tracking(traj_s, pose, start, end)
            if text:
                parts.append(text)
        lines.append(" | ".join(parts))
    return lines


# --- Self-test ---------------------------------------------------------------------


def _synthetic():
    """A drive along +y, short of 24 in, that stops hard (2 g, from 48 in/s) and rocks up 3
    degrees on the IMU's pitch; the IMU's forward is -x. The volts step down at the stop and
    chatter from just after it."""
    out = ["#SLT,1", "#meta,file,SYNTH.CSV", "#meta,robot,96671H",
           "#chan,0,sys,events,0", "#chan,1,events,events,0",
           "#chan,2,drive,pid,4,target,meas,err,p,i,d,u_raw,out,dt,flags",
           "#chan,4,odom,samples,4,x,y,heading,raw_x,raw_y",
           "#chan,5,chassis,samples,3,fwd_v,strafe_v,turn_v",
           "#chan,6,imu,samples,3,ax,ay,az,gx,gy,gz,pitch,roll",
           "E,0,rec,start,routine", "E,10000,auton,start,Tuning Test",
           "E,100000,motion,start,driveDistance,target_in=24.000,threshold=0.500"]
    stop = 76  # the tick the stop starts: 40 ticks speeding up from tick 10, 26 cruising
    y = v = 0.0
    for i in range(220):
        if i < 10:
            a = 0.0                                       # at rest, before the motion
        elif i < 50:
            a = 120.0                                     # speeding up to 48 in/s
        elif i < stop:
            a = 0.0
        else:
            a = -2.0 * G_IN_PER_S2 if v > 0 else 0.0      # 7 ticks to a standstill
        v = max(0.0, v + a * 0.01)
        y += v * 0.01
        t = i / 100
        us = i * 10_000
        out.append(f"S,4,{us},0,{y:.4f},0,0,{y:.4f}")
        chatter = (0.8 if i % 2 else -0.8) if i > 85 else 0.0
        out.append(f"S,5,{us},{(6.0 if 10 <= i < stop else 0.0) + chatter:.3f},0,0")
        tilt = 3.0 * math.exp(-((t - 0.9) / 0.04) ** 2)
        out.append(f"S,6,{us},{-a / G_IN_PER_S2:.4f},0.0000,1.0000,0,{tilt * 10:.2f},0,"
                   f"{tilt:.3f},0.000")
        if i >= 10:
            out.append(f"S,2,{us},24,{y:.3f},{24.0 - y:.3f},0,0,0,0,0,0.01,0")
    out.append("E,1000000,motion,end,driveDistance,reason=settled,error=0.421,ms=900")
    out.append("E,1100000,auton,end,Tuning Test")
    return "\n".join(out) + "\n"


def _selftest():
    log = slt_read.parse(_synthetic())
    kin = kinematics(log)
    imu = Series(log["imu"], log["imu"].columns)
    axes = ImuAxes(imu, kin)
    slt_read._check(axes.up == "z" and axes.forward == "x" and axes.sign < 0,
                    f"imu axes: {axes.describe()}")
    lines = digest(log)
    text = "\n".join(lines)
    slt_read._check('rec=routine, auton "Tuning Test"' in lines[0], lines[0])
    motion = lines[2]
    slt_read._check(" driveDistance target_in=24.0: settled 900 ms err 0.421" in motion, motion)
    slt_read._check("v max 48.0 end 0.0 in/s" in motion, motion)
    # odometry's derivative smooths the 2 g stop over its window; the IMU sees all of it
    slt_read._check("2.00 g imu at end-0.24s" in motion, motion)
    slt_read._check("tilt pitch 3.0 deg at end-0.10s" in motion, motion)
    slt_read._check("rate 30 deg/s on gy" in motion, motion)
    fwd = motion.split("chatter fwd ")[1]
    slt_read._check(float(fwd.split(" V")[0]) > 1.0 and " 14 rev," in fwd, motion)
    slt_read._check("turn 0.00 V 0 rev" in motion, motion)
    slt_read._check("overshoot 0.00 in, crossed 0x" in motion, motion)
    odom_g = float(motion.split("decel ")[1].split(" g")[0])
    slt_read._check(0.8 < odom_g < 2.1, f"odom decel {odom_g}")
    slt_read._check(len(lines) == 3, text)

    # A followTrajectory() whose reference runs 1 in to the robot's right and 2 degrees clockwise
    # of it, heading 90 (along +x), and pauses for it 3 ticks
    rows = ["#SLT,1", "#chan,0,sys,events,0", "#chan,1,events,events,0",
            "#chan,4,odom,samples,4,x,y,heading,raw_x,raw_y",
            "#chan,7,traj,samples,3,ref_t,ref_x,ref_y,ref_hdg,ref_vf,ref_vs,ref_w,ff_f,ff_s,ff_t,"
            "lag,paused,sec",
            "E,0,motion,start,followTrajectory,length_in=10.000,law=ramsete"]
    for i in range(50):
        us, x = i * 10_000, i * 0.2
        rows.append(f"S,4,{us},{x:.3f},0,90,{x:.3f},0")
        rows.append(f"S,7,{us},{i / 100},{x:.3f},-1,92,20,0,0,3,0,0,{0.01 * i:.2f},"
                    f"{1 if i < 3 else 0},0")
    rows.append("E,490000,motion,end,followTrajectory,reason=settled,error=0.100,ms=490")
    track = digest(slt_read.parse("\n".join(rows) + "\n"))[2]
    slt_read._check("track lag 0.49 cross 1.00 in, hdg 2.0 deg, paused 0.03s" in track, track)
    slt_read._check("followTrajectory length_in=10.0 law=ramsete: settled" in track, track)
    print("motion_digest selftest: all checks passed")


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--selftest":
        _selftest()
    elif len(sys.argv) >= 2:
        for path in sys.argv[1:]:
            print("\n".join(digest(slt_read.read(path), os.path.basename(path))))
    else:
        print(__doc__)
        sys.exit(2)
