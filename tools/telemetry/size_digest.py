#!/usr/bin/env python3
"""Size digest: what object size (pros::Distance::get_object_size()) the
localizer's distance sensors read, by range, from an SLT log's "mcl.size", for
picking a size filter's range without reading the CSV. Standard library only.

    python size_digest.py SL000150.CSV [SL000151.CSV ...]
    python size_digest.py --selftest

Per sensor (the localizer's order; 96671H's devices.cpp: 0 front, 1 right,
2 back, 3 left), per range band: how many readings, and the size's 10th, 50th
and 90th percentiles, for every reading and split by whether the localizer's
map explains it ("mcl.beams": on map within 1.5in or 5% of the range, off map
past three times that or with nothing in range, the rest left out). Off the
field the map means little, so for a bench session hold each target still at
known ranges and read the "all" columns.

Size is about the same at any range for something that fills the beam (a wall)
and shrinks with range for something narrower than it (a Pin), so compare
bands, not one number. -1 (size unknown) is counted, not averaged.

Team 96671H - Hitmen
"""
import bisect
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import slt_read  # noqa: E402

MM_PER_IN = 25.4
NO_OBJECT_MM = 9999
BANDS_IN = ((0, 8), (8, 16), (16, 32), (32, 64), (64, 200))
MATCH_US = 5_000  # an mcl.beams row this close in time is the same update's


def _percentiles(values):
    """'p10/p50/p90' of values, or '-' for none."""
    if not values:
        return "-"
    ordered = sorted(values)

    def at(q):
        return ordered[min(len(ordered) - 1, int(q * (len(ordered) - 1) + 0.5))]

    return f"{at(0.1):.0f}/{at(0.5):.0f}/{at(0.9):.0f}"


def _map_fit(beams, i, t_us):
    """'on', 'off' or None: whether the map explained sensor i's reading at t_us."""
    if beams is None:
        return None
    ts = beams["t"]
    k = bisect.bisect_left(ts, t_us)
    best = None
    for j in (k - 1, k):
        if 0 <= j < len(ts) and abs(ts[j] - t_us) <= MATCH_US:
            if best is None or abs(ts[j] - t_us) < abs(ts[best] - t_us):
                best = j
    if best is None:
        return None
    measured = beams["m"][i][best]
    expected = beams["e"][i][best]
    if math.isnan(measured):
        return None
    if not math.isfinite(expected):
        return "off"
    tolerance = max(1.5, 0.05 * measured)
    error = abs(measured - expected)
    if error <= tolerance:
        return "on"
    return "off" if error > 3 * tolerance else None


def digest(log, name=""):
    """The digest's lines for one log."""
    sizes = log.get("mcl.size")
    title = name or log.meta.get("file", "log")
    if sizes is None or not sizes.rows:
        return [f"{title}: no mcl.size rows (logged from 2026-12 on)"]
    beam_channel = log.get("mcl.beams")
    beams = None
    if beam_channel is not None and beam_channel.rows:
        cols = beam_channel.columns
        beams = {"t": [t for t, _ in beam_channel.rows],
                 "m": [[v[cols.index(f"m{i}")] for _, v in beam_channel.rows] for i in range(4)],
                 "e": [[v[cols.index(f"e{i}")] for _, v in beam_channel.rows] for i in range(4)]}
    cols = sizes.columns
    lines = [f"{title}: {len(sizes.rows)} updates"
             + ("" if beams else " (no mcl.beams: no on/off map split)")]
    for i in range(4):
        if f"mm{i}" not in cols:
            continue
        mm_col, size_col = cols.index(f"mm{i}"), cols.index(f"s{i}")
        bands = [{"all": [], "on": [], "off": []} for _ in BANDS_IN]
        seen = unknown = 0
        for t_us, values in sizes.rows:
            mm, size = values[mm_col], values[size_col]
            if math.isnan(mm) or mm <= 0 or mm >= NO_OBJECT_MM:
                continue
            seen += 1
            if math.isnan(size) or size < 0:
                unknown += 1
                continue
            inches = mm / MM_PER_IN
            band = next((b for b, (lo, hi) in enumerate(BANDS_IN) if lo <= inches < hi), None)
            if band is None:
                continue
            bands[band]["all"].append(size)
            fit = _map_fit(beams, i, t_us)
            if fit:
                bands[band][fit].append(size)
        if not seen:
            lines.append(f"  sensor {i}: nothing seen")
            continue
        lines.append(f"  sensor {i}: {seen} readings, size unknown in {unknown}")
        for (lo, hi), band in zip(BANDS_IN, bands):
            if not band["all"]:
                continue
            on = f"{_percentiles(band['on'])} ({len(band['on'])})"
            off = f"{_percentiles(band['off'])} ({len(band['off'])})"
            lines.append(f"    {lo:>2}-{hi:<3}in n {len(band['all']):>4}  all "
                         f"{_percentiles(band['all']):<11}  on map {on:<18}  off map {off}")
    return lines


# --- Self-test ---------------------------------------------------------------------


def _synthetic():
    """Sensor 0 on a wall 20in off (size 120) that the map explains; sensor 1 on a Pin 10in off
    (size 40) the map doesn't have, its wall 30in off; sensor 2 sees nothing; sensor 3 can't tell
    the size."""
    out = ["#SLT,1", "#meta,file,SYNTH.CSV", "#chan,0,sys,events,0",
           "#chan,8,mcl.beams,samples,2,m0,e0,v0,m1,e1,v1,m2,e2,v2,m3,e3,v3",
           "#chan,12,mcl.size,samples,0,mm0,c0,s0,mm1,c1,s1,mm2,c2,s2,mm3,c3,s3"]
    for k in range(20):
        us = 1_000_000 + k * 50_000
        out.append(f"S,8,{us},20,20.2,0,10,30,0,nan,inf,0,50,50,0")
        out.append(f"S,12,{us + 1000},508,63,120,254,40,40,9999,0,-1,1270,63,-1")
    return "\n".join(out) + "\n"


def _selftest():
    lines = digest(slt_read.parse(_synthetic()))
    text = "\n".join(lines)
    slt_read._check(lines[0] == "SYNTH.CSV: 20 updates", lines[0])
    slt_read._check("  sensor 0: 20 readings, size unknown in 0" in lines, text)
    wall = next(line for line in lines if line.startswith("    16-32 ") and "120/120/120" in line)
    slt_read._check("on map 120/120/120 (20)" in wall and wall.endswith("off map - (0)"), wall)
    pin = next(line for line in lines if line.startswith("     8-16 "))
    slt_read._check("all 40/40/40" in pin and "off map 40/40/40 (20)" in pin, pin)
    slt_read._check("  sensor 2: nothing seen" in lines, text)
    slt_read._check("  sensor 3: 20 readings, size unknown in 20" in lines, text)
    slt_read._check(digest(slt_read.parse("#SLT,1\n"))[0].endswith("no mcl.size rows (logged from "
                                                                     "2026-12 on)"), "no channel")
    print("size_digest selftest: all checks passed")


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--selftest":
        _selftest()
    elif len(sys.argv) >= 2:
        for path in sys.argv[1:]:
            print("\n".join(digest(slt_read.read(path), os.path.basename(path))))
    else:
        print(__doc__)
        sys.exit(2)
