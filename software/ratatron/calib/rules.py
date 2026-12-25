"""The races' position rules on the robot's own recordings, no simulator: the
firmware's path.c and control.c (firmware/test/host/replay.c) read what the
robot read in its CAL RUN races recorded without them, and at each curve what
they would have changed is taken off what the side walls showed after it (a
curve that starts 1 mm later ends 1 mm farther out, 1 deg of heading is
~2.6 mm). --light: as if a venue's light added that many counts to every IR
reading; --walls: as if its walls reflected that many times as much as home's.
usage: ratatron rules [--light COUNTS] [--walls TIMES] [CSV ...]   (default: every race in software/calib_data/)"""
import collections
import glob
import math
import os
import re
import subprocess
import sys

from .. import paths
from . import analyze

HOST = os.path.join(paths.FIRMWARE, "test", "host")
# carry, wall ahead, drift, light
SWITCHES = (("every rule", 1, 1, 1, 1), ("no wall ahead", 1, 0, 1, 1), ("no carry", 0, 1, 1, 1),
            ("no drift", 1, 1, 0, 1), ("no light", 1, 1, 1, 0), ("none", 0, 0, 0, 0))
DARK = 22           # counts every sensor reads at home with nothing in front (17-27, always)
EXIT_MM = 147.0     # mm of lateral per radian of heading at a curve's end, as the sides read it (steer_config_t exit_lever_mm)

Curve = collections.namedtuple("Curve", "race number dir later before shift kept held after at")


def build():
    subprocess.run(["make", "-s", "-C", HOST, "build/replay"], check=True)


def convert(path, light=0, walls=1.0):
    """(header, the sensors' cubics, rows) for replay.c: the route and the curves' constants, then every ms the reference (mm,
    deg), the encoders' mm and the four IR's counts, in another light or on other walls. None if it has no curves or was
    recorded with the rules on."""
    rec = analyze.load(path)
    number = rec.number
    if rec.n < 10 or number("carry", "curve_long" in rec.meta) or number("front_curve_mm", 0.0):
        return None
    ref_f = [v / 10.0 for v in rec.data["ref_fwd"]]
    ref_r = [v / 100.0 for v in rec.data["ref_rot"]]
    fwd = [t / number("ticks_per_mm", 9.05) for t in analyze.average_ticks(rec)]
    on = [i for i in range(rec.n) if analyze.motor_on(rec, i)]
    end = min(on[-1], next(i for i in range(rec.n) if ref_f[i] >= max(ref_f) - 0.05))
    chain = 400.0 if os.path.basename(path) >= "2026-11-17" else 480.0     # from then to 12-25, the speed limit of 3 curves in a row or more
    v = min(number("curve", 480.0), number("fast", 900.0), number("curve_vmax", 480.0))
    pre, post = number("curve_pre", 4.5), number("curve_post", 4.5)
    curves = analyze.run_curves(ref_f[:end + 1], ref_r[:end + 1],
                                analyze.curve_encoder_angle(rec, min(v, chain)), number("curve_len", 140.0))
    if not curves:
        return None
    route, edge = "", analyze.CELL_MM / 2
    for a, b, d in curves:
        route += "0" * round((a - pre - edge) / analyze.CELL_MM) + ("R" if d > 0 else "L")
        edge = b + post
    route += "0" * max(1, round((max(ref_f) - edge) / analyze.CELL_MM + 0.5))
    pre_slip, v0 = number("curve_pre_slip", 0.0), number("curve_pre_v0", 300.0)      # until 12-23 a fast curve started later
    if re.search("[RL]{3}", route):
        v = min(v, chain)       # (no race mixed these with other curves)
    later = pre_slip * max(v * v - v0 * v0, 0.0) / (480.0 ** 2 - v0 * v0)
    header = "%s %.0f %.2f %.2f %.5f 8.0 0.6" % (route, v, number("curve_angle", 90.0), number("curve_slip", 0.0), later)
    cubics = " ".join(c.strip().rstrip("fF") for s in ("fl", "fr", "sl", "sr") for c in rec.meta["ir_cal_" + s].split(","))
    ir = [[min(x, DARK) + max(x - DARK, 0) * walls + light for x in rec.data["raw_" + s]] for s in ("fl", "fr", "sl", "sr")]
    rows, base = [], fwd[on[0]] - ref_f[on[0]]
    for i in range(on[0], end):
        for ms in range(int(rec.period)):
            f = ms / rec.period
            rows.append("%.3f %.3f %.3f %.0f %.0f %.0f %.0f" % (
                *(s[i] + (s[i + 1] - s[i]) * f - o for s, o in ((ref_f, 0.0), (ref_r, 0.0), (fwd, base))),
                *(s[i] for s in ir)))
    return header, cubics, "\n".join(rows), later


def replay(races, *switches):
    """Every curve of `races` ({name: convert()}) with these switches; the light and the front pair's error, learnt over each day."""
    out, day, learnt = [], "", "0 0 0"
    for name, (header, cubics, rows, later) in races.items():
        day, learnt = name[:10], learnt if name[:10] == day else "0 0 0"
        text = "%s %d %d %d %d %s\n%s\n%s\n" % (header, *switches, learnt, cubics, rows)
        run = subprocess.run([os.path.join(HOST, "build", "replay")], input=text, capture_output=True, text=True, check=True)
        *curves, last = run.stdout.splitlines()
        learnt = last.replace("learnt ", "")
        out += [Curve(name, int(n), int(d), later, *map(float, rest)) for n, d, *rest in map(str.split, curves)]
    return out


def left_off(c):
    """mm off the line after a curve had the rules driven it, its later start taken off too."""
    return c.after + c.dir * (c.shift - c.later) - math.radians(c.kept - c.held) * (EXIT_MM + c.at)


def rms(values):
    values = list(values)
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else float("nan")


def usable(c):
    return abs(c.after) < 24.9 and abs(c.held) < 6.0        # past the centring's clamp, or a robot already crooked: no


def table(files, light=0, walls=1.0):
    """{switches' name: every usable curve of the races in `files` with them}, in another light or on other walls. Where each
    curve ended is what the walls showed, as it was read."""
    races = {os.path.basename(f): c for f, c in ((f, convert(f)) for f in files) if c}
    seen = {c[:2]: c for c in replay(races, *SWITCHES[-1][1:]) if usable(c)}
    if light or walls != 1.0:
        races = {os.path.basename(f): c for f, c in ((f, convert(f, light, walls)) for f in files) if c}
    return {name: [c._replace(held=seen[c[:2]].held, after=seen[c[:2]].after, at=seen[c[:2]].at)
                   for c in replay(races, *how) if c[:2] in seen] for name, *how in SWITCHES}


def main(argv):
    if argv and argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    light, walls = 0, 1.0
    while len(argv) > 1 and argv[0] in ("--light", "--walls"):
        if argv[0] == "--light":
            light = int(argv[1])
        else:
            walls = float(argv[1])
        argv = argv[2:]
    build()
    curves = table(argv or sorted(glob.glob(os.path.join(paths.SOFTWARE, "calib_data", "*_run.csv"))), light, walls)
    races = {c.race for c in curves["none"]}
    if not races:
        sys.exit("!! no race with curves recorded without the rules")
    days = [""] + sorted({n[:10] for n in races})
    print("mm off the line after a curve, rms (curves over 15 mm); %d races, %d curves%s%s"
          % (len(races), len(curves["none"]), ", %d counts of light added" % light if light else "",
             ", walls that reflect %g times as much" % walls if walls != 1.0 else ""))
    print("%-16s" % "" + "".join("%18s" % (d or "all") for d in days))
    for name, value in [("as recorded", lambda c: c.after)] + [(n, left_off) for n, *_ in SWITCHES]:
        row = [[value(c) for c in curves.get(name, curves["none"]) if c.race.startswith(d)] for d in days]
        print("%-16s" % name + "".join("%12.1f (%3d)" % (rms(v), sum(abs(x) > 15 for x in v)) for v in row))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
