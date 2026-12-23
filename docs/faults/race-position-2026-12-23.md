# Where a race loses its position (2026-12-23)

Why the races of 11-17 ran 10-30 mm off the line on a staircase the simulator
drove within 5 mm, found in the recordings of the real races, and the rules
the firmware follows since. Three kinds of numbers, kept apart: measured on
the robot (section 1), its recordings read again by the new firmware (3) and
simulated (4). Nothing here has run on the robot yet (7).

Signs: lateral > 0 is left of the line, late > 0 a curve that starts after the
place it should.

## 1. What the recordings show

Every `CAL RUN` of a race, 09-26 to 11-17 (57 races, ~220 curves). The side
walls give the lateral error before and after each curve, and the wall ahead,
in the curve's own cell, how far along the track the robot really is.
`ratatron calib` prints both for every curve since 12-23.

1. **A lateral error becomes an along-track one.** After a curve's 90 deg, what
   was left or right of the line is behind or ahead on it, and the encoders do
   not know: slope 1.15, r 0.91 (181 curves). The next curve starts that much
   early or late and gives it back as a lateral error, so in a chain the error
   comes and goes every two curves and never leaves.
2. **The encoders lose along the track too** (the run-up's slip, the hand that
   placed the robot): the wall ahead of a curve puts it 14.6 mm rms from where
   the path had it, and that is the lateral error after the curve (slope 0.98).
3. **The encoders' heading drifts from curve to curve.** The heading that runs
   parallel to the walls was -0.7 deg (sd 1.7) on the first straight and -2.4
   (sd 3.1, from -9.8 to +6.0) on the last, 4-6 curves later. The curves kept
   at most 2 deg of the centring's offset, counted from 0, so the rest, which
   was real, was thrown away at every one of them, 1.4-1.8 mm off per degree.
4. **A later start did not make up for a slip.** `CURVE_PRE_SLIP_MM` 7 made the
   fast curves start up to 7 mm later; they end that much farther outside (0.94
   mm per mm, 215 curves). It had been fitted to a staircase's last straight,
   where it hid 1 and 3.

The near miss of 11-17 (race 2.5, `ACCEL` 3000, layout E, recording 22:02),
where they add up:

| curve | lateral before | after | started late by the wall ahead |
|---|---|---|---|
| 1 R | -0.4 mm | -1.5 | +10.1 mm |
| 2 R | -1.5 | -10.8 | +4.3 |
| 3 L | -10.8 | -25.0 | no wall |
| 4 R | -25.0 | -26.1 | -18.6 |
| 5 L | -26.1 | -33.2 | +12.4 |
| 6 L | -33.2 | +21.6 | -39.9 |

## 2. The rules

They change what the robot does with what it already reads: no new offset, no
use of posts or wall edges. Each has a switch, to compare on the robot without
reflashing.

| Rule | Where | Off |
|---|---|---|
| The lateral error before a curve is carried past it: what follows comes that much later or sooner | `path_carry()` | `TUNE CARRY 0` |
| The wall ahead in a curve's cell says where that curve starts (up to 40 mm from the path's place) | `path_front()` | `TUNE FRONT_CURVE 0` |
| A curve goes parallel to the walls, not with the correction it had under way. That heading is learnt from curve to curve (a Kalman filter of one value: what each corridor shows, trusted by the mm of wall read, and how far off the line each curve ends) | `steer_keep()` | `TUNE STEER_DRIFT 0` |
| It gets there at the rate the centring turns, not at once: 15 deg in one step read as `SLIPPED` | `steer_hold()` | - |
| Curves do not start later for their speed | `CURVE_PRE_SLIP_MM` 0 | `TUNE CURVE_PRE_SLIP 7` |

The numbers behind their constants: `docs/measurements.md`.

## 3. On the robot's recordings, no simulator

`ratatron rules` feeds each recorded race, a millisecond at a time, to the
firmware's own `path.c` and `control.c`, and takes what they would have changed
at each curve off what the side walls showed after it. Lateral error after a
curve, mm rms (curves over 15 mm):

| | all, 215 curves | 09-26, 103 | 09-27, 73 | 11-17, 39 |
|---|---|---|---|---|
| as recorded | 11.3 (43) | 11.0 (20) | 11.7 (17) | 11.1 (6) |
| every rule | 5.6 (3) | 5.3 (1) | 6.2 (2) | 5.3 (0) |
| without the wall ahead | 7.8 (8) | 7.9 (5) | 8.6 (3) | 5.9 (0) |
| without the carry | 7.5 (12) | 7.6 (5) | 7.8 (6) | 6.6 (1) |
| without the heading's drift | 7.2 (6) | 6.6 (2) | 7.9 (3) | 7.7 (1) |

It is arithmetic, not a run: it takes 1 mm of start for 1 mm of lateral and 1
deg of heading for ~2.6 mm, which is what the same recordings show, and the
rules' effect on the curves that follow is not in it. What is left (4.5-5.4 mm)
is each curve's own scatter. A host test keeps it there
(`software/tests/test_rules.py`).

## 4. In simulation

A race in ratasim takes a minute, too long for thousands, so the comparison uses
a fast simulator: the whole firmware on ratasim's simulated chip, the motors of
`control_sim.c` and ray-traced IR, 0.1 s a race. A crash is the hull 5 mm into a
wall. Its robots are not perfect:

- from the robot: curves that turn 2 deg less than asked at 480 and end 2.5 mm
  inside, the centred IR readings, the front pair short past 150 mm, the IR's
  delays, the motors and their stiction;
- assumed: each curve's own scatter (1 deg and 4 mm, sd), 0.7 deg (sd) between
  robots, walls 1.5 mm off, the start placed by hand. No dirt, no bumps.

**Does it look like the robot?** The old firmware on layout E, against 11-17:

| | simulated, 24 robots | the robot |
|---|---|---|
| race 2.4 to the goal | 4.16 s | 4.16 s |
| race 2.6 to the goal, `ACCEL` 2000 | 3.45 s | 3.43 s |
| lateral after a curve, rms | 8.8 mm | 7.4 mm (2 races, `ACCEL` 2000) |
| the same, a run-up that slips 5 deg | 16.0 mm | 17.0 mm (3 races, 3000) |

With the rules it says 6.1 and 6.4 mm there; the recordings, 5.3 to 5.6.

**526 real mazes**, 3 robots each:

| Race | Firmware | reaches the goal | and back | lateral at the cell edges, rms | time, paired |
|---|---|---|---|---|---|
| 2.4 | develop | 80.6 % | 65.8 % | 6.6 mm | |
| | this | 99.4 % | 98.7 % | 3.8 mm | -1.2 % |
| 2.5 | develop | 77.1 % | 62.7 % | 6.8 mm | |
| | this | 99.9 % | 98.9 % | 4.1 mm | -2.0 % |
| 2.6 | develop | 77.5 % | 63.6 % | 6.9 mm | |
| | this | 99.4 % | 98.8 % | 4.3 mm | -2.2 % |
| | this, `CURVE_CHAIN 480` | 99.1 % | 98.5 % | 4.5 mm | -6.4 % |

Read the difference, not the percentage: the real robot has only run routes of 9
cells.

**Other robots**, 107 mazes, races 2.4 and 2.6, three robots each, there and
back:

| Robots | develop | this |
|---|---|---|
| as above | 63.1 % | 97.8 % |
| curves turning 1 / 3 deg less than asked | 59.0 / 59.0 | 99.1 / 98.0 |
| each curve's own angle, sd 2 deg | 28.2 | 94.5 |
| each curve displaced 0 / 8 mm, sd | 67.6 / 44.1 | 98.9 / 93.6 |
| curves ending 0 / 7 mm inside at 480 | 60.4 / 67.4 | 98.1 / 98.0 |
| front pair 5 mm short / long | 63.1 / 63.1 | 97.8 / 97.8 |
| front pair bending more / less past 150 mm | 63.1 / 63.1 | 98.3 / 98.3 |
| heading lost in the run-up, +3 / -6 deg | 47.5 / 17.0 | 98.1 / 96.7 |
| started 15 mm behind / ahead | 59.8 / 63.1 | 98.3 / 98.0 |
| turns in place that miss by 1.5 deg, sd (526 mazes) | 58.6 | 98.7 |
| battery at 85 % | 60.9 | 98.6 |
| walls 3 mm off | 61.8 | 98.0 |
| walls 5 / 7 mm off | 54.7 / 53.0 | 98.1 / 97.8 |
| every random error of this list doubled at once | 16.0 | 83.5 |
| the floor turns it at random (joints), sd 2 deg every 720 mm | 28.0 | 95.2 |
| the same, 4 deg / 3 deg every 360 mm | 8.9 / 6.7 | 84.0 / 84.6 |

**ratasim** (MuJoCo, the front pair as the robot's, races 2.4 to 2.6 one after
the other, each maze until its first failure). Failed on the way to the goal +
on the way back:

| | develop | this | time to the goal, 2.4 / 2.5 / 2.6 |
|---|---|---|---|
| 523 mazes | 10 + 4 of 1557 | 0 + 4 of 1567 | -1.7 / -2.8 / -2.9 % |
| 105, wheels that slip more (`--slip 6`) | 6 + 1 of 304 | 2 + 1 of 313 | -1.8 / -2.8 / -3.0 % |

## 5. Tried and dropped

- Where the walls end on a straight: going parallel to them, as the curves do,
  or finishing the correction by dead reckoning, 17 to 30 failed searches of
  1052 against 10 holding the heading it had. The same with what the walls said
  weighed by how far they read: 5 of 526 against 2, the races equal (98.0 and
  98.1 % there and back). In the short gaps, the usual ones, the correction under
  way is worth keeping.
- The corridor's heading from its last mm instead of all of it (the robot turns
  as it speeds up, at the start): on the recordings 5.8 mm with the last 200, 6.1
  with 100, against 5.6.
- Taking off the turn at the goal what the walls say the robot is turned there
  (0.8 deg sd, known within 0.5), or only aligning in a route's last cell: the
  same ways back (98.6 to 98.9 %, against 98.3 to 98.8 %).
- A larger doubt about the first heading (the robot is placed by hand): 5.62 to
  5.55 mm on the recordings, not worth a constant.
- `RACE_ACCEL` 3000 out of the curves, 2000 only from rest: the heading drifts
  there too (`docs/measurements.md`).
- Taking the side sensors' lever (1 mm per degree, they sit at the nose) off
  the carried error or off the corridor's measure: no gain.
- Stopping 2 mm nearer the walls or a finer alignment in the search: no
  difference (`front-ir-offset-2026-11-17.md`, section 6).

## 6. What remains

About 1 %, simulated, in races and searches alike; of the races, two thirds on
the way back. Of 35 of those traced, 15 crash 5.5 to 12.5 cells after the last
side wall, 8 where the walls ended while the robot was still turned by a
correction, the rest in a curve or just after it. The long stretches without a
side wall (`kilkai`, `killer`, `namae`, `taiwan2011f`, `japan2000`...) are the
limit: a degree is 17 mm a metre and nothing can be read. Only the posts could
help, and that is out (the user's call).

The curve of `kilkai` that ended 28 mm inside (`chained-curves-2026-11-23.md`,
section 6) leads into 13 such cells, so a couple of degrees at its end are
enough. With the rules, in ratasim, one run each: race 2.5, 17 mm inside and 2.2
deg over-turned before, 7 mm and 1.1 deg after; race 2.4, 3 mm and 0.7 deg, and
11 mm and 0.6 deg. So they do not settle it, and the angle is the simulator's:
its curves turn what the encoders say (0.0-0.1 deg less, 177 curves), the real
ones 1.7 deg less at 480 (se 0.35, 16 curves), and `CURVE_SLIP` asks for that
much more. With `TUNE CURVE_SLIP 0` in ratasim, the 18 hardest mazes fail 4
races instead of 9.

## 7. On the robot

The plan is in `docs/testing.md`. One start displaced on purpose tells the
rules apart in three races, better than many normal ones: layout E, race 2.4
with `CAL RUN`, the robot placed 15 mm behind the start cell's centre. Expected
(mean of 30 simulated robots, 3-12 mm sd between them):

| | first curve late by the wall ahead | lateral after curves 1-6, mm |
|---|---|---|
| all on | 0 mm | 0, +1, 0, +2, 0, -1 |
| `FRONT_CURVE 0` | -15 mm | -14, +2, -2, 0, +3, +1 |
| all off | -15 mm | -13, +5, -8, +5, -7, -1 |

The times to expect on E are in the plan too: there the simulator gives the old
firmware the real ones (race 2.4 4.16 s, the robot 4.16; 2.6 3.45 s, 3.43).

## 8. Reproduce

- Recordings: `ratatron rules` (section 3); one race, `ratatron calib
  software/calib_data/2026-11-17_22-02*_run.csv`, the `curve` lines.
- Host tests: `test_path_carry`, `test_path_front`, `test_steer_drift`,
  `test_along_track`, `test_chain_centring`.
- The fast simulator and its scripts are local (`temp/fastsim/`, README there;
  not in git): it builds on ratasim's chip sources, so its place is ratasim.
