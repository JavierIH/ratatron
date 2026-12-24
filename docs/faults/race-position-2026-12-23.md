# Where a race loses its position (2026-12-23)

Why the races of 11-17 ran 10-30 mm off the line on a staircase the simulator
drove within 5 mm, found in the recordings of the real races, and the rules
the firmware follows since. Three kinds of numbers, kept apart: measured on
the robot (section 1), its recordings read again by the new firmware (3) and
simulated (4). Nothing here has run on the robot yet (8).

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
| The wall ahead in a curve's cell says where that curve starts (up to 25 mm from the path's place, weighed against it; what the light does to it is learnt: section 5) | `path_front()` | `TUNE FRONT_CURVE 0` |
| A curve goes parallel to the walls, not with the correction it had under way. That heading is learnt from curve to curve (a Kalman filter of one value: what each corridor shows, trusted by the mm of wall read, and how far off the line each curve ends) | `steer_keep()` | `TUNE STEER_DRIFT 0` |
| It gets there at the rate the centring turns, not at once: 15 deg in one step read as `SLIPPED` | `steer_hold()` | - |
| Between two walls, SL + SR says what the side pair reads off; a wall alone is read with half of it off (the search too: section 5) | `steer_step()` | `TUNE STEER_PAIR 0` |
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
| every rule | 5.4 (2) | 5.5 (1) | 6.0 (1) | 4.2 (0) |
| without the wall ahead | 8.0 (10) | 8.2 (6) | 8.7 (4) | 5.9 (0) |
| without the carry | 8.2 (10) | 8.0 (3) | 8.1 (5) | 9.0 (2) |
| without the heading's drift | 7.0 (6) | 6.5 (3) | 7.6 (2) | 7.0 (1) |
| without the side pair | 5.4 (2) | 5.3 (0) | 6.1 (2) | 4.2 (0) |

It is arithmetic, not a run: it takes 1 mm of start for 1 mm of lateral and 1
deg of heading for ~2.6 mm, which is what the same recordings show, and the
rules' effect on the curves that follow is not in it. What is left is each
curve's own scatter. A host test keeps it there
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

With the rules it says 6.2 and 6.6 mm there; the recordings, 4.2 to 6.0.

**526 real mazes**, 3 robots each:

| Race | Firmware | reaches the goal | and back | lateral at the cell edges, rms | time, paired |
|---|---|---|---|---|---|
| 2.4 | develop | 80.6 % | 65.8 % | 6.6 mm | |
| | this | 99.4 % | 99.0 % | 4.0 mm | -1.2 % |
| 2.5 | develop | 77.1 % | 62.7 % | 6.8 mm | |
| | this | 99.2 % | 98.4 % | 4.2 mm | -1.9 % |
| 2.6 | develop | 77.5 % | 63.6 % | 6.9 mm | |
| | this | 99.1 % | 98.4 % | 4.3 mm | -2.1 % |
| | this, `CURVE_CHAIN 480` | 99.2 % | 98.6 % | 4.5 mm | -6.3 % |

Read the difference, not the percentage: the real robot has only run routes of 9
cells.

**Other robots**, 107 mazes, races 2.4 and 2.6, three robots each, there and
back:

| Robots | develop | this |
|---|---|---|
| as above | 63.1 % | 98.1 % |
| curves turning 1 / 3 deg less than asked | 59.0 / 59.0 | 98.6 / 99.1 |
| each curve's own angle, sd 2 deg | 28.2 | 90.2 |
| each curve displaced 0 / 8 mm, sd | 67.6 / 44.1 | 99.1 / 91.6 |
| curves ending 0 / 7 mm inside at 480 | 60.4 / 67.4 | 98.1 / 96.7 |
| front pair 5 mm short / long | 63.1 / 63.1 | 98.0 / 97.7 |
| front pair bending more / less past 150 mm | 63.1 / 63.1 | 98.3 / 97.7 |
| heading lost in the run-up, +3 / -6 deg | 47.5 / 17.0 | 97.8 / 97.4 |
| started 15 mm behind / ahead | 59.8 / 63.1 | 98.3 / 98.0 |
| turns in place that miss by 1.5 deg, sd (526 mazes) | 57.8 | 98.2 |
| battery at 85 % | 60.9 | 98.1 |
| walls 3 mm off | 61.8 | 98.6 |
| walls 5 / 7 mm off | 54.7 / 53.0 | 97.5 / 97.7 |
| every random error of this list doubled at once | 16.0 | 77.4 |
| the floor turns it at random (joints), sd 2 deg every 720 mm | 28.0 | 95.3 |
| the same, 4 deg / 3 deg every 360 mm | 8.9 / 6.7 | 81.3 / 82.7 |

(642 races each: +-1 point is chance.) Curves twice as irregular cost it 2 to 6
points more than the rules as first written (94.5, 93.6 and 83.5 %): the price
of not trusting the wall ahead alone (section 5). The recordings say this robot
is not one of them: 5.4 mm after a curve against the 4.8 of the simulated
robots' curves alone, and 6.6, 8.4 and 9.5 of the irregular ones'.

**ratasim** (MuJoCo, the front pair as the robot's, races 2.4 to 2.6 one after
the other, each maze until its first failure). Failed on the way to the goal +
on the way back:

| | develop | this | time to the goal, 2.4 / 2.5 / 2.6 |
|---|---|---|---|
| 523 mazes | 10 + 4 of 1557 | 0 + 4 of 1567 | -1.7 / -2.8 / -2.9 % |
| 105, wheels that slip more (`--slip 6`) | 6 + 1 of 304 | 2 + 1 of 313 | -1.8 / -2.8 / -3.0 % |

## 5. In another light

Nothing subtracts the ambient from the IR: a venue's light adds counts to every
reading and every wall reads nearer, 4-5 mm per 50 counts on the centre line and
14 at the 173-200 mm where a race reads the wall ahead of a curve. This house
adds none (the darkest reading of each sensor, 17-27 counts in 32 sessions), so
no recording could show what it does to the rules: as first written (12-23),
every curve started that much early, and with 100 counts the new races failed
more than the old ones. Since 12-24:

- the wall ahead counts within 25 mm of the path's place (1 of 182 real ones was
  past 20) and that place weighs as 20 of its readings (a curve has ~36);
- how far off the line a curve it moved ends gives 15 % to the front pair's
  reference: started early by the light, it ends inside;
- between two walls SL + SR is the same wherever the robot is: what it is off,
  averaged over a metre, is the side pair's error, and half of it is taken off a
  wall read alone. The centring's, so the search has it too.

Both are kept until a reset. With `LOG 2` every move's line ends with them,
`light=SIDES/FRONTmm`: at home about -2 to 0 and within +-6; 50 counts, about
-9 and -11.

**On the recordings, counts added** (`ratatron rules --light N`), mm rms after a
curve (over 15 mm), 11.3 (43) as recorded:

| counts | 0 | 25 | 50 | 100 |
|---|---|---|---|---|
| the rules of 12-23 | 5.6 (3) | 11.1 (30) | 17.8 (112) | 24.0 (141) |
| the wall ahead weighed and learnt | 5.4 (2) | 5.9 (3) | 7.1 (5) | 10.1 (22) |
| and the side pair (this) | 5.4 (2) | 5.7 (2) | 6.3 (3) | 8.7 (11) |
| without the wall ahead | 8.0 (10) | 8.0 (9) | 8.1 (9) | 8.3 (9) |

**Simulated**, 526 mazes: races (4734 of each) that do not reach the goal / that
do not come back either, and searches (1052 of each) that end well:

| counts | races, develop | 12-23 | this | searches, develop | this |
|---|---|---|---|---|---|
| 0 | 22.1 / 42.2 % | 0.5 / 1.3 | 0.8 / 1.8 | 98.7 % | 98.8 |
| 50 | 21.2 / 43.4 | 2.4 / 5.7 | 0.6 / 1.0 | 98.3 | 98.7 |
| 100 | 23.6 / 50.0 | 33.9 / 54.7 | 1.4 / 2.6 | 93.7 | 98.5 |
| 150 | 28.7 / 60.0 | 59.1 / 92.1 | 2.3 / 4.9 | 51.8 | 97.2 |
| 100, a lamp to the east | 22.3 / 43.9 | 9.1 / 14.7 | 1.0 / 2.5 | 98.5 | 98.8 |
| 200, a lamp to the east | 25.3 / 48.8 | 31.3 / 51.6 | 1.8 / 4.9 | 89.8 | 96.9 |

At 150, 30-40 of the 1052 searches of develop also mapped walls that were not
there; none of these. How many counts a venue adds has never been measured: the
checklist of `docs/testing.md` reads it (`IR`, nothing in front).

## 6. Tried and dropped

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
- Taking the darkest reading so far off every sensor, the light itself: the
  front pair only sees the dark with over 450 mm free ahead, a free cell before a
  wall already reads FL 115 / FR 172 counts, and a lamp at one side does not
  light the four alike.
- The wall ahead counting up to 40 mm: a point better with the irregular robots
  above, 85 % to the goal against 97 with a lamp of 200. A fixed weight of 0.7 or
  0.8: the same as the 20 readings. A Kalman filter for the front pair, or 25 %
  and more of each curve: no better.
- Routes chosen by the time they take with the acceleration in it, not by cells
  and turns (523 real mazes): 0.1 to 0.6 % sooner. Or that prefer cells with a
  side wall: 18 of the 523 have 5 or more bare cells in a row, 12 with half a
  cell's penalty, 0.1 % slower.

## 7. What remains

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

## 8. On the robot

The plan is in `docs/testing.md`. One start displaced on purpose tells the
rules apart in three races, better than many normal ones: layout E, race 2.4
with `CAL RUN`, the robot placed 15 mm behind the start cell's centre. Expected
(mean of 30 simulated robots, 3-12 mm sd between them):

| | first curve late by the wall ahead | lateral after curves 1-6, mm |
|---|---|---|
| all on | -3 mm | -4, +3, +2, +1, +1, -3 |
| `FRONT_CURVE 0` | -15 mm | -15, +1, -2, 0, +2, +1 |
| all off | -16 mm | -14, +7, -12, +10, -9, -3 |

The times to expect on E are in the plan too: there the simulator gives the old
firmware the real ones (race 2.4 4.16 s, the robot 4.16; 2.6 3.45 s, 3.43).

## 9. Reproduce

- Recordings: `ratatron rules` (section 3), with `--light N` (5); one race, `ratatron calib
  software/calib_data/2026-11-17_22-02*_run.csv`, the `curve` lines.
- Host tests: `test_path_carry`, `test_path_front`, `test_steer_drift`,
  `test_along_track`, `test_chain_centring`; the light, `test_front_learns`,
  `test_side_pair`.
- The fast simulator and its scripts are local (`temp/fastsim/`, README there;
  not in git): it builds on ratasim's chip sources, so its place is ratasim.
