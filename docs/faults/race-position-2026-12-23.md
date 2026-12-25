# Where a race loses its position (2026-12-23)

Why the races of 11-17 ran 10-30 mm off the line on a staircase the simulator
drove within 5 mm, found in the recordings of the real races, and the rules
the firmware follows since. Three kinds of numbers, kept apart: measured on
the robot (sections 1 and 9), its recordings read again by the new firmware (3) and
simulated (4). In the tables, `develop` is that of before, 64aaa1e; all of this is in
it since 12-24, and ran on the robot on 12-25.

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
   In one long move it ends the run: in the `CAL LAPS 20 480` of 11-17 that stopped
   with `SLIPPED` after 18 curves the centring came to the first curve with 2 deg of
   offset and to the 13th with 13, and each curve took it back to 2 in a step; past
   15 the rotation loop reads a slip. The recording ends 3 s before the stop, but the
   simulated robots stop the same way (section 4). It had been put down to dust.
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

They change what the robot does with what it already reads, with no new offset.
Each had a switch, to compare on the robot without reflashing (deleted 12-25).

| Rule | Where | Off, then |
|---|---|---|
| The lateral error before a curve is carried past it: what follows comes that much later or sooner | `path_carry()` | `TUNE CARRY 0` |
| The wall ahead in a curve's cell says where that curve starts (up to 25 mm from the path's place, weighed against it) | `path_front()` | `TUNE FRONT_CURVE 0` |
| A curve goes parallel to the walls, not with the correction it had under way. That heading is learnt from curve to curve (a Kalman filter of one value: what each corridor shows, trusted by the mm of wall read, and how far off the line each curve ends) | `steer_keep()` | `TUNE STEER_DRIFT 0` |
| It gets there at the rate the centring turns, not at once: 15 deg in one step read as `SLIPPED` | `steer_hold()` | - |
| How much brighter or darker than at home the walls read, told by SL + SR between two of them, comes off the four sensors (the search too: section 5) | `steer_step()`, `ir_as_home()` | `TUNE LIGHT 0` |
| What the front pair still reads off, before a curve and at a stop, is learnt from where the robot ends up (section 5) | `learn_front()` | `TUNE FRONT_LEARN 0` |
| Where there are no side walls, the posts passed say how far off the centre line the robot is, and it goes back to it (the search too: section 6) | `steer_posts()` | `TUNE POSTS 0` |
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
| every rule | 5.4 (2) | 5.5 (1) | 5.9 (1) | 4.2 (0) |
| without the wall ahead | 8.0 (10) | 8.3 (6) | 8.7 (4) | 5.9 (0) |
| without the carry | 8.2 (11) | 8.0 (4) | 8.0 (5) | 9.0 (2) |
| without the heading's drift | 7.0 (6) | 6.6 (3) | 7.6 (2) | 7.0 (1) |
| without the light and the walls | 5.4 (2) | 5.3 (0) | 6.1 (2) | 4.3 (0) |

It is arithmetic, not a run: it takes 1 mm of start for 1 mm of lateral and 1
deg of heading for ~2.6 mm, which is what the same recordings show, and the
rules' effect on the curves that follow is not in it. What is left is each
curve's own scatter: the same curve of the same route, race after race, 4.4 mm sd,
and ~3 that belong to its cell (its walls, a little off). Nothing the robot reads
before a curve foretells it: the lateral error, the previous curve's, the heading
kept, the wall ahead's FL - FR (r 0.06 to 0.27, 125 to 163 curves). Curves with a wall
ahead and without one end alike, 0.2 and 0.4 mm inside. A host test keeps it there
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
| `CAL LAPS 20`, 80 curves in one move at 300, 400 or 480 | 19 of 60 robots end it | 3 of 4 |
| the worst heading error of those | 3.6 to 12.6 deg | 7.7 to 14.0 deg |
| how the others end | `SLIPPED` after 12 to 78 curves | `SLIPPED` after 18 |

With the rules it says 6.2 and 6.6 mm there; the recordings, 4.2 to 6.0. The laps:
60 of 60 robots, 2.4 to 3.8 deg.

**526 real mazes**, 3 robots each:

| Race | Firmware | reaches the goal | and back | lateral at the cell edges, rms | time, paired |
|---|---|---|---|---|---|
| 2.4 | develop | 80.6 % | 65.8 % | 6.6 mm | |
| | this | 99.9 % | 99.7 % | 3.9 mm | -1.2 % |
| 2.5 | develop | 77.1 % | 62.7 % | 6.8 mm | |
| | this | 99.9 % | 99.8 % | 4.1 mm | -1.9 % |
| 2.6 | develop | 77.5 % | 63.6 % | 6.9 mm | |
| | this | 99.8 % | 99.7 % | 4.3 mm | -2.0 % |
| | this, `CURVE_CHAIN 480` | 99.7 % | 99.6 % | 4.4 mm | -6.3 % |

Read the difference, not the percentage: the real robot has only run routes of 9
cells, and laps.

**Other robots**, 107 mazes, races 2.4 and 2.6, three robots each, there and
back:

| Robots | develop | this |
|---|---|---|
| as above | 63.1 % | 100 % |
| curves turning 1 / 3 deg less than asked | 59.0 / 59.0 | 100 / 100 |
| each curve's own angle, sd 2 deg | 28.2 | 98.3 |
| each curve displaced 0 / 8 mm, sd | 67.6 / 44.1 | 100 / 94.5 |
| curves ending 0 / 7 mm inside at 480 | 60.4 / 67.4 | 100 / 98.4 |
| front pair 5 mm short / long | 63.1 / 63.1 | 99.5 / 100 |
| front pair bending more / less past 150 mm | 63.1 / 63.1 | 99.7 / 99.7 |
| heading lost in the run-up, +3 / -6 deg | 47.5 / 17.0 | 99.5 / 99.4 |
| started 15 mm behind / ahead | 59.8 / 63.1 | 99.1 / 99.8 |
| turns in place that miss by 1.5 deg, sd (526 mazes) | 57.8 | 99.6 |
| battery at 85 % | 60.9 | 99.4 |
| walls 3 mm off | 61.8 | 99.4 |
| walls 5 / 7 mm off | 54.7 / 53.0 | 99.5 / 99.5 |
| every random error of this list doubled at once | 16.0 | 84.7 |
| the floor turns it at random (joints), sd 2 deg every 720 mm | 28.0 | 98.8 |
| the same, 4 deg / 3 deg every 360 mm | 8.9 / 6.7 | 87.4 / 86.9 |

(642 races each: +-1 point is chance.) The posts are here flush with the walls, the
worst case for the rule of section 6. The robots with irregular curves do worst; the
recordings say this one is not among them: 5.4 mm after a curve against the 4.8 of
the simulated robots' curves alone, and 6.6, 8.4 and 9.5 of the irregular ones'.

**A constant wrong for the robot** (a sensor moved, a tyre worn), 526 mazes, races not
to the goal / not there and back. Only the wheels' difference counts, and the
recordings gave it twice within 0.0005 (`design.md`): measure it again after changing
a tyre.

| `WHEEL_DIFF` off by | -0.003 | -0.002 | -0.001 | 0 | +0.001 | +0.002 | +0.003 |
|---|---|---|---|---|---|---|---|
| of 3156 | 43 / 77 | 25 / 34 | 8 / 12 | 9 / 14 | 10 / 18 | 14 / 31 | 30 / 68 |

The others, of 1578 (5 / 5 with all of them right): the IR's delay 6 ms off, 7 / 17 and
4 / 7; a side's centre 4 mm off, 0-4 / 3-8; `TICKS_MM` 0.5 % off, 4-5 / 7-12; the left
motor's gain 10 % off, 3 / 8; curves 2 deg off, 4 / 8-12. In searches none of them, the
wheels 0.004 off included (523 to 526 of 526 end well).

**ratasim** (MuJoCo, the front pair as the robot's, races 2.4 to 2.6 one after
the other, each maze until its first failure). Failed on the way to the goal + on
the way back, and touches:

| | develop | this | time to the goal, 2.4 / 2.5 / 2.6 |
|---|---|---|---|
| 523 mazes | 10 + 4 of 1557, 21 | 0 of 1569, 0 | -1.3 / -1.9 / -2.0 % |
| 105, wheels that slip more (`--slip 6`) | 6 + 1 of 304, 10 | 0 of 315, 0 | the same |

And the whole cycle from a blank flash, each map by the robot's own search: 523 searches
and 1569 races, none failed, no touch. The 128 mazes that the races' new costs and the
search's clock change (12-24, `measurements.md`), again with them: none of the 512 failed,
no touch, 1.2 / 0.5 / 0.7 % sooner, and the searches of over 5 minutes from 20 to 9. And
the 102 where the posts act most, with the three changes of section 6: none of 408.

It is the kinder of the two: its curves turn what the encoders say (section 8), one
like the next. The fast one scatters them, and still loses 0.45 % there and back.

**A whole competition** in the fast one: 7 minutes on each of the 526 mazes, the
search and then races 2.4, 2.5 and 2.6 while they fit, a step up after each that
gets to the goal and one down after each that does not, 10 s to put the robot back
by hand after a failure. The turns in place miss as the recorded ones (3.4 deg, sd):

| | develop | this | `CURVE_CHAIN 480` | and `RACE_ACCEL 2500` |
|---|---|---|---|---|
| mazes mapped (at the first try) | 520 (496) | 524 (524) | 524 (524) | 524 (522) |
| with some race to the goal | 503 | 523 | 523 | 522 |
| races that get there | 77.9 % | 99.9 % | 99.8 % | 99.8 % |
| the best time of each, against develop's | | -6.0 % | -9.8 % | -10.5 % |

The three without one are made up (`torture`, `zigzag`, `wiggly1`) and do not fit in
the 7 minutes. With the races' new costs and the search's clock (12-24,
`measurements.md`) the best time goes from -6.0 to -6.3 %; and drawing the robots' errors
again, 501 mazes with some race against 523, 78.4 % of the races against 99.8 and -5.7 %.
Starting by race 2.5 or 2.6, not 2.4: 0.8 % more, in the mazes whose search is long.

The firmware of 12-25, both speeds in, by the order of its races (1046 competitions, two
robots a maze; 99.7-99.8 % of the races get there in all four): after a 2.4, straight to 2.6
instead of through 2.5, the best time 1.1 % sooner; starting by 2.5, 1.3; by 2.6, 1.5.

## 5. In another light, on other walls

The cubics of the IR are this house's: its light and its walls. Nothing
subtracts the ambient, so a venue's light adds counts to every reading and
every wall reads nearer, 4-5 mm per 50 counts on the centre line and 14 at the
173-200 mm where a race reads the wall ahead of a curve. Walls that reflect 15 %
less read 15 (SL) and 9 mm (SR) farther. No recording could show either: the
darkest reading of each sensor was 17-27 counts in 32 sessions, all here. With
the rules as first written (12-23) every curve started that much early, and with
100 counts the new races failed more than the old ones. Since 12-24:

- Between two walls SL + SR is the same wherever the robot is. What it reads
  over or under home's, averaged over a metre, is how many counts brighter or
  darker the sides are, and `ir_mm()` takes it off the four sensors, so the
  thresholds, the references and the centring go on as at home, in the search
  too. Darker can only be walls that reflect less: a share of each reading,
  exact. Brighter is light or walls that reflect more, and one number cannot
  tell: half of each.
- Each run learns it afresh, from its first mm: the start cell has two side
  walls. Carried from run to run, a race with 400 counts more than the search
  before it ended at an open passage (6 simulated robots of 6; 0 of 12 now), and
  an estimate 300-400 too high can put both walls out of range, with nothing left
  to correct it.
- The wall ahead of a curve counts within 25 mm of the path's place (1 of 182
  real ones was past 20) and that place weighs as 20 of its readings (a curve has
  ~36).
- What the front pair still reads off is learnt from where it leaves the robot,
  15 % each time: the curves it moved and the turns in place after a stop at a
  wall, apart, kept until a reset. It replaces the front reference by hand
  (`front-ir-offset-2026-11-17.md`).

With `LOG 2` every move's line ends with them, `light=COUNTS front=STOP/CURVEmm`.
On the recordings: light +5 to +14, CURVE 0 to +3.

**On the recordings**, counts added or walls changed (`ratatron rules --light N`,
`--walls K`), mm rms after a curve (over 15 mm), 11.3 (43) as recorded:

| | home | +50 | +100 | +200 | +300 | walls x0.7 | x0.85 | x1.15 | x1.3 |
|---|---|---|---|---|---|---|---|---|---|
| the rules of 12-23 | 5.6 (3) | 17.8 (112) | 24.0 (141) | | | | | | |
| without the light (`LIGHT 0`) | 5.4 (2) | 7.1 (5) | 10.1 (23) | 12.9 (49) | 15.4 (52) | 22.0 (118) | 12.2 (54) | 9.3 (20) | 14.9 (71) |
| this | 5.4 (2) | 5.5 (3) | 5.6 (3) | 6.3 (5) | 7.4 (10) | 5.4 (2) | 5.4 (2) | 6.0 (3) | 6.9 (6) |

**Simulated**, 526 mazes: races that do not reach the goal / that do not come
back either (4734 of each; 1578 with patches and for develop at +200), and
searches that end well (1052 of each; 526 with patches; turns in place that
miss by 1.5 deg, sd); blank, not run:

| | races, develop | this | searches, develop | this |
|---|---|---|---|---|
| home | 22.1 / 42.2 % | 0.2 / 0.4 % | 98.7 % | 100 % |
| +100 counts | 23.6 / 50.0 | 0.1 / 0.2 | 93.7 | 100 |
| +200 | 40.4 / 76.9 | 0.3 / 0.5 | 9.6 | 100 |
| +300 | | 0.4 / 0.8 | | 100 |
| walls that reflect x0.75 | 50.0 / 79.3 | 0.4 / 0.5 | 12.9 | 100 |
| x0.85 | 34.0 / 63.0 | 0.1 / 0.4 | 87.1 | 100 |
| x1.15 | 24.6 / 50.2 | 0.5 / 0.7 | 88.2 | 100 |
| x1.3 | 38.8 / 72.9 | 0.6 / 1.0 | 12.6 | 100 |
| x0.85 and +100 counts | | 0.2 / 0.5 | | 100 |
| a lamp of 100 to the east | 22.3 / 43.9 | 0.5 / 1.4 | 98.5 | 100 |
| of 200 | 25.3 / 48.8 | 2.3 / 4.2 | 89.8 | 100 |
| +100 on every other square of 4 x 4 cells | 24.9 / 47.9 | 0.3 / 1.6 | 96.6 | 100 |
| +200 on every other of 8 x 8 | 31.6 / 62.3 | 6.6 / 13.2 | 25.9 | 87.8 |

Half of it is the posts' (section 6): without them the races lose 0.6 / 1.6 % at
home, and the searches 1 %. Knowing the light costs a little where it does not
change: without the posts, 1.34 -> 1.69 % of the races do not get there and back
(9468, p 0.03), no one rule to blame.

**ratasim** (MuJoCo), 21 mazes, a search and races 2.4 and 2.6 in each; runs
failed, touches:

| | develop | 12-23 | this |
|---|---|---|---|
| +100 counts | 1, 3 | 11, 31 | 0, 0 |
| +200 counts | | | 0, 0 |
| walls x0.85 | 4, 13 | | 0, 0 |
| walls x1.15 | 2, 3 | | 0, 0 |

What is left is light that changes along the way: a lamp from one side, or the sun
on part of the maze. Past its edge at 200 counts a wall read alone is 18 mm off
until the robot drives between two: of 45 failed searches traced, 34 crash inside
the light, 1 m past its edge (median; quartiles 0.5 and 1.5), and 23 of the 45
without a millimetre between two walls since. Shade is the defence. How many counts
a venue adds has never been measured: the checklist of `docs/testing.md` reads it.

## 6. Where there are no side walls

Nearly every failure left in simulation, search or race, came where there was no
side wall: nothing corrects the heading there, and a degree is 17 mm a metre. The
turns in place leave more than one: 3.6 deg rms by the walls before and after 70
recorded ones (~1 of it the measure's). With that, 37 of 41 failed simulated
searches had not seen a side wall since the last turn, 0.4 to 1.5 m before, or
had chained stops 45-60 mm off.

But the posts are there, and the recordings say how they read. In all of them 36
were passed with nothing on that side before and after:

| | posts | against a wall in their place |
|---|---|---|
| `CAL STRAIGHT`, 300 mm/s | 9 | 8.1 mm nearer (sd 1.0), over 10-15 mm of travel |
| `CAL LAPS`, 530-690 mm/s, a sample every 32 ms | 14 | 2-3 mm nearer; two fell between samples |
| races, just after a curve | 13 | 7 mm nearer to nothing seen |

One passed fast or turned reads far, never near, so only a near one is believed:
it says how far off the centre line the robot is. With the last place known, a
wall's or the post's before, it also says which way the robot really goes, and
from there it returns to the line over 300 mm, by dead reckoning until the next
post (`docs/design.md`). Through the firmware's detector, the 175 straights, 57
races and 5 laps recorded gave no false alarm, and where the other side had a
wall the two agree within 1-4 mm.

**Simulated**, 526 mazes, the posts 5 mm nearer than walls and the side sensors
averaging over their period; runs that fail, without the posts and with them. Of
the rows of 3156 and 9468, half are seeds never used to choose anything: alone, 58
-> 1, 40 -> 10, 103 -> 24, 255 -> 122 and 482 -> 253.

| | runs | without | with |
|---|---|---|---|
| searches, turns in place that miss by 1.5 deg (sd) | 1578 | 21 | 0 |
| by 2.5 | 1578 | 47 | 1 |
| by 3.4, as the recorded ones | 3156 | 134 | 9 |
| races, to the goal | 9468 | 70 | 17 |
| there and back | 9468 | 208 | 43 |
| irregular curves (2 deg) on a floor that turns it 2 deg every 720 mm, to the goal | 9468 | 504 | 264 |
| there and back | 9468 | 953 | 518 |
| a lamp of 200 counts to the east, races there and back | 1578 | 104 | 60 |
| +200 counts on every other square of 8 x 8 cells, the same | 1578 | 254 | 193 |

The times do not change. Three changes since (12-24): a post is weighed by the
distance behind it, not taken whole as in that table; and two of the ways the
searches left still failed had nothing to do with posts, a false slip
(`centring.md`, section 13) and turning in place for ever between two sensors that
disagree about a wall (`docs/measurements.md`). Runs that fail, on seeds never used:

| | runs | the table's rule | weighed | and no false slip | nor turning for ever |
|---|---|---|---|---|---|
| searches | 4208 | 10 | 6 | 3 | 1 |
| +200 counts on every other square of 8 x 8 cells | 1052 | 211 | 124 | 80 | 79 |
| a lamp of 200 counts to the east | 1052 | 32 | 24 | 4 | 2 |
| races there and back | 4734 | 13 | 13 | 16 | the same |
| irregular robots | 4734 | 218 | 233 | 255 | the same |
| the lamp | 3156 | 147 | 152 | 144 | the same |

The races only change by chance: on 9468 more of each, 42 -> 43 and 537 -> 550 with
the slip's limit.

With all of the rules on, each off in turn (fast simulator, before those changes, 3156
races each on seeds not used before; not to the goal / not there and back):

| off | home | irregular robots | +100 counts | walls x0.85 | front pair 5 mm off | started 15 mm behind |
|---|---|---|---|---|---|---|
| none | 8 / 15 | 82 / 161 | 4 / 9 | 9 / 28 | 6 / 16 | 17 / 25 |
| the heading's drift | 202 / 555 | 1258 / 1933 | 178 / 515 | 166 / 513 | 187 / 514 | 190 / 519 |
| the posts | 30 / 71 | 173 / 333 | 22 / 72 | 28 / 85 | 23 / 73 | 40 / 82 |
| the wall ahead | 20 / 35 | 110 / 229 | 16 / 29 | 16 / 31 | 20 / 35 | 22 / 37 |
| the carry | 10 / 28 | 189 / 348 | 10 / 26 | 5 / 17 | 8 / 23 | 14 / 30 |
| the light | 6 / 17 | 97 / 189 | 50 / 98 | 274 / 516 | 7 / 11 | 9 / 15 |
| what the front pair reads off | 5 / 9 | 75 / 153 | 4 / 11 | 3 / 6 | 4 / 12 | 15 / 19 |

The last one needs a stronger light to show: with +200 counts, 7 / 14 of 4734 with
it and 18 / 61 without; on walls x1.15, 14 / 32 and 27 / 53. A pair that reads 10 mm
off when the run begins costs little: 13 / 31 long and 11 / 13 short, against 10 / 16.
In searches the light alone does the work there: 3 of 1578
fail with +100 counts and 229 without it, 1 and 180 on walls x0.85.

The posts' rule is what the side walls do, not the correction along the track by wall
ends and posts that the user left out (09-27). That one needs *when* a post passes, within
a couple of ms, from a sensor that answers every 16 and 20-24 late; this one only
*how far* it is, which the sensor holds for 10-15 mm of travel.

## 7. Tried and dropped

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
- The light's average over 100, 250 or 500 mm instead of 1000: the same at home and
  in an even light; with the sun on part of the maze, the searches that end well
  go from 84 % to 79, 80 and 83, the races the same.
- Three ways for a wrong estimate of the light to recover within a run: fading
  while there are not two walls (10 points fewer searches with the sun on part of
  the maze), or telling two walls by the mean of their errors, whatever their sum
  (the same).
- A side wall that jumps 8 to 40 mm and goes on being read, taken for the light's
  edge and not for the robot, which cannot move that fast. It sees the edge 5 mm
  past it (25 on the way out), but one crossed with no wall in use leaves the
  estimate wrong, and each later jump adds to it: with +200 counts on every other
  square of 8 x 8 cells 66 to 86 % of 526 searches end well, five ways of writing
  it, against 85.
- All of what is over home's taken as light, or all as walls that reflect more:
  each is better in its own case and worse in the other (table in
  `docs/measurements.md`).
- A side wall counted up to 145-155 mm instead of 130: simulated searches 98.9 to
  99.5 % (2104), but in the recordings SR reads 130-145, steady, with no wall
  there: 13 stretches in 166 m.
- The wall ahead weighed by how sure the path is of its place, instead of a fixed
  weight and window: no recorded curve moves, and with a lamp of 200 91 -> 96
  races of 3156 do not reach the goal (425 with a window of 40 mm).
- Turning the heading back when a side wall ends, by what its last mm may have
  added: irregular robots 265 -> 299 of 4734 not there and back.
- Squaring by the side walls at a stop, finishing the correction by dead reckoning
  once the walls end, or both, races there and back at home: 2 failures of 4734
  fixed and 12 new, 45 and 68, 47 and 65.
- The posts otherwise, races that fail against section 6's rule. Irregular robots,
  of 3156: without the nose's lever 175 -> 184, nothing between one post and the
  next 180, the curves' heading learnt from them too 174. Of 4734: a Kalman filter of
  place and heading 253 -> 287, the first post's angle taken whole, with nothing left
  for the heading held 276 -> 274, and 20 -> 22 at home.
  Averaging the two sides' posts, +200 counts on squares of 8 x 8 cells: 193 -> 208 of
  1578. And the stop's lateral error carried through a turn in place: searches 9
  -> 25 of 3156.
- A wall seen from rest counted only after 20 mm, as its post may be what is read:
  searches 8 -> 19 of 1578, races there and back 19 -> 259 of 4734.
- After a turn in place at a wall, that wall, now at the side, says at rest how far
  the turn missed. Taking it off would leave the recorded ones 3.3 deg rms, not 4.0;
  but simulated, the centring alone has it at 1.4 deg after 150 mm (1.2 with it),
  and the searches do not notice: 66 -> 64 of 1578 fail without the posts, 1 -> 4
  with them.
- Routes chosen by the time they take with the acceleration in it, not by cells
  and turns (523 real mazes): 0.1 to 0.6 % sooner. Half of it came with two other
  costs, 4 and 3 (12-24, `docs/measurements.md`). Or that prefer cells with a
  side wall: 18 of the 523 have 5 or more bare cells in a row, 12 with half a
  cell's penalty, 0.1 % slower.

## 8. What remains

Simulated, 0.4 % of the races there and back and one search in 4208, where there
are no side walls. Of eight traced, five were turns in place that missed by
8-14 deg, three stops already 48-64 mm off along the corridor, before the turn.
And a light that changes along the way (section 5).

On the robot, the turn in place: 3.6 deg rms, made in the turn itself, not in the
braking before it nor in the launch after it (`docs/measurements.md`). A gentler
one (`TACCEL`) may slip less, but with the posts there is little left to win: not
in the plan. `ratatron calib --turns` tells them apart in one log, if it is tried.

The curve of `kilkai` that ended 28 mm inside (`chained-curves-2026-11-23.md`,
section 6) leads into 13 such cells, so a couple of degrees at its end are
enough. With the rules, in ratasim, one run each: race 2.5, 17 mm inside and 2.2
deg over-turned before, 7 mm and 1.1 deg after; race 2.4, 3 mm and 0.7 deg, and
11 mm and 0.6 deg. So they do not settle it, and the angle is the simulator's:
its curves turn what the encoders say (0.0-0.1 deg less, 177 curves), the real
ones 1.7 deg less at 480 (se 0.35, 16 curves), and `CURVE_SLIP` asks for that
much more. With `TUNE CURVE_SLIP 0` in ratasim, the 18 hardest mazes fail 4
races instead of 9.

## 9. On the robot

12-25, on layouts E, J and F: two searches, 12 races, three straights along posts and 20
laps, no touch; the tables are in `docs/testing.md`. In short:

- What the recordings said the rules would do (section 3: 11.3 -> 5.4 mm), they did: 3.6 to
  6.7 mm rms after a curve in eight races on E, by the robot's own readings; 8.0 in one
  with them off. By a video from above, a race that read 5.5 was 3.9.
- One start 20 mm behind on purpose tells the rules apart in a race or two, better than
  many normal ones: the first curve 6 mm inside, 13 without the wall ahead.
- Where there are no side walls, the posts: 10 mm off to 1 in three posts, and to 17 without
  them; turned 5.5 deg, they stop it 14 mm off instead of ~50.
- With the drift learnt, 80 curves in one move at 480 without falling 3.3 deg behind. The same
  move had ended in a `SLIPPED` on 11-17.
- So the two speeds they were for came in: chains of curves at 480 and a run-up at 2500.

## 10. Reproduce

- Recordings: `ratatron rules` (section 3), with `--light N` or `--walls K` (5); one
  race, `ratatron calib software/calib_data/2026-11-17_22-02*_run.csv`, the `curve`
  lines.
- Host tests: `test_path_carry`, `test_path_front`, `test_steer_drift`,
  `test_along_track`, `test_chain_centring`; the posts, `test_posts`; another venue,
  `test_light`, `test_front_learns` and, on the recordings, `test_another_venue`.
- The fast simulator and its scripts are local (`temp/fastsim/`, README there;
  not in git): it builds on ratasim's chip sources, so its place is ratasim.
