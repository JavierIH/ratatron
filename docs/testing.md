# Testing on the robot

What has been verified on the robot (and in the simulator), with numbers, and
how the 16x16 parts are tested without a 16x16. Open problems: docs/ISSUES.md;
the test layouts: docs/mazes.md.

## Next robot session (plan)

1. The firmware of after 12-25 (`competition`), a minute: layout E, the robot at the
   start; `GOAL 3 2`, `LOG 2`, `MODE 1`, `START`, then `MODE 2 6`, `START`. `End: OK`
   twice, 31 actions, the race to the goal in ~3 s (`t=` in its first `route` line).
   It is what ran that day, its two winning values as defaults instead of by `TUNE`.
   `ERASE` when done: the goal goes back to the centre.
2. By `docs/roadmap.md`: the large maze (a long stretch), with it the two ways to
   search compared and the legs at 600.

## Robot session of 12-25 (results)

Flashed `practice` 20:02 (develop 5b8c2a2: the races' position rules, the light and
the posts of 12-23 and 12-24, with their temporary knobs), on layouts E, J and F.
Log `software/logs/2026-12-25_20-19-00.log`, recordings
`software/calib_data/2026-12-25_*`. Two searches, 12 races there and back, three
straights along posts and 20 laps: all of them ended where they should, no touch, no
`!!`. One race on E and all of J filmed from above with a phone: with the camera
solved from the floor's lines and the posts, and the robot's outline fitted to each
frame, that is where it really was, within ~1 mm. The videos are not in the repo.
In every table, mm left of the centre line.

1. Health: the stack never used 3124 B at boot, 2412-2476 after races; SysTick worst
   477-508 us, the recorder on; flash writes 56-64 us a halfword. The worst decision
   on the way 5.1 ms (1024 pops; 4.5 before the rules), none late.
2. The search on E: 31 actions, the map right, cost 54. Its 13 `front aligned` all
   went forwards, 5.2 mm (median): the legs stop where the front pair reads 92 and it
   goes on to 88. `calib --turns`: its turns in place miss by -0.5 +- 0.4 deg per 90,
   sd 1.5, so `TURNTICKS` 403 stays. Learnt: light -5 to -3 counts, front 0 mm.
3. The rules on and off, race 2.4 with `CAL RUN`, as the robot read it (the
   recordings of 09-26 to 11-17: 11.3 rms):

   | | after curves 1-6 | rms |
   |---|---|---|
   | every rule, from the centre | -6, +3, +3, 0, -5, -10 | 5.6 |
   | every rule, from 20 mm behind it | -6, +9, +9, -4, 0, -2 | 5.9 |
   | without the wall ahead, from 20 mm behind | -13, +10, +6, -3, -4, -3 | 7.4 |
   | the races before, from the centre | +6, -1, +13, +2, +13, -3 | 8.0 |

   So the wall ahead takes off half of what a bad start costs at the first curve,
   and the rest what the later ones did.
4. Speed, on E's staircase of six curves (`t=`: until it rests at the goal):

   | race | its nose in the goal's cell | `t=` | rms after curves |
   |---|---|---|---|
   | 2.4 | 3.79 s | 4.29 | 5.6 |
   | 2.5 | 3.02 s | 3.49 | 5.4 |
   | 2.6, chains of curves at 400 | 3.04 s | 3.36 | 4.4 |
   | 2.6, at 480 | 2.62 s | 3.11 | 3.6 |
   | and `RACE_ACCEL` 2500, three times | 2.58, 2.59, 2.58 s | 2.90, 3.10, 2.98 | 6.7, 5.4, 5.5 |
   | 11-17: 2.6, at 400 too, `ACCEL` 2000, twice | 3.07 s | 3.43, 3.62 | 6.6, 8.2 |
   | 11-17: at `ACCEL` 3000, twice | 2.99 s | 3.38, 3.43 | 15.2, 11.9 |

   At 2500 the first straight stayed parallel to the walls (-0.7, +1.6, +0.7 deg; at
   3000, on 11-17, 5-6 deg of slip). By the video, the last of the three was -1.9, +0.1,
   +8.8, -2.2, +0.1 and -2.7 off after its curves, 3.9 rms: it read itself (-5.7, -1.4,
   +7.6, -5.2, -2.7, -7.1) ~3 mm to the right of where it was.
5. The posts, on J: from (0,1) to the east, `CAL STRAIGHT 3 450`, by the video at each
   post:

   | | posts 1, 2 and 3 |
   |---|---|
   | without them, 10 off and a little turned | +10, +13, +16, on to +17 at the stop |
   | with them, the same start | +10 -> +1 |
   | with them, turned 5.5 deg to the left | -3 -> +14, and parallel from there |

   The last one would have ended ~50 mm off, against the wall. At 450 a post reads
   4.4 mm nearer than a wall would, not 8: the robot stays short of the centre line,
   never past it, so `STEER_POST_NEAR_MM` stays.
6. The search on J: the goal after 11 actions, back after 19. Races 2.5 and 2.6
   clean (`t=` 1.85 and 1.66 s): along the posts at 900 they came from 6-8 mm off to 1-2.
   The worst seen in the day was there: the way back of the 2.6 went to 16 mm off at 600
   and rested 12 mm off and 4 deg turned.
7. `CAL LAPS 20 480` on F, at 900 / 480 and `RACE_ACCEL` 2500: 80 curves and 34.3 m in one
   move, 55.7 s, `end=IR`, never more than 3.23 deg behind (11-17: 9.5, 14, 7.7 and a
   `SLIPPED`). After its first 8 curves, 5.1 rms. The front pair's error it learnt before
   curves went to -9.8 mm, with 80 to the same side: +0.6 to +3.1 in the races.
8. Decided: chains of curves at the route's speed (their limit deleted), races speed up
   at 2500, the temporary knobs deleted (`CARRY`, `FRONT_CURVE`, `FRONT_LEARN`,
   `STEER_DRIFT`, `LIGHT`, `POSTS`, `ALIGN_REF`, `RACE_ACCEL`, `CURVE_CHAIN`,
   `CURVE_PRE_SLIP`, `CURVE_PRE_V0`). The references stay: by the video a robot in the
   middle of its cell reads 85.5 +- 1 in front (12 stops, `FRONT_WALL_REF_MM` 88) and SL 91
   / SR 74 at the sides (89 / 76): 2-3 mm, the front's learnt anyway.
   That firmware against the one flown, with the two values: the same to the last digit
   in 3156 simulated races and 526 searches.

## Robot session of 11-17 (results)

Flashed `practice` 21:47 (develop b2ef029: the curves' 2 deg clamp, chains
of 3+ curves at 400, the races' arrival check, the RAM savings), layout E.
Log `software/logs/2026-11-17_21-48-02.log`, recordings
`software/calib_data/2026-11-17_*`. Details: `faults/race-slip-2026-11-17.md`.

1. RAM: `STATUS` at boot, stack never used 3292 B (expected ~2.7 KB).
2. `ratatron connect` (RFCOMM socket, no rfcomm0) and `ratatron send`
   attached to it: every command of the session went through them.
3. A search after `ERASE`: `End: OK`, 31 actions, no "!!", fast path cost
   24, the staircase; planner worst 4.6 ms (1024 pops), late 0.
4. Race 2.4 with dirty wheels: into the inner post of the last curve
   (`end=WALL`, `BLOCKED at (3,1)N`); the arrival check stopped it as meant.
   Wheels cleaned: 2.4 at 400/300 and 800/300, 2.5 once, 2.6 four times,
   all `End: OK` both ways; the chains at 400 as expected (`v=900/400`).
5. At 900 with `ACCEL` 3000 the run-up slips: the encoder heading 5-6.5
   deg off the walls, 2.5 entered the last straight 22.7 mm to the inside.
   `ACCEL` 2000: -0.4 deg, entries -0.6 / +10.4 mm, the same time to the
   goal. Since then the races' limit (`RACE_ACCEL_MM_S2`; 2500 since 12-25).
6. The IR at an angle: in (3,0) (walls south and east), one slow 90 deg turn
   (`TURN 50`, `CAL TURN 1`, back with `CAL TURN -1`; it came back square by
   eye), against the simulator's model at the cell centre: SL/SR within 3
   mm from 0 to 75 deg (SR -5/-8 at 75/90), FL/FR a steady -6 to -9 mm at
   30-90 deg (the angle shape is the model's). Out and back agree within
   2 mm (the model's IR delay holds). The fronts' -6 to -9 is the front
   calibration, ~-6 mm without the placement (`CHECK` of 10-08), plus
   1-2.5 mm of placement: `faults/front-ir-offset-2026-11-17.md`. Script: the session's scratchpad `irangle.py`
   (a sweep through `real_ir_check`'s `load`/`predict` at a fixed pose).

7. Long routes on layout F (`CAL LAPS 20 V`, 202 cells and 80 curves in
   one move, `ACCEL 2000` set by hand). The printed `dist=X/Y` is X
   against the IR-aimed end Y, not the plan: the plan is `path.c`'s length
   (300: 33874.6, 400: 34153.8, 480: 34434.6 mm). Where the wall turned
   up against the plan: 300 +4.9 mm, 400 +14.7, 480 +5.6 (all `end=IR`,
   worst heading tracking 9.5 / 14 / 7.7 deg). A first try at 480 ended
   `SLIPPED` after 18 curves (19.9 deg, no touch); repeated, clean. Not dust,
   as first written here, but the heading the curves threw away at once, 13 deg
   3 s before (`faults/race-position-2026-12-23.md`, section 1). Rolling, the
   encoders lose ~5 mm in 34 m; the along-track error of the races comes
   from slips. The same reading on E's races (Y against the plan): 900/400
   at `ACCEL` 3000 +23, +30, +30 (the `FRONT_LATE_MAX_MM` clamp: ~50 mm
   overcounted in the run-up), at 2000 -10 and -1; the returns at 600/300
   -19 to +12.

## Robot session of 11-13 (results)

Flashed `practice` 20:11 (the audit of 11-11, the wall-end hold,
`IR_DELAY_MS` 22), layout I with a wall east of (0,0), some dust on the
floor. Log `software/logs/2026-11-13_20-12-41.log`, recordings
`software/calib_data/2026-11-13_*`. No "!!" line but the one step 3 asks for.

1. Wall ends (`docs/faults/centring.md`, section 12). The 10-08
   `SLIPPED` case, `CAL STRAIGHT 2 300` from (1,2) east right after
   `CAL CURVE 1 300`: `end=IR`, err 1.73 deg (10-08: 15.67). Row 2 past
   its wall ends, 3 cells at 300/450/600/900 and 300 again: err
   2.10/2.31/2.55/1.84/2.06 deg, all `end=IR` (10-08: 4-12). Crooked
   starts by hand: ~30 deg at 300 centred within a cell (+9 mm -> 0, the
   centring asked 32 deg), ~20 deg at 900 within two cells (+13
   mm at worst), no touch. One start far more crooked (FR 130 at rest, SL
   146 / SR 182: no side within `SIDE_WALL_TRACK_MM`) got no centring at
   all and stopped on the front wall after 114 mm (`end=WALL`, it touched).
2. A search: `End: OK`, map right, 6 cells, 4 legs `end=IR`, err <= 2.34
   deg (10-08: 11.7), planner worst 4.3 ms, late 0. Race 2.4 three times
   and 2.5 twice, there and back: every route `end=IR`, err <= 3.6 deg,
   distances within 6 mm between runs (2.4: 867.5-873.4 mm, 2.5: 876.2
   and 876.6). 2.5 printed `pace=95%`: out of PWM at 900 (the battery,
   see below). `STATUS` after the races: SysTick worst 444 us (issue 19).
3. Races only read the map: no "Map saved" in any race, the free slots
   and `MAP` as after the search. A wall piece between (2,2) and (3,2),
   `MODE 2 4`, `FAST 400`: `end=WALL` at 685 mm, stopped in (2,2) at FL
   79 / FR 95, `!! FAST: BLOCKED at (2,2)E`, `End: FAILED`; `MAP` without
   that wall, nothing saved. Piece out: race 2.4 ran clean.
4. `CONT OFF`, `LOG 2`, a search after `ERASE`: the 10 `forward 1:`
   lines' `sides=` all match the walls of their cells (11 10 | 11 11 10 |
   11 11 01 | 11 11), map right.
5. The doubtful front: in (3,2) facing the east wall, yawed ~40 deg
   towards the open south: FL 83 / FR 156, `front=? left=? right=0` (in
   (2,2), walls on both sides, a yawed robot's other front sensor finds
   the side wall: `front=1` at 30 and at 45 deg, which is right).
6. The followers' own map: `STEP ON`, `MODE 2 1`: goal after 5 actions,
   then down column 3 and along row 0 (cells the search never visited),
   `STOP` at (1,0)W. `MAP` and `STATUS` as before it (6 cells visited,
   fast path cost 11, the same free slots). Stack never used: 1632 B
   (1856 after the search; 2232 at boot).

The battery: no voltage reading, so the PWM tells. Cruising at 300 the
motors asked 354/307 (10-08: 311-350 / 284-314), at 900 948/927 (10-08:
863-914 / 846-899): ~5 % lower than on 10-08. At 900 the path slowed to
the robot's pace (`pace=95%` in race 2.5, 90 % in the crooked 900
straight), following within 3.6 mm. The flash log was full at the end (5
saves: 2 searches, `ERASE`): the next power-on compacts it.

## Robot session of 10-08 (results)

The plan of 10-06, flashed `practice` 18:58 (KP 8 / KD 0.6), layout I
with a wall east of (0,0). Recordings `software/calib_data/2026-10-08_*`.

1. Boot: no "!!", stack 2240 B free, SysTick worst 5 us at rest.
2. Lighting, `CHECK` three times (centred, ~10 mm left and right): FAIL
   every time, and not for the light: the side sensors' "open" headings
   are not open (`docs/lighting.md`, validation 1).
3. IR delay, turns: wheels cleaned first (the user saw short turns);
   `CAL TURN 4` facing a wall left FL-FR unchanged: exactly 360 deg
   (encoders 357.2). Ten `CAL TURN` +-1: FL 0 (0-4), SL 4 (0-8), SR 0
   (0-4) ms, as expected.
4. IR delay, approaches: 8 runs at 100-900 mm/s, all `end=IR`; FL
   16-24 / FR 24-32 ms at 600-900. `IR_DELAY_MS` 50 -> 22
   (`docs/measurements.md`; issue 20 closed).
5. Centring: crooked starts of 21-39 deg at 100-900 both ways, 36 mm
   off-centre at 300/900, 180s at 600/900: all centred within 1-2 cells,
   no touch, no weave (`docs/faults/centring.md`, section 9). But the
   wall ends kick the heading (4-12 deg), and once it was a `MOVE_SLIPPED`
   (section 10).
6. Curves: `CAL CURVE` +-1 at 300 and 400, exits 2.3-5.1 mm off, no
   left/right bias.
7. A search: `End: OK`, map right, legs `end=IR` within 1 mm; after it
   SysTick worst 424 us, flash writes 56-64 us a halfword (9 ms), planner
   worst 4.3 ms (1024 pops), late 0. Races not run: they wait for the
   fix of the wall ends.

## Validation history

### Status up to 2026-09-26
Verified on the PC simulator (hundreds of random 16x16 and 4x3 mazes, with and
without sensor noise): searches always complete, the verified speed-run path
is optimal with perfect sensing, and nothing crashes (also with 20% of side
readings doubtful). The speed control is tested on the simulated robot
(exact distances and angles, centring from bad starts, +-20% model errors).
On the practice maze with the speed control: search + return in 19.4 s at
SPD 600 (22.3 s at 400), the same map every time and no doubtful wall;
3-cell straights at 700 mm/s stop within ~2 mm of the front-wall reference
and centre (900 works but runs out of PWM at the end of the acceleration);
turns within 0.2 deg each (TURNTICKS 405); FRONT_SQUARE_OFFSET_MM confirmed
with CAL NOISE (-15.4).

Smooth curves on the robot (practice maze): the first speed run at FAST 700
/ CURVE 400 drove the 9-cell route with 4 curves (a U-turn included) in one
move, 3.14 s to the goal, tracking within 2.7 mm / 2.6 deg, and the IR stop
at the goal landed 0.5 mm from the encoders' plan after 1.49 m; the return
at 600/400 took 3.27 s. Six CAL CURVE at 300 mm/s: the curve itself turns
89-90 deg on the encoders and, with the maze's lateral bias taken out
(two left and two right between (2,0) and (3,1)), ends 1.6 +- 3 mm early:
CURVE_PRE/POST/ANGLE stay at 0/0/90. The heading offset the centring holds
through a curve (up to 3.2 deg in these tests) is its learned bias, the
misalignment of the encoders' frame: in the one test where it could be
checked (start heading measured on a wall, 3.35 deg off) it put the robot
into the curve within 0.1 deg of the corridor, and the exit came out centred
once the maze's lateral bias was taken out. Keep holding it. Raising the
speeds (practice maze, 9 cells, 4 curves): CURVE 400 / 450 / 480 (478, the
motor cap) reached the goal in 3.28 / 2.98 / 2.79 s, FAST 900 in 2.74-2.92 s
(3 of 3 clean). Motors that cannot keep up (a low battery) used to fall
24-42 mm behind the reference at FAST 800-900 in the simulator, and as the
curves follow the reference's distance they started early and cut inside.
The reference now slows down while the robot lags (`PATH_LAG_*`): on the
robot at FAST 900 with `TUNE MOTOR_SCALE 0.8` (the motors get 80 % of the
PWM, as with a LiPo at its cutoff) the run slowed to 81 % where needed,
stayed within 4.1 mm of the reference and took 2.84 s instead of 2.76, as
the simulator predicted (4.3 mm, 78 %). Defaults FAST 900, CURVE 480.

Search legs (straight on without stopping, the default): on the robot on
the practice maze and on layouts B and C (the 4x3 rearranged; goal (3,2)):
maps right; layout B 7.4 s against 8.5 s stopping in every cell, its speed
runs 1.48-1.69 s and clean, IR stops within 3.5 mm of the plan. 1-cell
legs left some sides doubtful (fixed by `SEARCH_SIDE_FROM_MM` 20, not yet
on the robot). Still to validate: long straights.

Layout C (2026-09-26; route 1R1L1R2, a staircase of three curves in
consecutive cells, then 2 cells along the north border): the speed run
drifted onto the north wall on the last straight, scraped it, and wedged
turning at the goal. Reproduced in step mode (IR at the goal): it arrived
yawed 5.5 deg and 24 mm off-centre. Cause: the start was 8-12 mm off-centre
(where the search's final 180 turn left it) and the centring's integral
learned that as ~5 deg of bias in the first cell (the simulator reproduces
3.3 deg for 10 mm), then aimed the last straight at the wall. With
`TUNE BIAS_WIN 0` (no integral) the same run arrived square, 17 mm off.
Fixed by the bias observer (not yet on the robot). Also measured: single
curves at 478 mm/s turn ~2.4 deg less than the encoders say (4.9 for a
right plus a left; single measurements scatter +-3 deg), and one exited
12 mm wide; at 300 mm/s they matched. Not compensated yet: re-measure with
`CAL RUN` on the staircase once the observer is on the robot.

Layout D (2026-09-26; route N 2 cells, E 3 to the goal): two searches with
`CONT ON` at 450 mm/s made the same 13 actions and the same map; every leg
(2 N, 3 E, 3 W, 2 S) decided its next cell in time and ended on the front
wall 0.3-0.5 mm short of its target, tracking error <= 1.7 mm / 2.7 deg.

## Getting ready for the 16x16 without a 16x16

The robot has only driven the 4x3 practice maze. What changes in a 16x16,
and how each part is tested without one (issue 11).

### What is the same

The firmware is the same code: the map, the planner and the flash record
are sized 16x16 in every build (`PRACTICE_MAZE` only changes the goal), and
the Bluetooth traffic per cell is the same (a whole 16x16 cycle is ~14 KB of
telemetry and log, spread over minutes). The strategy is tested in the
simulator: `make -C firmware/test/host` runs 600 random 16x16 mazes (search 47-111 s
simulated, every one verified optimal with perfect sensing).

Real competition mazes: `host_tests --mazefile` over the 520 classic
16x16 of github.com/micromouseonline/mazefiles (APEC, All Japan, UK...):
every search reaches the goal and gets home, every speed run is clean, no
crash, with perfect sensing and with 3 % noise; searches 181 s on average
(simulated). 3 of 520 end on `OPTIMIZE_MAX_STEPS` (400) short of the
optimum: japan2000 170 vs 168, alljapan-030-2009-exp-fin 163 vs 161,
uk2026-minos-classic 228 vs 214 (+6.5 %); 800 reaches it in all three, ~1
min more of search in them (the other 517 finish under 400). Set to 800
(09-27, next flash).

### What changes, and the test for each

1. **Decision time in the search legs** (CPU). Each cell decided on the way
   must be ready within `SEARCH_LATE_MARGIN_MM` (8 mm, 17.8 ms at 450). The
   worst 16x16 decision pops 3811 planner states, the practice maze's 3072
   (`host_tests --timing`), so a practice search measures it: the robot
   prints `decisions on the way: N, worst X us (P pops), late L` after
   the run. Cost a pop = X / P. Real mazes are worse than random ones: the
   worst decision in the 520 pops 5144. `ratatron cycles` (emulated
   M3, a cycle model) gave 235 cycles a pop, ~17 ms for 5144: no margin.
   The planner's loop was rewritten (same results: transcripts and the 520
   mazes identical): 133 cycles a pop, ~9.5 ms + the rest of the decision.
   If the robot still reports late ones: `TUNE LATE_MARGIN`.
   Measured (09-27): 1024 pops 4493 us (layout E), 3072 pops 13001 us
   (layout G, the OPTIM -> RETURN decision: 3 plans), so 4.15 us a pop
   and ~240 us fixed: 2.25x the emulator's model (the 1 ms control
   interrupt takes a large share of the CPU). The 16x16 worst: ~21.6 ms,
   ~4 ms late at 450: the reference has begun braking and the leg dips
   ~12 mm/s before the path grows again. Harmless; kept.

2. **Long straights: the distance scale and the drift.** A 16x16 has
   straights of up to 15 cells (2.7 m); the speed run places each curve by
   the encoders alone (no correction on posts), so a 1 % scale error puts
   the curve 27 mm off. Needed: under 0.3 % (8 mm in 2.7 m). Test on a flat
   floor with the same grip as the maze, no walls, 3 m clear:
   `CAL STRAIGHT 15 300`, then 450, 600, 800 (never higher before the lower
   ones are clean). Measure with a tape the distance travelled (start mark
   to the same point of the robot) and the sideways offset at the end.
   Scale: `TUNE TICKS_MM` (9.05 now; travelled short -> lower it). Drift:
   `TUNE WHEEL_DIFF` (~1011 x WHEEL_DIFF deg per metre). Write the result
   into `robot_config.h`.

3. **Long straight then a curve** (needs walls). With spare wall pieces
   outside the 4x3 board: a corridor as long as they allow, ending in an L.
   Without them: the longest the board gives, 4 cells along a row then a
   curve.

4. **The 2x2 goal, open inside, one entrance** (layout H, `docs/mazes.md`).
   On the 4x3: a layout with a 2x2 block without its inner walls (and without its centre post, if it
   comes out), one way in, `GOAL x0 y0 x1 y1` on it. Tests sensing and
   centring with no side walls, the 4-cell goal and the speed run into it.
   Done 09-27 (layout H, `GOAL 2 1 3 2`, centre post in): the search
   reached (2,2) after 5 actions, verified the path from there without
   entering the block and was back in 11 (8 decisions on the way, worst
   4474 us, none late). Races 2.4 and 2.5 there and back: `2R2` in one leg,
   the stop in (2,2) on the encoders with only the north border in view
   (err 2.7/2.8 mm, 4.0/3.0 deg; the 180 turn absorbs it), the return
   `end=IR`, err <= 2.3 mm / 3.6 deg. No "!!" except "flash full" (no
   power cycle after `ERASE`: the map stayed in RAM). The speed run stops
   in the goal's first cell, so the open interior is only seen, never
   driven, as it will be in the 16x16.

5. **Endurance.** A 16x16 session drives 3-4 min (search, speed runs,
   returns). On the practice maze: a search, then races 2.4 and 2.5 back to
   back for 5 min without touching the robot: "!!" lines, tracking error
   at the stops, the pace of the runs as the battery drops.
   Done 09-27 on G (12:54-13:04, a 4 min pause in the middle): a search
   (23 actions, 14 decisions on the way, none late) and 20 races alternating
   2.4/2.5, all `End: OK`, every stop `end=IR`, err <= 2.8 mm / 3.5 deg, no
   stall or clock line, stack 1316 B never used. No pace drop: 2.5 to the
   goal 2.58-2.87 s, 2.4 3.14-3.38 s, the first and the last alike. Found:
   selecting a race sets FAST/CURVE, saved in the map's record, so each
   switch of race wrote a record: the six slots were gone after three
   races ("!! flash full", harmless: the map stays in RAM). Fixed in
   a6d42d2 (not flashed yet): the run's end writes only a changed map.
   Until then, one race preset per power-on (the boot compacts). One flash
   wedge on those writes, cleared by the HSI restart (`docs/faults/freezes.md`,
   n=3).

### Results (09-27, issue 11)

From the issue's entry, as it stood:

Flashed 09-27. Decision time measured: 4.15 us a
pop (1024 pops 4493 us on E, 3072 13001 us on G), so the 16x16 worst
(5144) ~21.6 ms vs 17.8: ~4 ms late, which only dips the leg ~12 mm/s
(the path grows while braking); kept. Test 5 endurance done 09-27 on G:
search + 20 races 2.4/2.5 clean, no pace drop. Flashed again 09-27
(a6d42d2 map-only saves, OPTIM 800, KI 16): test 3 on the ring (layout
I) done: search 13 actions, 0 "!!", worst decision 4473 us; races 2.4,
2.5, 2.4 route `2R3` in one leg both ways, `end=IR`, err <= 3.8 mm /
2.9 deg. The first two saved (the goal's walls' evidence +1 -> +3), the
third did not despite the preset switch (test_races_settle_map). Test 4
(goal block, layout H) done: search 11 actions, races 2.4 and 2.5 clean
(`2R2` into (2,2), `end=ENC`, err <= 2.8 mm / 4.0 deg). Test 2 on the
room floor along a baseboard (SR, 2 x `CAL STRAIGHT 10 300`): this floor
reflects into FR (~70 mm always) and SL (40-60 in patches), a phantom
left wall that swayed the centring; to the baseboard alone -8..+16 mm.
The user wants oscillations checked, not the distance. Robot left on
defaults, goal (3,2), map erased. Next, if repeated: baseboard on the
left (SL on it; SR stayed clean there), 300/450/600/800.
09-27: the default build is now the 16x16 one (goal 7 7 8 8; 4x3 =
`pio run -e practice`), and `ERASE` / mode 3 restore the build's goal.
Flashed 09-27 (50b4be9), checked on the desk: boot goal (7,7)-(8,8);
`GOAL 3 2` + `SAVE`, `ERASE` -> (7,7)-(8,8), still so after `RESET`.
To practise on the 4x3 with it: `GOAL 3 2`, then `ERASE` when done.
Next flash: defaults KP 0.5 KI 20 (validated on races 2.5/2.6 09-27;
until then they are in the saved record, `SAVE` after setting them),
and the options removed on 09-30 (issue 16: no test needed).
The 149 ms decision on the way (goal unreachable, log
2026-09-27_19-11-58) is the map repair inside a leg: explore_next ->
plan_explore -> telemetry_map(), whose uart_wait_space() waits ~140 ms
for the 9600-baud UART (the 2001 pops are ~8 ms). Fix: issue 15 (a).

### Competition day checklist

- Goal: the default build is the competition one (goal 7 7 8 8; the 4x3 is
  `pio run -e practice`). A flash with another default goal ignores the
  saved record (the map and parameters go).
- `ERASE` (or mode 3) before the first search in the competition maze: it
  also puts the goal back to 7 7 8 8 (after any `GOAL` used to practise).
  `STATUS` must show `goal (7,7)-(8,8)`.
- Battery full; `STATUS`: no "!!", stack margin, flash slots free.
- The light and the walls, by eye (`docs/lighting.md`): `IR` with the robot held
  up, nothing within half a metre ahead or to the sides: the four `raw` at 20-30, as
  at home. What is over that is the venue's light: the robot learns it, and
  walls that reflect more or less, in each run (simulated: up to ~200 as at home;
  over it, or with a strong lamp from one side or the sun on part of the maze,
  shade it). After a reset (`light 0`), in the start cell facing north it must
  read FL and FR above ~220 mm, SL ~89, SR ~76. After the search, `IR` again:
  note its `light` (0 to 15 at home) and the `raw`; no venue has been measured
  yet. A reflective floor reads as walls too (a room floor gave FR ~70 and SL
  40-60 in patches, a phantom wall the centring follows).
- With time for a trial search there: `LOG 2` before it, then `ratatron calib
  --turns` on its log. If it says another `TURNTICKS`, set it before the
  search that counts (another floor; 2 % off, three times as many fail).
- `CONT ON` (default). Mode 1, then race 2.4 (800/300), for a time that counts, and
  with it clean 2.6 at once (900/480): 1.1 % sooner than going through 2.5 (1046
  simulated competitions of 7 minutes, 99.7 % of the races get there either way), and
  clean in all its runs of 12-25. If 2.6 fails, 2.5 (900/400). With time for one race
  only, 2.6. Race 2.3 (no curves) if the curves fail.
- After an abort: the robot at the start facing north, `HOME`, `START` (or
  START on the button).

## IR delay tests

Done 10-08 (session above): FL 16-24 / FR 24-32 ms on approaches at
600-900 mm/s, 0-8 ms on turns; `IR_DELAY_MS` is now 22. The plan as it
was:

The firmware pairs the front readings with where the robot was
`IR_DELAY_MS` (50 ms) earlier (the wall tracking at the end of straights,
the search legs' front decisions, `SEARCH_LEG_SPEED_MAX`); the centring
assumes nothing, and the simulator gives the side IR 8 ms
(`SIDE_IR_DELAY_MS`). The only measurement behind the 50 is a front wall
approached at 400 mm/s (docs/measurements.md). `software/ratatron/calib/analyze.py
--delay` measures every recording at hand (all of them up to 10-05):

| Method | FL | FR | SL | SR |
|---|---|---|---|---|
| in-place turns (median, quartiles) | 4 (0-8) | 8 (4-12) | 4 (0-8) | 4 (0-4) ms |
| wall approaches (median, quartiles) | 18 (10-26) | 34 (28-40) | - | - ms |

- In-place turns: each reading against the encoder angle over the first 25
  deg, delayed d; only readings that really move with the angle count (at
  least 0.5 mm/deg). No translation, so no calibration offset or slide can
  mimic a delay.
- Wall approaches: the front readings against the true distance (the final
  reading plus the encoder distance still to go), delayed d. A scale error
  of the calibration, or the robot sliding with its wheels stopped (which
  the encoders do not see), also shows up as delay here. The motors
  short-brake at 0 (TB6612FNG), and coasting is counted by the encoders.

On the robot (no flash needed; short batches for the battery):

1. **Turns** (all four sensors). In a cell closed on three sides, centred
   front to back and side to side, facing the open side: `CAL TURN 1`,
   `CAL TURN -1`, five each (recorded every 4 ms). The fronts need a wall
   within ~200 mm during the first 25 deg, the sides one within 130 mm.
   Expected: 4-8 ms for all four.
2. **Approaches** (front sensors). Layout I, row 2 (or row 0 without a
   wall east of the start), from a corner cell:
   `CAL STRAIGHT 3 <v>` onto the end wall at 100, 300, 600 and 900 mm/s, two
   runs each. A real delay keeps the same ms at every speed; an offset or a
   slide keeps the same mm, so its ms falls as 1/speed.
3. **Slide** (only if 2 points at one): the 600 mm/s runs again with `ACCEL
   2000`; a slide shrinks with gentler braking, a delay does not.
4. Then `ratatron calib --delay software/calib_data/<new>*.csv`.

If the front delay is not 50: try it live with `TUNE IR_DELAY <ms>` and
check the stops on end walls (`end=IR`, FL/FR ~85/101 squared, err a few
mm) at 300-900 before writing it into `robot_config.h`; the search legs'
speed cap (`SEARCH_LEG_SPEED_MAX`, set from the 50) can then be revisited.
