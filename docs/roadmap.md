# Roadmap (2026-11-11, updated 2026-12-24)

Where the firmware stands after the audit of 11-11 and what to do next,
in order, to make the robot more robust, the code simpler and the runs
faster. Every number is from the simulator on the 523 classic 16x16 mazes
of `micromouseonline/mazefiles` (perfect sensing unless it says noise)
or from the robot session it names. The history is in `review.md`; the
state of each issue in `ISSUES.md`.

## Where it stands

- Simulator: 523 of 523 searches end with the optimal path verified,
  182 s on average; 0 searches fail in 4184 with 3 % noise (4 before
  11-11); the race's route to the goal takes 17.5 s at 900/400.
  `make -C firmware/test/host`: 10959 checks; tools: 43 tests.
- Robot: flashed 11-13 (`practice`) with all of it, and validated that
  day (`docs/testing.md`, session of 11-13): the wall-end hold of the
  centring (GitHub issue #1), `IR_DELAY_MS` 22, races that only read the
  map, the audit's A3-A5, the doubtful front, the followers' own map.
- Races, since 12-23 on the branch `race-speed`, still to run on the robot:
  they correct their place along the route and, like the search, centre
  themselves by the posts where there are no side walls
  (`docs/faults/race-position-2026-12-23.md`).
- Sizes on it: `competition` RAM 48.4 %, flash 88.4 % (7.2 KB free);
  `practice`/`dev` RAM 80.1 %, flash 97.5 % (1.6 KB free; the knobs of the
  next session go after it).

## Rules that hold (do not break them)

1. No entry of the race menu changes the map or writes the flash
   (`test_races_only_read`). A race that finds a wall on its verified
   route ends there: the pose is wrong, not the map. Only the search
   records walls, and only the search and the console save.
2. A reading that is not sure is not recorded, neither as a wall nor as
   open (sides and front).
3. The pose moves only with a confirmed move; anything else ends the run.
4. Nothing erases the flash during a run; saves happen at rest.
5. A new constant or knob needs a measurement; one that stays neutral
   after its test is deleted, and so is a path that was superseded.

## 1. Robustness

In order. The first two are worth more than any new code.

1. **Validate on the robot what only the simulator has seen.** Done
   11-13: one flash, steps 1-6 of the session all passed.
2. **A large maze.** The robot has never run more than the 4x3
   (issue 11). Two things only a long run shows:
   - the decisions on the way. On the practice maze the worst took 4.3-4.6 ms
     for 1024 pops (10-08); the worst on the real mazes is 5144 pops, ~16.5 ms
     estimated (139 cycles a pop on the emulated chip, 1.3 ms more a decision, and
     SysTick's third of the time): 7.5 mm at 450 mm/s of the 8 mm
     `SEARCH_LATE_MARGIN_MM`. Simulated with that time (12-24, 41 mazes, 11594
     decisions, 3787 pops the worst): none late to go straight on, and as many
     searches fail as without it (3 and 4 of 1052). After a search the robot must
     print `late 0`; if not, raise `TUNE LATE_MARGIN` before touching the planner;
   - the heading over long straights and many turns (no gyro): `LOG 2`,
     the `err=` of every stop.
3. **Record every competition run.** The race 2.4 crash at OSHWDEM
   (issue 17) has no log, so it cannot be explained. `ratatron connect`
   running and `LOG 2` at every run; a crash with a log is a fix.
4. **The venue's light and walls.** The cubics are this house's: the IR have no
   ambient subtraction, and walls that reflect 15 % less read 10-15 mm farther.
   Since 12-24 the robot learns the difference between two walls and takes it off
   the four sensors (`faults/race-position-2026-12-23.md`, section 5), in
   recordings and simulation only. Nobody has measured a venue: note the `raw` and
   the `light` of its `IR`. What is left is light that changes along the way, a
   strong lamp from one side or the sun on part of the maze: shade it.
5. **What noise still does** (3 % of readings wrong, far more than the
   robot's): 1 race in ~3000 stops at a wall on a passage two wrong
   sightings verified, and 7 in 6000 end at the start for a wall "seen"
   twice in front. Both end the race with the map untouched; a new
   search heals the first. Tried: races that trust only passages driven
   or seen three times (`EV_VERIFIED` 3) cost 0.03 s a race and leave 14
   of 523 routes not optimal; in 2092 noisy cycles neither setting had a
   failure, so there is nothing to show for it. Only if the robot shows
   the failure.
6. **The stack with a follower.** Races 2.1/2.2 keep the map's copy on
   the stack (292 B). Read 11-13 (`practice`): 1632 B never used after
   one (1856 after the search, 2232 at boot). Enough; nothing to do.

Not planned: a SysTick stop when the following error runs away while the
main loop blocks (never seen), a lock on the map (the test covers it).

## 2. Simplicity

Removed on 11-11: the races' exploring and saving (-170 B), `CHECK`
(103 lines, -1.7 KB), the pre-speed-control analyses of
`software/ratatron/calib/analyze.py` (127 lines), the Spanish left. What is left to
remove, each with what decides it:

1. **One way to search.** There are two: straight legs decided on the
   way (the default) and `CONT OFF`, a stop in every cell. In the
   simulator the legs are 4-7 % faster (30 random mazes of each kind:
   106.6 against 111.1 s on perfect ones, 49.3 against 52.8 on open
   ones): that is all they buy. After
   the large maze, keep one:
   - legs clean (`late 0`, the map right): delete `CONT OFF`, `forward()`
     in `search.c`, the sides' sampling in `run_path()` and the mode's
     tests (~60 lines, and the robot check of A4 with them);
   - legs not clean: delete the legs (`motion_explore()`, `explore_step()`,
     `path_grow()`, the leg code of `search.c`: ~200 lines) and take the
     5 %.
2. **The race menu.** Race 2.6 (900/480) was not repeatable (issue 12).
   If it still is not after the wall-end fix, delete it: the menu and
   `app_mode_t` (which keeps old numbers for the telemetry) get shorter.
3. **Knobs at their neutral value.** `TUNE` had 31 entries. To delete
   once their test is done: `STEER_HOLD` 0 (the old centring) when the
   wall ends pass on the robot. `CURVE_PRE`, `CURVE_POST` deleted 11-16;
   `CURVE_ANGLE` (90) stays: the curve's angle, its TUNE for `CAL CURVE`.
   Six more came 12-23, to compare on the robot without reflashing (the plan of
   `docs/testing.md` lists them); they go after that session, with
   `CURVE_PRE_SLIP`, `CURVE_PRE_V0` and `STEER_CURVE_KEEP_DEG`.
4. **The flash stress tools** of the `virtual` build (`TUNE STRESS`,
   `REVERSAL`, `HSI`): deleted 11-16 (no hardware change coming; up to
   e6df08a, `docs/faults/oshwdem2026.md` 2.5).
5. `motion.c` (905 lines) stays in one file (the user's call, 10-06);
   item 1 is what shortens it.

## 3. Efficiency

Where the time goes: a search is 182 s, of which reaching the goal and
coming back is 132 s and verifying the best path (phase OPTIM) 50 s; the
race is 17.5 s to the goal.

1. **The OPTIM phase is a choice, by the competition's rules.**

   | `OPTIMIZE_MAX_STEPS` | search | route at 900/400 | optimal |
   |---|---|---|---|
   | 0 | 131.7 s | 18.21 s | 251 of 523 |
   | 100 | 143.2 s | 18.07 s | 305 |
   | 200 | 166.2 s | 17.76 s | 420 |
   | 400 | 181.4 s | 17.49 s | 520 |
   | 800 (now) | 182.1 s | 17.49 s | 523 |

   The user's competition (told 11-13): 7 minutes for the search and
   the races together, the search time does not score. So 800 stays and
   no console setting is added. What the 7 minutes cost, on the 523 real
   mazes (`host_tests --mazefile` prints it):

   | `OPTIMIZE_MAX_STEPS` | longest search | over 300 s | over 420 s |
   |---|---|---|---|
   | 1 | 447 s | 6 | 2 |
   | 200 | 447 s | 7 | 2 |
   | 800 (now) | 447 s | 16 | 2 |

   A race there and back is ~50 s (5 s countdown, ~17.5 s, the return at
   600): the average search (182 s) leaves time for four, and 507 of 523
   leave two minutes or more. OPTIM moves 10 mazes (2 %) across that
   line and none across the 7 minutes; the two over 420 s are long on the
   way to the goal. With 3 % noise: 32 over 300 s, 2 over 420. If a maze
   turns out that long: the map is saved at the goal, so `STOP`, the
   robot to the start and a new search goes on from that map.
2. **The legs' speed.** `SEARCH_LEG_SPEED_MAX` 450 -> 600 takes the search
   from 182 to 161 s (300: 230 s). It was kept at 450 on 10-08 (robust
   before fast). To raise it: the decisions must fit (~10 mm at 600, over
   the margin's 8, so `LATE_MARGIN` up first) and the stops on a front
   wall must stay `end=IR` within 1 mm on layout D at 600.
3. **The races are at the hardware's limits.** Straights: the motors
   hold ~937 mm/s (`FAST` 900). Curves: ~480 by the motors, less by the
   grip. `ACCEL` 3000: 5000 slipped. The planner's costs are measured
   (`review.md`, step 2): 2/1 picks the best route in 198 of 200. What
   would still gain is diagonals, which the user dropped. Since 12-23, by
   what it gives to race 2.6 in simulation:
   - braking at 3000 and the position rules, -2.2 % (done, to validate);
   - chains of curves at 480 instead of 400, another -5.5 % (`TUNE
     CURVE_CHAIN 480`, to try: the reason for 400 was the drift the rules take);
   - a run-up at 2500 or 3000 instead of 2000, -1.1 or -1.8 % (`TUNE
     RACE_ACCEL`, if the floor holds it);
   - wider curves where a straight cell comes before and after (R 100 at 570,
     the same 40 mm to the post): -1.9 % over 526 routes. Not worth it: they
     start where the wall ahead just comes within reach, so they lose the rule
     that puts them in place.
4. **CPU.** A plan is ~2 ms (1024 pops), `curve_setup()` 2.1 ms at rest.
   In a race SysTick takes ~325 us a tick between walls and 220 in a curve,
   391 at worst (emulated chip, 12-24; 274, 205 and 339 before the position
   rules), and with the main loop's share of the same millisecond 561 of the
   1000 at worst; the 424-444 us of `STATUS` are the CAL recorder halving its
   buffer. Nothing to do unless the large maze says `late`.

## Order

1. The robot session (robustness 1): done 11-13. The next one, 12-23's
   races: the plan of `docs/testing.md`, then merge `race-speed`.
2. The large maze (robustness 2), then one way to search (simplicity 1)
   and the legs' speed (efficiency 2).
3. `OPTIM` (efficiency 1): decided 11-13 with the rules, 800 stays.
4. After the next competition: the logs (robustness 3), race 2.6, the
   stress tools, the neutral knobs.
