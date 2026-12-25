# Measurements behind robot_config.h

The numbers behind the constants that docs/design.md does not already give
(robot_config.h keeps one line per constant).

- Odometry: `WHEEL_TICKS_PER_MM` 9.05 from 1-, 2- and 3-cell straights
  measured with a ruler (4885 ticks ~ 540 mm). `TICKS_PER_TURN`: with the
  speed control 400 turned 355.3 deg per 360, 405 turned 360.8 right /
  359.4 left and the side readings did not move after 8 turns; at 403 the
  90s end ~0.4 deg short.
- IR delay: at 400 mm/s the front wall read 18 mm farther than it was;
  the position 50 ms earlier plus the reading matched it within 0.6 mm
  over a whole approach (`CAL STRAIGHT 3 400`). 22 since 10-08: 8
  approaches of `CAL STRAIGHT 3`, two at each of 100, 300, 600 and 900
  mm/s (`software/ratatron/calib/analyze.py --delay`), gave FL 16-24 / FR 24-32 ms at 600-900, the same ms at both
  speeds (a delay, not a slide or an offset; at 100-300 a 2 mm calibration
  error scatters them to 8-58); in-place turns 0-8 ms on all four. With
  `TUNE IR_DELAY 22` the stops read 92-93 (91.5-94.5 at 50) and the
  reference ends ~40 ms sooner. `FRONT_TRACK_MM` 170:
  tracking from 140, at 500 mm/s the robot learnt about the wall with ~20
  mm left, too late to brake if it was not where planned; beyond 150 the
  readings err short (the wall looks closer), so it brakes a bit early and
  the target recedes as they improve. `FRONT_TRACK_REF_MM` 92: aiming at
  94 itself ended 2-4 mm long (delay 50); with the delay at 22 the 116
  stops since 10-08 read 82-96, median 90 (by session 92, 90, 88, 87, 91).
- `FRONT_WALL_REF_MM` 88 since 12-23 (94 before): centred, the front pair reads
  85-88; 85.5 +- 1 by the video of 12-25 (12 stops, and SL 91 / SR 74 at the sides,
  for 89 / 76). In that day's search every alignment went forwards, 5.2 mm (13,
  median). 85.1 from the 75 real `CAL TURN +-1` facing a wall (the same wall
  read by the fronts before the turn and by a side sensor after it;
  quartiles 82-87, the six sessions' medians 83-87), 88 from the `CHECK` of
  10-08, 89 from 28 pairs of stops facing opposite ways. At 94 the
  alignment after a stop drove the robot backwards 64 times of 65, 5.4 mm
  (median), and the turn that follows left it off-centre: 1.07 mm per mm
  of reading, 7.8 mm from the readings 90-96 (45 turns). The side doubt
  stays at the same reading, 69 (`SIDE_CLOSE_MM`): ~17 mm past the centre,
  where the side beams (~70 mm ahead) reach the post (84 mm).
- Side centre readings, before the 09-27 rounds: 180 deg pairs gave SR
  87/65 and SL 76/101 (twice alike); centring on 84 kept the robot ~8 mm
  towards the left wall; hand-centred readings SR 76-80, SL 84-89.
- Search legs (set with the old 50 ms delay; at 22 the margin is wider,
  the cap stays: robust before fast): the front reads reliably under ~170
  mm, which with the 50 ms delay comes ~14 mm + 50 ms of travel into the cell (a wall reads ~135
  at the decision, none over `SEARCH_FRONT_OPEN_MM`). Up to ~500 mm/s that
  is before the decision; 450 leaves ~12 mm (25 ms) to spare. Faster, the
  robot would decide blind and brake harder at walls (at 600, ~4100
  mm/s^2; the wheels slipped at 5000).
- `FRONT_SQUARE_OFFSET_MM` -15: median of 44 IR stops on the practice maze
  (sd 5.7 mm), confirmed with `CAL NOISE` (-15.4, -16.2). `SIDE_YAW_DOUBT_MM`
  10 is ~8 deg of yaw.
- Motor model (`CAL STEP` 200/400/600, open loop): PWM = KV v + KS, first
  order, `TAU` 34-79 ms (shorter at higher PWM), no dead time; both wheels
  alike (393/393 mm/s at PWM 400). The battery changes KV; the loops absorb
  it. KS: 100 PWM ran at 73 mm/s, turns cruise 25 PWM above KV v.
- Loop gains, chosen on the simulated robot: ~5 Hz bandwidth, damping
  ~0.7, tolerant of +-20 % in KV and TAU; without the D terms it
  oscillated. `ROT_KP` 20 let the heading stick until 2-4 deg of error and
  then jump (S-curves); 40/0.6 on the robot: heading oscillation 0.83 ->
  0.35 deg rms, tracking error 3.9 -> 1.5 deg max; `ROT_KD` 0.8 took the
  lateral noise at 700 mm/s from +-2.0 to +-0.8 mm. Settling: 70 PWM never
  moved the wheels, 100 did; the integrals build that push within ~50 ms.
  `SETTLE_DEG` 0.5 waited 200 ms more per turn.
- Centring: `STEER_MAX_DEG` 8 could not even get parallel. The side IR
  step ~2.4 mm every ~16 ms and the heading follows its target ~50 ms
  late: KP 1 with 0.35 deg/mm (`STEER_CURVE_DEG_PER_MM`) and a 16 ms
  average made fast small S-curves (~5.5 Hz, +-2 deg); 0.2 and 32 ms are
  gentler (the simulator with a slower heading response agrees: heading
  error 3.8 -> 1.5 deg); 0.4 since 10-05 (with 0.2 a robot 35 deg crooked
  reached the wall: `docs/faults/centring.md`). `STEER_VREF_MM_S`: at 700 mm/s KP 0.7 weaved (1.0
  deg rms, 4 Hz), 0.5 did not (0.67), the same as KP 0.7 at 400. KP 1.0
  also weaved with `ROT_KP` 20.
- Side readings at wall ends (`STEER_JUMP_MM` 8, `STEER_HOLD_MM` 20;
  10-22, from the 62 `CAL STRAIGHT` recordings of 10-05 and 10-08): with
  both readings within 15 mm of the centred value, consecutive samples
  (2-8 ms apart) changed < 4 mm in 98.7 % of 13,989 pairs and < 8 mm in
  99.7 %; the rarer larger steps up were wall ends (+9..+19, then the
  side leaves range; +47 at the 10-08 `SLIPPED`). Crooked starts close
  in by 13-20 mm per sensor period, always downwards (the side read
  long). The edge readings after a wall end's first step last 5-16 mm of
  travel (74 events, 100-900 mm/s; the 10-08 one 123/145/119, then
  61-64), the same mm at every speed: a hold in mm, not ms. Replayed
  open loop through `steer_step()`, the worst 50-ms heading change past
  the first 250 mm fell from 23.7 to 3.1 deg at the 10-08 `SLIPPED`,
  15.8 -> 1.6, 11.9 -> 2.6 at other wall ends (mean of all 5.8 -> 4.3).
- `STEER_CURVE_EDGE_MM` 8 (11-23, simulator, ratasim `f616de5`; 108 mazes,
  races 2.4-2.6 on the maps of one search): the clothoid turns s^2 / (2 R
  ramp) = 0.9 deg in its first 8 mm, so the side IR read there as on a
  straight. Centring over a curve's first and last 8, 15 or 25 mm: failed
  races 4, 7, 11 of ~310 (17 without), hull contacts 4, 8, 10 (32); |lateral|
  entering the 10th curve of a chain, p95 17, 18, 22 mm (35). The least
  into the curve that does as well (`docs/faults/chained-curves-2026-11-23.md`).
  In the simulator with posts (sweep of 6-12 mm by 10-30 mm): the
  staircase that left the path by 56-66 mm stays within 1-7 mm; 8/20
  keeps the crooked starts as before (|y| at the cell centres 2.81 ->
  2.90 mm, 2.77-3.6 over the sweep); 10-12 with 20 let one edge
  through (23 mm off).
- Races speed up at `RACE_ACCEL_MM_S2` (2500 since 12-25, 2000 from 11-17) and
  brake at `ACCEL` (3000, since 12-23). On the robot, 12-25: at 2500 three races
  and 20 laps left the first straight parallel to the walls (-0.7, +1.6, +0.7 deg)
  and got to E's goal 0.04 s sooner than at 2000 (2.62 s). Braking at
  3000 did not slip: the encoders' travel against the front IR over the
  last ~135 mm of the real straights -1.6 mm at 900 (16), -3.3 at 800 (12),
  -0.8 at 600 (10), -2.4 at 300 (22) (medians; -20 at 5000, one), and the
  heading against the walls changed +0.1 deg at 900 (sd 2.1), +0.3 at 800.
  The run-up is what slipped on 11-17: at 3000 to 900 the right wheel
  counted 50-70 mm/s more at 500-700 mm/s, the PWM not at its limit. A softer
  launch would not help: the encoders' heading goes from 2.5-2.8 to 5.5-7.7 deg
  40 to 100 mm after the start (three races), from where the side readings jump
  1.3-2.3 mm: the centring asks for a turn there that the wheels make and the
  robot does not. It is not always so (+0.5 deg, sd 3.8, on 16 earlier
  straights): the floor and the wheels decide. Time over 600 routes of random
  mazes (host): braking at 3000 -1.5 % (2.4 17.34 -> 17.07 s, 2.5 13.98 ->
  13.76, 2.6 13.34 -> 13.14); a run-up at 2500 another -1.1 %, at 3000 -1.8 %.
  The limit holds out of the curves too: on the last straight of layout E
  (11-17) the heading against the walls drifted 4.8 deg per 100 mm speeding up
  at 3000 (4 races, se 0.65) and 2.8 at 2000 (2, se 0.85).
- The lateral error carried past a curve (since 12-23; on the robot 12-25,
  `testing.md`): after a curve's
  90 deg what was left or right of the line is behind or ahead on it, and
  the encoders do not know. In the real races with `CAL RUN` (09-26, 09-27,
  11-17) the lateral the side walls gave before a curve against the
  along-track error the front wall gave after it: slope 1.15, r 0.91 (181
  curves); taking it off leaves 6.5 mm rms of 15.7 (11-17 alone: 6.5 of 17.8).
- The wall ahead of a curve says where it starts (since 12-23; on the robot
  12-25: from 20 mm behind the start's centre the first curve ended 6 mm inside,
  13 without it). The front
  pair far away reads short, alike in the 131 recordings that approach a wall
  (reading less real, mm): -0.3 at 140-150, -3.6 at 160-170, -6.1 at 170-180
  (sd 2.3), -9.1 at 180-190, -11.7 at 190-200, -17.5 at 210-220, then it
  saturates: `FRONT_FAR_*` undo that up to a reading of 200 (217 real). With
  it, the along-track error the wall gives before a curve is the lateral after
  it: slope 0.98, r 0.75 (178 curves), 9.7 mm rms left of 14.6 (11-17: 8.5 of
  12.8). `CURVE_FRONT_EDGE_MM` 15: in a chain the wall is only within reach from
  the end of the curve before; read from 15 mm before it (3 deg off the axis)
  9.0 are left of 13.0.
- How much that wall is worth (12-24): 182 of the 215 recorded curves had one,
  -1.2 mm (sd 7.8) off the path's place, 15 of them past 15 mm, 1 past 20, none
  past 25: `CURVE_FRONT_MAX_MM` 25. By the lateral after the curve, the path's
  place misses by 7 mm (sd), the front pair by 3.5 and the curve itself by 4.35:
  hence `CURVE_FRONT_PRIOR` 20 readings, the path's own weight (0 to 40 tried:
  the same at home, better in the light).
- Another light, other walls (`LIGHT_MEAN_MM` 1000, `LIGHT_PER_MM` 5.1,
  `ir_as_home()`; since 12-24, from recordings and simulation; on the robot 12-25,
  in home's light: -11 to +6 counts learnt). The cubics are this house's.
  Counts added to every reading bring a wall 4-5 mm nearer per 50 on the centre
  line and 14 at the 173-200 mm where a race reads the wall ahead; walls that
  reflect 15 % less take SL 15 mm and SR 9 farther. No recording could show it:
  the darkest reading of every sensor was 17-27 counts in the 32 sessions of
  09-23 to 11-17, and between two walls and near the centre SL + SR - 165 was
  -0.9 to -2.0 mm (sd 2-3), so learnt over a metre it would have been 5 to 14
  counts here. 5.1 counts a mm: 1 / the sum of the cubics' slopes on the centre
  line (SL -0.109 mm a count at 905, SR -0.086 at 707).
  - One number cannot tell light from walls that reflect more. mm rms after a
    curve on the real races (`ratatron rules --light`, `--walls`), and simulated
    races that do not get to the goal / nor back (1578 of each):

    | taken as | walls x1.15 | x1.3 | +100 counts | +200 | +300 |
    |---|---|---|---|---|---|
    | light | 7.2 mm | 9.4 | 5.5 | 5.5 | 5.4 |
    | half and half (this) | 6.0 | 6.9 | 5.6 | 6.3 | 7.4 |
    | walls | 5.5 | 5.5 | 6.3 | 8.6 | 10.1 |
    | light | 1.1 / 2.4 % | 3.6 / 8.7 | 0.7 / 1.2 | 0.6 / 1.8 | 0.4 / 1.2 |
    | half and half (this) | 0.6 / 1.6 | 1.5 / 2.5 | 0.6 / 1.3 | 0.9 / 1.9 | 1.0 / 2.5 |
    | walls | 0.9 / 1.9 | 0.4 / 1.1 | 0.7 / 1.8 | 1.3 / 2.9 | 5.5 / 9.4 |

    Darker than home there is no doubt (there is no less light than none):
    walls x0.85, 12.2 mm and 9.5 / 19.5 % left as they were, 5.4 mm and 0.5 /
    1.5 % taking a share off.
  - The mean's length, 250, 500 or 1000 mm: the same (0.6 / 1.2, 0.6 / 1.5 and
    0.7 / 1.5 % at home, 4734 races each; 3.8 / 8.6, 4.2 / 8.3 and 3.9 / 7.5 with a
    lamp of 200 counts from one side, all of it taken as light). With 200 counts on
    every other square of 8 x 8 cells, the sun on part of the maze, the searches
    prefer the long one: 80, 83 and 84 % end well (1052 each).
  - Each run starts it afresh: on the recorded straights an estimate 200 counts too
    high takes 1.3 to 2.2 m to come down, one of 300 up to 5 m and one of 400 never
    (both walls read past `SIDE_WALL_TRACK_MM`).
  - To calibrate the centres or the cubics, raw counts, not mm: between two walls
    SL + SR reads 165 by construction. The recordings keep raw counts and the
    `light` there was; `ratatron calib` takes it off as the robot did.
- What the front pair reads off is learnt from where it leaves the robot
  (`FRONT_LEARN` 0.15 of the lateral error after each turn it placed). On the
  robot (12-25): 0 at the stops, +0.6 to +3.1 mm before curves in 12 races, -9.8
  after 80 curves to the same side. Before a curve: 0.1 to 0.4 tried, from
  0.25 up it chases each curve's own scatter. At a stop facing a wall: 56
  recorded quarter turns ended 0.96 x (F - 83.7) mm off the next corridor's line
  (F the front pair's mean at rest), 3.5 mm rms of scatter: 10.6 mm rms aiming at
  94, as until 12-23, 5.3 at 88 and 4.2 learning from 88. Simulated searches with
  the front pair 6 mm long / short: 98.1 and 98.6 % end well without it, 99.0 and
  99.3 with it (1052 each).
- Heading drift (`STEER_DRIFT_DEG` 1.0 a curve, `STEER_NOISE_MM` 2.0;
  since 12-23; on the robot 12-25: 80 curves in one move without falling 3.3
  deg behind, 7.7 to 14 and a `SLIPPED` before): the encoder heading that runs
  parallel to the walls was
  -0.7 deg (sd 1.7) on the first straight of 55 real races and -2.4 (sd 3.1,
  from -9.8 to +6.0) on the last, 4-6 curves later: ~1 deg a curve once the
  first one's spread is off. The curves clamped the centring's offset to
  +-2 deg about 0, so they threw away the rest and the robot left each one
  that much crooked: 1.4-1.8 mm off per degree after the next (r -0.5 to
  -0.8, 221 curves), the 5-15 mm to the right of the 11-17 chains.
- That drift also shows in how far off the line each curve ends
  (`STEER_EXIT_MM` 5.0): in the same races, with the along-track part taken
  off (front wall, or carried), -1.4 to -1.8 mm per degree and 4.6-6.2 mm
  left. In a chain, 16 mm of corridor say much less. `SIDE_LEVER_MM` 57
  (1 mm per degree of yaw): each side against the encoders' heading over 460
  wall stretches, races and `CAL STRAIGHT`, 0.85-1.12 mm/deg at 300-900 mm/s
  with the readings 20-24 ms late (the fronts' 22; 0-8 on in-place turns).
- The three rules on the recordings alone, no simulator (`ratatron rules`,
  12-23): the firmware's `path.c` and `control.c` read what the robot read in
  its 57 races recorded without them, and what they would have changed at each
  curve (1 mm of start is 1 mm of lateral, 1 deg ~2.6 mm) is taken off what the
  side walls showed after it. Off the line after a curve, mm rms (curves over 15
  mm, of 215): as recorded 11.3 (43), every rule 5.6 (3), without the wall ahead
  7.8 (8), the carry 7.5 (12), the heading drift 7.2 (6). It confirms the
  constants, each at or beside its best: `STEER_DRIFT_DEG` 0.5 6.3, 1 5.6, 1.5
  5.6, 2 5.7; `STEER_NOISE_MM` 1 5.6, 2 5.6, 3 5.8; `STEER_EXIT_MM` 3.5 5.7, 5
  5.6, 7 5.7, 10 5.8; `CARRY` 0.6 6.1, 0.8 5.8, 1 5.6, 1.2 5.7;
  `CURVE_FRONT_MAX_MM` 15 5.5, 40 5.6, 60 5.7. (12-24: 5.4 with the wall ahead
  weighed and learnt, above.) And it changed two things:
  - A curve goes parallel to the walls and drops the correction under way: it
    kept up to 2 deg of it, which were for the corridor left behind and put the
    robot off in the next one (0 5.6 mm, 0.5 5.9, 1 6.2, 2 6.7).
  - `CURVE_PRE_SLIP_MM` 0 (7 since 09-27): a curve made to start x mm later ends
    0.94 x - 0.7 mm outside, so it corrected nothing. It had been fitted to the
    last straight of layout E, where it hid the drift and the carry of that
    staircase (`design.md`). Without it the real curves end 0 mm off at 300
    and 400 and 2-3 inside at 480; with it, 3-7 outside. Goes with
    `CURVE_PRE_V0_MM_S` (12-25).
- A corridor's heading is trusted by the mm of wall read, not by the distance
  between its first and last readings: in the `CAL STRAIGHT` and `CAL LAPS`
  recordings, a side seen for less than 45 mm (88 times: posts, edges) was off by
  6.7 mm (median; 36 over 10 mm), at the end of one seen for 90 mm or more (346)
  by 1.9.
- Posts (`STEER_POST_NEAR_MM` 8, `STEER_POST_MM` 300; since 12-24). In every
  recording up to 11-17, 36 posts were passed with nothing on that side before and after. At
  250-305 mm/s they read 7.6-8.1 mm nearer than the wall would (sd 1-1.6), flat
  over 10-15 mm of travel; at 530-690, 2-3 mm nearer (12 in `CAL LAPS`, a sample
  every 32 ms; 2 more fell between two samples); at 711-737, 0 and +1; after a
  curve or a turn, farther. So the error is one-sided: a blurred post never reads
  nearer than it is. All 175 straights, 57 races and 5 laps through the firmware's
  detector: no false alarm, and the posts that say something agree with the wall
  on the other side within 1-4 mm. On the robot (12-25, layout J, the truth by a
  video from above): at 450 mm/s near posts read 4.4 mm nearer than a wall would, so
  with 8 the robot stops short of the line, never past it; 10 mm off, it was 1 off
  three posts later, and 17 without them.
- What they are worth, simulated (the posts 5 mm nearer, the side sensors
  averaging over their period), runs that fail without -> with them; in the rows
  of 3156 and 9468, half on seeds never used to choose the rule:

  | | without | with |
  |---|---|---|
  | searches, a turn in place off by 1.5 deg (sd), 1578 | 21 | 0 |
  | by 2.5, 1578 | 47 | 1 |
  | by 3.4, as the recorded ones, 3156 | 134 | 9 |
  | races to the goal, 9468 | 70 | 17 |
  | there and back | 208 | 43 |
  | irregular curves on a floor that turns the robot, to the goal, 9468 | 504 | 264 |
  | there and back | 953 | 518 |

  No time lost or won. The constant need not fit the venue's posts, there and
  back: flush with the walls 77 -> 19 of 4734, 8 mm nearer than them 155 -> 28,
  14 mm 55 -> 9 of 1578, 20 mm 114 -> 56 (searches 44 -> 7 and 128 -> 89 of 526).
  `STEER_POST_MM` (irregular robots, 3156 races): 0
  316, 150 179, 200 177, 300 175, 450 175, 700 188.
- The table's rule took each post whole; since then (12-24) it is weighed by the
  distance behind it. A post is good to ~5.5 mm and the heading held to ~2.5 deg,
  as much as each other 127 mm on, the nose's 57 included. Runs that fail, each
  post whole -> weighed, on seeds never used: searches 10 -> 6 of 4208, with +200
  counts on every other square of 8 x 8 cells 211 -> 124 of 1052, with a lamp of
  200 to the east 32 -> 24; races there and back 13 -> 13 of 4734, irregular robots
  218 -> 233 (p 0.12), the lamp 147 -> 152 of 3156 (p 0.46). At 90, 127 and 180 mm
  (other seeds): searches 12 -> 5, 7 and 4 of 4208, races with the lamp 134 -> 152,
  141 and 144 of 3156.
- The centring turns the robot at 400 deg/s at most: on the recordings, what it
  follows (`docs/faults/centring.md`, section 13).
- The sides at rest after a turn in place are the wall that was in front and the one
  behind, both seen before from a better place: not recorded since 12-24. Their "no
  wall" was, and a robot turned too far missed so the wall in front and turned back
  to it: 12 times in a row in a simulated search (`japan2005f`), its heading 40 deg
  off by then. No search of the real logs turned in place more than twice in a row.
  Simulated searches that fail, on unused seeds: 3 -> 1 of 4208, 80 -> 79 and 4 -> 2
  of 1052 with those counts and that lamp; the same time.
- Chains of 3 curves or more ran at 400 mm/s at most from 11-17 to 12-25
  (`CURVE_CHAIN_SPEED`), for the errors that added up along them; since 12-23 the
  carry and the drift take those off. Simulated (526 real mazes, 3 robots each),
  at 480 as many finish, 98.5 % there and back against 98.8 at 400, and race 2.6
  is 5.5 % sooner (16.37 -> 15.45 s). On the robot (12-25, E's six curves in a row):
  2.62 s to the goal's cell against 3.04, and 3.6 to 6.7 mm rms after a curve in
  four races against 4.4 in one (by the video, one that read 5.5 was 3.9).
- Curves at 400 mm/s: 2.3 m/s^2 sideways (braking at 5 slipped, 3 was near
  the grip limit), 4400 deg/s^2 at the ramps (in-place turns use 5000),
  outer wheel at 560 mm/s. The robot follows the reference a few ms late,
  so a curve may need to start earlier (`CURVE_PRE` < 0: exits displaced to
  the outside). `CURVE_PWM_SHARE`: the outer wheel's feedforward peaks where
  a ramp meets the arc (fastest and still accelerating); in the simulator
  500 mm/s still tracked within 1 mm, 600 saturated for a moment.
  `SQUARE_MM_PER_DEG` 1.2: 1.07-1.16 mm per tick over 4 turns in the
  `TURNTICKS` calibration.
- Turns in place on the recordings (12-24). Turns of 360 deg between two looks
  at the same front wall miss by -0.1 to +0.4 deg per 90 with `TURNTICKS`
  401-405 (09-24, 09-26, 10-08): the scale holds from day to day on this floor.
  A single turn, by the side walls of the straights before and after it: 3.6 deg
  rms (70 of them, all at `TURN 500 TACCEL 5000`; ~1 of it the measure's), and one
  of 180 no more than one of 90: 3.2 (38) and 3.9 (32). Left ones of 90 more than
  right ones, 4.6 against 2.9 (17 and 15). Without the posts (above) it is what
  most limits a large maze: simulated searches fail 0.8 % at 1.5 deg a turn, 2.4 at
  2.5 and 3.9 at 3.4 (1052 each), nearly all where there are no side walls for 2
  cells or more after it; with them 0, 0.1 and 0.3 % (weighed as now, under 0.1).
  After the 180 at the goal a race's way back starts 3 deg off whatever it stopped
  at. It is made in the turn
  itself: braking before it leaves <= 1-1.4 deg at 300-450 mm/s (the measure in
  it), the launch <= 1.5, and the wall that was ahead already reads it at rest (SL
  1.25-1.45 mm per deg, SR 0.65-0.9). Per turn, not per degree: the 360 ones
  repeat within 1. The logs of the real searches agree: 3.3 deg rms at the next stop
  at a wall (32 turns with no side wall in between; 2.3 with one, 269). The yaw let
  pass at a wall (`SQUARE_TOL_MM`, 1.1-1.8 deg rms) goes through the turn, too
  little to be worth folding in (3.3 -> 3.1). Gentler turns may slip less but cost
  search time (`TACCEL 2500` 7 %, 3500 3 %), and with the posts there is little
  left to win. With the scale off (no posts, 2104 each, 1.5 deg sd) 0.6 %
  fail with it right, 2.0-2.5 % with it 2 % off, 4.7-5.8 % with it 4 % off.
  Learning it on the way, from the corridor after each turn, kept it at 1 % whatever the floor,
  but gains nothing on the recorded turns (3.86 -> 3.78 deg rms): not put in.
  `ratatron calib --turns LOG` says if a floor needs another `TURNTICKS`.
- Races' planner costs, `FAST_COST_CELL` 4 and `FAST_COST_TURN` 3 (12-24; 2 and 1
  before): the time to the goal of each pair's route, by the path reference, on the
  523 real mazes, all their walls known.

  | cell / turn | curves | in chains of 3+ | 800/300 | 900/400 | 900/480 |
  |---|---|---|---|---|---|
  | 2 / 1 | 25.5 | 13.8 | 21.88 s | 17.79 s | 16.82 s |
  | 3 / 2 | 25.1 | 13.4 | -0.29 % | -0.14 % | -0.18 % |
  | 4 / 3 | 24.9 | 13.2 | -0.34 % | -0.16 % | -0.20 % |
  | 1 / 1 | 24.4 | 12.5 | -0.46 % | -0.09 % | -0.20 % |
  | the fastest route found | | | -0.58 % | -0.27 % | -0.40 % |

  4 / 3 is faster in 34-36 mazes (up to 11 %) and slower in 0-2 (up to 0.9 %); 1 / 1
  faster in 51-90 and slower in 17-56 (up to 3.3 %), its searches 2 % longer (4 / 3:
  0.5 %, and none with 3 % noise). With the two speeds of 12-25 (a run-up at 2500,
  chains at 480) 2 / 1 takes 21.68, 17.61 and 15.76 s, 4 / 3 -0.35, -0.16 and +0.04 %, the
  fastest found -0.50, -0.19 and -0.03 %: they stay. They were 2 and 1 by 600 random mazes (`host_tests
  --costs`), where the two are within 4 ms. A planner by the clock itself, the last
  row, has too little left to win.
- `OPTIMIZE_MAX_S` 240 (12-24; before, 800 actions past the goal): seconds after START
  at which the search stops looking for a better path and goes home. The competition
  gives 7 minutes for everything: simulated whole (the fast one, races while they fit),
  the 116 real mazes whose search takes over 235 s, three robots each:

  | limit | searches over 300 s | races to the goal, each | mazes without one | best time of each |
  |---|---|---|---|---|
  | none | 57 of 348 | 2.59 | 3 | |
  | 270 s | 39 | 2.66 | 1 | -0.3 % |
  | 240 s | 21 | 2.74 | 1 | -0.5 % |
  | 210 s | 17 | 3.00 | 1 | +0.3 % |

  At 240 s 12 mazes gain over 1 % (up to 22) and 3 lose it (up to 10). `japan2000` and
  `japan2002` had no time left for a race; `torture` still has none, there is nothing to
  cut in its 347 s. The other 410 are done before. With perfect sensing 5 of the 523
  end short of their best path: another search goes on from there.
- Parameter defaults. SPD: practice-maze search + return 22.3 s at 400
  mm/s, 20.3 s at 500 (a 10 ms pause before sensing), 19.4 s at 600 (no
  pause), same map every time (1-cell moves
  barely cruise at 3000 mm/s^2). FAST: on 3-cell straights 700 stopped
  within ~2 mm of the front-wall reference and centred (0.98 s), 900 too
  (0.92 s) but out of PWM at the end of the acceleration (the motor model
  holds ~937 mm/s); practice-maze speed runs at 900 with CURVE 480: 3 of 3
  clean, within 2.4 mm / 3.1 deg. With motors 20 % weaker (a low battery)
  900 is out of PWM: the path's reference slows to the robot's pace
  (`PATH_LAG_*`), within 4.3 mm of it in the simulator (24 mm, and curves
  cut 47 mm inside, without). CURVE: practice-maze speed runs (9 cells, 4
  curves, a U-turn) 400 in 3.28 s, 450 in 2.98 s, 480 (478) in 2.79 s,
  within 2.5 mm and 1.9 / 2.7 / 3.1 deg.
- Lighting (`docs/lighting.md`; the `LIGHT_*` limits went with `CHECK`
  on 11-11), from the 74 `CAL NOISE` recordings at home: stopped at a
  wall the raw readings' standard deviation is 4-8 counts (median), 16
  at worst, i.e. 1.9 mm at worst on the centre line. Open space reads
  20-30 counts: SR then reads ~182 mm, 42 beyond `WALL_DETECT_MM`, room
  for ~100 counts of extra light before an open right side nears a wall.
