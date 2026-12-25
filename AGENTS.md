# AGENTS.md

## How to work here (keep sessions short)
- Start by reading `docs/ISSUES.md`: the open issues, each with its state
  and next step. Work on one; before stopping, close it or update its entry
  (result and next step in a line or two), so the next session resumes from
  the file alone. One session per issue.
- Keep `TODO.md` (repo root, the user's private checklist: bullets only,
  in Spanish, excluded from git) in step with `docs/ISSUES.md`: tick or
  add its lines whenever a task is done or appears.
- Details live in `docs/` (index: `docs/README.md`): `design.md` (how and
  why: motion, sensing, centring, curves, search legs, health, telemetry
  format), `measurements.md` (the numbers behind `robot_config.h`),
  `testing.md` (what was validated on the robot, 16x16 readiness),
  `mazes.md` (the test layouts), `roadmap.md` (what to do next, in order,
  with the numbers), `review.md` (the reviews and audits: history),
  `lighting.md` (the venue's light on the IR: the manual check),
  `faults/` (investigations: `freezes.md`, `oshwdem2026.md`, `centring.md`).
  Read only what the issue needs; keep this file to rules and commands.
- Tools: `software/install.sh` once, then `ratatron help` (reference:
  `docs/tools.md`). The robot over Bluetooth: `ratatron connect &` (holds
  `/dev/rfcomm0`, or without it an RFCOMM socket, no root; records to
  `software/logs/`, saves `@D` dumps, shares the link on 127.0.0.1:7770)
  and `ratatron send [-w regex] [-t s] "CMD" ...`; `ratatron monitor`
  attaches to the same link. Keep outputs short: grep the lines that
  matter, summarise recordings with `ratatron calib`.
- The session logs (`software/logs/`) are the only record of the robot's
  runs: commit them after every robot session (the repo is public: check
  them for personal data first, e.g. home paths).

## Repo layout
One repo for the whole robot (since 2026-11-16; before, the firmware was
`rat_sw` and this repo held only the hardware): `electronics/` (KiCad),
`mechanics/` (FreeCAD, STL), `firmware/` (PlatformIO project: `src/`,
`lib/`, `test/host/`), `software/` (the `ratatron` command: `ratatron/`
with link, monitor and calib; session logs,
calibration recordings), `docs/`. A file's history before the move: `git log --follow`.
The MuJoCo simulator (the firmware on a simulated chip) moved to its own repository on
2026-11-18: [ratasim](https://github.com/JavierIH/ratasim) (this repo as its submodule
`external/ratatron`; `ratatron connect --sim` attaches to it).

## Project objective
"rat": micromouse firmware for an STM32F103 robot. It explores an
unknown maze, maps it, finds the fastest route and runs it:

1. **Search** (mode 1): explore to the goal and save the map there
   (stopped; the user's rule: a failed way back must lose nothing), keep
   exploring the cells that could still shorten the speed-run path until
   the best path is verified (or 240 s after START), return to the start
   exploring on the way, face north, save again if the map changed. It
   drives straight stretches without stopping, deciding each cell on the
   way with the walls it would see stopped there, and stops to turn in place
   (and at the goal and the end). No curves in the search: the user wants it
   robust before fast; curves are for the speed run. `CONT OFF` makes it stop
   in every cell.
2. **Speed run** (races 2.4-2.6; 2.3 turns in place instead): drive the verified fastest path in one continuous
   move: straights at `FAST`, every turn a smooth curve at `CURVE` (no stop,
   no turning in place). Then return to the start the same way at `SPD`,
   its curves at most at the safe race's 300 (`FAST_SAFE_CURVE`: the return
   is not timed). A race only reads the map: it records nothing and saves
   nothing, and a wall where the verified route goes (the pose is wrong)
   ends the run there, the map as it was (`docs/review.md`, audit of 11-11).
   The same for every entry of the race menu: the wall followers (2.1,
   2.2) explore on a blank map of their own and the map comes back when
   they end. Only the search and the console (`GOAL`, `ERASE`) change it.

Goal configuration:
- Competition 16x16: goal = center 2x2 block, the default build
  (`competition`, `pio run -t upload`).
- Practice maze 4x3: goal = cell (3,2), the `practice` environment
  (`-DPRACTICE_MAZE=1`; `pio run -e practice -t upload`).
- `GOAL` changes it at runtime (saved with the map); `ERASE` / mode 3 put
  the build's default goal back.

## Hardware
- Own board, not a Blue Pill: `electronics/` (KiCad; the body in
  `mechanics/`, FreeCAD). Its
  8 MHz crystal circuit is wrong on the PCB, fixed by hand (cut tracks,
  wires): the KiCad files do not show the robot's oscillator.
- The robot is 72 mm wide. No IMU/gyro: the heading comes only from the
  encoders, corrected by the side walls (centring) and front walls (squaring).
- MCU STM32F103C8T6 (Cortex-M3, no FPU, 20 KB RAM, 64 KB flash). Bare HAL via
  `framework = stm32cube`; no RTOS, no CubeMX `main.h`.
- 2 DC motors: H-bridge direction pins + PWM on TIM4 CH3 (right, PB8) / CH4
  (left, PB9), ~72 kHz.
- 2 quadrature encoders: TIM1 = left, TIM2 = right (16-bit counters, extended
  to 32-bit odometry every 1 ms in `encoder_tick()`).
- 4 IR distance sensors (FL/FR/SL/SR) on ADC1, scanned continuously by circular
  DMA into a 16x oversampling buffer; `ir_mm()` applies a cubic calibration
  (float, Horner). `firmware/src/calib.txt` is obsolete: ignore it (its tables are not
  the cubics' data; kept for history).
- The side sensors SL/SR are mounted at the nose, angled 15 deg forward (not
  perpendicular). Stopped too far forward or yawed, their beam leaves the cell
  by the post and reports a phantom side wall (yawed left: SR; right: SL).
- 6 LEDs (1-3 left, 4-6 right) + 2 buttons (`START` PC13, `SELECT` PB5),
  `GPIO_NOPULL` with external resistors, debounced in SysTick (20 ms) because
  motor PWM noise can glitch them.
- HC-05 Bluetooth on USART3 (9600 baud), `/dev/rfcomm0` on the PC (RFCOMM
  channel 1: `ratatron connect` reaches it directly, or `sudo rfcomm bind 0
  20:13:09:11:04:32 1`).
- `MOTORS_ENABLED` in `firmware/src/motor.h` is a hard kill-switch (0 = bridge never
  driven, for bench testing on USB power). Currently 1.

## Build / flash / test
Environments in `firmware/platformio.ini` (`default_envs = competition`):
- `competition`: robot firmware (`main.c`), 16x16 competition goal, without
  the development tools (`DEV_TOOLS` 0: no `CAL` recorder, no register
  lines in `STATUS`; `TUNE` stays).
- `practice`: `-DPRACTICE_MAZE=1 -DDEV_TOOLS=1` (4x3 practice maze, tools).
- `dev`: `-DDEV_TOOLS=1`, the competition goal with the tools (tests on a
  large stretch; same saved record as `competition`).
- `uart_test`, `diag_test`: hardware smoke tests (UART loopback; LED + IR +
  encoder panel for `ratatron dashboard`). They exclude the app modules
  (`[common] app_sources`).
- `virtual`: the robot firmware on the real chip with
  `motion.c`/`control.c`/`path.c` replaced by `firmware/src/test_virtual.c`, which
  builds `firmware/test/host/sim.c` in
  (`SIM_ON_ROBOT`): every move is resolved cell by cell in a built-in 16x16
  maze (`VIRTUAL_SEED`) and takes its simulated time for real; each run
  starts with the virtual robot at the start. The wheels stay still unless
  `TUNE WHEELS 1` (robot on a stand): then each move turns them open loop
  at its speed (ramped), so the writes follow real motor work. Console,
  LEDs, menus and the
  store on the real flash are the robot's: for testing saves (power cuts,
  full logs, compaction) without a maze. STOP ends a run at the end of the
  current move (a race stopped on its way to the goal still gets there). Its records carry another maze signature: the real firmware
  ignores them (`ERASE` after flashing it back).

Commands (`pio` inside `firmware/`, or `pio run -d firmware ...` from the
root; everything else from the root):
- `pio run` builds the robot firmware; `pio run -e <env>` any other.
- `pio run -t upload` flashes the robot firmware (only it, thanks to
  `default_envs`; without it every env was flashed in turn, the last winning).
- `make -C firmware/test/host` builds and runs the host test suite (see below).
  `firmware/test/host/build/host_tests --demo` shows a full search + speed run log and
  the ASCII map exactly as the robot prints them; `--transcript <seed>
  <openings> [practice] [phantom]` prints everything the robot would send
  over Bluetooth (telemetry included) during a search + speed run;
  `--control` prints the speed control's numbers on the simulated robot
  (straights, the straight after a turn's yaw, turns and curves at several
  speeds), for tuning gains away from it; `--costs [FAST CURVE]` times the speed run's routes for several
  planner costs over random mazes (`FAST_COST_*`; the real ones decided);
  `--timing` counts the planner's work (states popped) in each decision
  the search's legs make on the way, on 16x16 and on the practice maze
  (the robot prints the worst one's time and pops after a run);
  `--mazefile <files>` runs the whole cycle on real competition mazes
  (text files of github.com/micromouseonline/mazefiles, cloned outside the
  repo: 520 classic 16x16). `ratatron cycles` runs the firmware ELF's
  planner on an emulated M3 (unicorn): cycles per pop without the robot.
- `software/tests/` (`python3 -m unittest discover -s software/tests`):
  monitor, calibration analysis and link hub tests. They replay `--transcript` output,
  so they also check that the monitor's planner makes the same decisions as
  the firmware. `ratatron test` runs everything (host tests, small planner
  queue, these); `ratatron flash ENV` flashes.
- CI (`.github/workflows/ci.yml`) builds all envs and runs the test suites; the
  whole firmware on a simulated robot, in ratasim.

**Flashing quirk**: the ST-Link V2 clone has old firmware that only supports
the deprecated HLA transport. `upload_protocol = custom` calls openocd with
`interface/stlink-hla.cfg`. Do not switch back to `upload_protocol = stlink`
(fails with "unable to connect to the target"). If upload fails, suspect the
SWD/USB cable first (`lsusb` should show 0483:3748).

`board_upload.maximum_size = 63488`: the last 2 KB (two flash pages from
0x0800F800) store the map; the build fails if the program would grow into
them.

## Architecture (`firmware/src/`)
Strategy code is pure C with no HAL, so the same files run on the PC tests.

- `robot_config.h`: every compile-time constant with its unit (geometry,
  calibration, thresholds, planner costs) and the defaults of the runtime
  parameters, one line each; the measurements behind them are in
  `docs/measurements.md`.
- `params.c/.h`: runtime parameters in physical units (`SPD`, `FAST`,
  `CURVE`, `ACCEL`, `TURN`, `TACCEL`, `TURNTICKS`, `KP`, `KD`, `LOG`,
  `TELEM`), persisted with the map.
- `maze.c/.h` (pure): map + planner.
  - Walls carry signed evidence in [-3, 3], one slot per wall shared by both
    cells. > 0 wall, <= 0 passable for exploration, <= -2 (two consistent
    sightings or physically crossed) trusted by speed runs. The border is
    always a wall.
  - Planner: shortest paths over (cell, heading) states with a cost per cell
    and per 90 deg turn (SPFA). Optimal in time, not only in cells.
  - `maze_route()`: the optimal path as the speed run drives it, an in-place
    turn first and then every cell with the turn made inside it.
- `search.c/.h` (pure): strategies. `search_explore()` (phases GOAL ->
  OPTIM -> RETURN; at rest it senses, plans and turns in place, and every
  move forward is a leg decided cell by cell in `explore_next()`), `search_fast_run()` (the whole verified route in one
  move, replanned at every stop; it only reads the map, and a wall on the
  route ends the run). Also `search_print_map()` (ASCII map).
- `control.c/.h` (pure): the speed control. Trapezoidal motion profiles, two
  position loops (forward mm, rotation deg) with a motor-model feedforward,
  settling integrals against static friction, and the wall centring
  (`steer_step()`; through a curve, `steer_keep()` and `steer_hold()`).
- `path.c/.h` (pure): continuous runs through several cells. A reference
  generator stepped in SysTick in place of the profiles: straights on the
  cells' centre lines, a clothoid-arc-clothoid 90 deg curve inside every cell
  where the route turns, speed limits and braking for the curves and the end;
  and what a race knows of its place: `path_carry()`, `path_front()`.
- `motion.h`: the robot actions the strategies use. `motion.c` implements
  them on the robot; `firmware/test/host/sim.c` implements them in a simulated maze.
- `motion.c`: SysTick steps the profiles (or the path), the centring and the
  loops every millisecond and drives the motors; the move functions (main
  context) watch the sensors and decide when a move is over. Every forward
  move is a path (`motion_run_path()`; `motion_forward()` is one without
  curves; `motion_explore()`, the search's legs, is one that grows as the
  search decides each next cell); also turns in place, front-wall alignment, back-up, wall sensing
  (5 samples, 4 votes), run control (abort/pause/step) and `TUNE`.
- `storage.c/.h` (pure) + `flash_store.c/.h`: CRC-32 protected records (map
  packed in nibbles, goal, parameters) as a log in the last two flash pages
  (six slots): saves only program erased slots, the boot erases.
- `telemetry.c/.h` (pure): compact `@` lines for the live monitor (format in
  `docs/design.md`).
- `calib.c/.h` (`DEV_TOOLS` builds only): calibration recorder (CAL command): samples encoders,
  requested PWM (`motor_get()`), raw IR and the profile reference from
  SysTick into a 320-sample buffer (6.4 KB; when full it halves its
  resolution instead of dropping the end), then dumps them as `@D` lines
  with every constant.
- `commands.c/.h`: Bluetooth console (table in `COMMANDS[]`).
- `main.c`: init, mode selection UI, run dispatch, `app_systick()`.
- Drivers: `motor`, `pwm`, `encoder`, `infrared`, `gpio`, `uart`, `msp.c`
  (pins/DMA/IRQs), `sysclock.c`, `stm32f1xx_it.c` (SysTick, fault handlers),
  `error.c`, `stm32f1xx_hal_conf.h`.
- `test_uart.c`, `test_diag.c`: entry points of the smoke-test envs.
- `firmware/test/host/`: `sim.c` implements `motion.h` in a simulated maze (strategy
  tests); `control_sim.c` runs `control.c` (and `path.c`: `sim_path()`)
  against simulated motors (first order, friction, stiction, dead time),
  quantised encoders, delayed side IR and the chassis' stick-slip in yaw
  (speed-control tests); `replay.c` (`build/replay`) runs `path.c` and
  `control.c` on a real race's recording, for `ratatron rules`.
- `software/ratatron/monitor/monitor.py` (`ratatron monitor`): live maze monitor + console (no curses: escape
  codes in 24-bit colour, raw keys). Rebuilds the map from the telemetry,
  recomputes the route with a Python port of the planner (costs read from
  `robot_config.h`), paints the maze as pixels (`MazePainter`: sextants,
  2x3 to a character, or half blocks) and the panels into an off-screen `Screen`, of which
  `Terminal` sends only what changed (clipped, resize-safe). `Effects`
  holds what the telemetry does not carry: the drawn robot's glide and
  trail, the run's clock, the banners. Records sessions
  to `software/logs/`, replays them (`--replay`), saves `@D` dumps as CSV in
  `software/calib_data/` (`/note` appends measurements).
- `software/ratatron/calib/analyze.py` (`ratatron calib`): reports and suggested constants from those CSVs;
  `--chain` follows the encoder heading against the walls over a session;
  `--delay` measures the IR delays (turns, wall approaches);
  `--turns` reads a search's log (`LOG 2`): what its turns missed by, `TURNTICKS`.
- `software/ratatron/calib/rules.py` (`ratatron rules`): the races' position
  rules on the robot's own recordings, no simulator (`software/tests/test_rules.py`).
- `ratatron dashboard`: live panel for `diag_test`.
- The simulator: [ratasim](https://github.com/JavierIH/ratasim) (`ratasim`), its `docs/simulator.md`.

## Operating the robot
- After boot the LEDs sweep 1 -> 6 -> 1 until SELECT picks mode 1 (START
  is ignored until then; console `MODE`/`START` also pick one). Then SELECT
  cycles the modes (LEDs 1-2, 3-4, 5-6): 1 search, 2 race, 3 erase map
  (confirm with a second START within 3 s). START on mode 2 opens the race
  menu (LEDs 1..n, slow blink; only a reset leaves it), where SELECT cycles:
  1/2 left/right wall follower (past the goal it goes on until STOP; on a
  blank map of its own, the saved one untouched;
  straights without stopping
  like the search, `CONT OFF` stops in every cell), 3 no curves (verified
  path, straights at FAST 800, turns in place, there and back), 4 FAST 800
  CURVE 300, 5 900/400, 6 900/480 (`FAST_SAFE/MID/FULL_*`: set when
  selected, the console can change them before START). Console: `MODE 1`,
  `MODE 2 k`, `MODE 3`. Internally (`app_mode_t`, telemetry `@M`) the runs
  keep the old numbers 1-6, plus 7 no curves and 8 900/400. START launches
  after a 5 s countdown, every LED blinking fast (`CAL` tests: 2 s).
  Three slow blinks of every LED: the map is in flash; three fast ones: a
  failed run; the left and right halves alternating: a save that failed
  (the map only in RAM: no reset, no power cycle); LEDs 3-4 blinking: START
  refused (no verified path).
- During a run, START (or `STOP`) aborts. The robot knows it is ready when it
  finished a run back at the start; after an abort, place it at the start
  facing north and press START (or send `HOME`, then `START`).
- The map survives resets and reflashes (up to five saves per power-on;
  then `SAVE` compacts). Boot prints whether one was loaded:
  send `ERASE` (or run mode 3) when moving to a different maze. A firmware
  with new parameter defaults keeps the map and goal but starts from its own
  defaults; one built for another maze (default goal) or with another record
  layout (`STORE_VERSION`) ignores the saved record: tell the user before
  such a flash, the robot will need a new search.

## Bluetooth console (9600 baud, one command per line, case-insensitive)
Every command is in the table of README.md ("Bluetooth console"; the
firmware has no HELP, to save flash). Main ones: `MODE n`, `START`, `STOP`, `PAUSE`,
`RESUME`, `STEP ON|OFF` (alias `DEBUG`), `STATUS`, `MAP`, `IR`, `WALLS`,
`SPD n`, `FAST n`, `CURVE n`, `ACCEL n`, `TURN n`, `TACCEL n`, `TURNTICKS n`,
`KP f`, `KD f`, `TUNE [name value]` (control constants live, not saved),
`LOG 0-2`, `DEFAULTS`, `GOAL x y [x1 y1]`, `SAVE`, `ERASE`, `HOME`, `RESET`,
`SYNC`, `TELEM ON|OFF`, `CONT ON|OFF` (search straights without stopping, the
default, or stopping in every cell; until reset),
`CAL NOISE|STRAIGHT|TURN|CURVE|STEP|IR|LAPS|DUMP|RUN` (`practice`/`dev` builds; `RUN` arms the recorder
for the next continuous move of a run: the speed run to the goal, or a
search leg; the dump comes when the run ends).
- Lines starting with `@` are telemetry for the monitor (`@D` = calibration
  dump); human-readable output never starts with `@`.
- Commands that block, write flash or use the planner (`MAP`, `WALLS`,
  `SAVE`, `ERASE`, `GOAL`, `HOME`, `MODE`, `CONT`, `SYNC`, `CAL`) are refused
  during a run. `CAL` only validates and queues the test: it runs from the
  main loop, so `STOP` keeps working during the test and the dump.
- Decimals are parsed by hand (`parse_decimal`): this nano-libc has no `%f`
  in scanf/printf. Print floats with `format_fixed()` / `format_fixed2()`.

## Conventions / hard-won gotchas
- Keep it simple (the user's rule since 2026-09-30, when the code had grown
  too complicated): a new constant or `TUNE` knob goes in only with a
  measurement that justifies it, written in `docs/measurements.md`. One that stays
  at its neutral value after its test is deleted (code, `TUNE` entry, dump
  fields); its history stays in the docs. Look for the cause before stacking
  another correction on the same effect, and delete superseded code paths
  instead of keeping them switchable. `robot_config.h` keeps one line per
  constant (value, unit, the reason in a sentence): dates, measurements and
  experiment histories go to `docs/measurements.md`.
- `stm32f1xx_hal_conf.h` needs `board_build.stm32cube.custom_config_header =
  yes`, or the framework silently uses its own copy.
- `firmware/src/system_stm32f1xx.c` (vendor file) has CRLF line endings: edit it
  with a tool that keeps them, or the whole file turns over in the diff.
- Keep strategy and control code (`maze`, `search`, `storage`, `params`,
  `crc32`, `telemetry`, `control`) free of HAL includes and run `make -C
  firmware/test/host` after touching it. Headers used by it (`motion.h`, `uart.h`,
  `flash_store.h`) must stay HAL-free too.
- A move only updates the pose when it is confirmed (`MOVE_OK`). `MOVE_BLOCKED`
  means the robot stopped at a known cell centre facing a wall (backed up to
  where it started, or, in a path, at the cell `entered` reports), so the
  pose is still valid. Anything else invalidates it and ends the run
  (`search_ready()` = 0).
- Never drive forward while the front sensors see a wall, whatever the map
  says: the sighting raises the wall's evidence and the planner converges.
  A front that only one sensor sees at rest is `SEEN_DOUBTFUL`: not
  recorded either way.
- Side readings can be `SEEN_DOUBTFUL` (`motion_doubt_sides()`): with
  something in front, a "wall" reading on the side exposed by the pose (too
  close to the front wall, FL-FR skew, or only one front sensor seeing
  something) is not recorded at all. Never turn a doubtful reading into
  "absent": the failure only produces phantom walls, and "absent" readings
  stay trusted. `FRONT_SQUARE_OFFSET_MM` (FL-FR when square to a wall, -15:
  median of 44 IR stops) makes the yaw rule symmetric and is the target of the
  front squaring. Confirm it with the robot centred and squared by hand to a
  wall: `CAL NOISE`, then `ratatron calib` prints the value.
- Speed control, sensing, curves and search legs: the reasons and the
  measurements are in `docs/design.md`; read the section before changing
  that code. The rules:
  - Every move is a profile (or a path) that two position loops follow in
    SysTick, forward mm and rotation deg, with a motor-model feedforward;
    far behind means `MOVE_STALLED` / `MOVE_SLIPPED`. Choose gains in
    `host_tests --control` first, then `TUNE` on the robot, then write the
    validated values into `robot_config.h`. `ACCEL` 3000 is near the grip
    limit: a race speeds up at 2500 (`RACE_ACCEL_MM_S2`), at 3000 its run-up slipped.
  - The front IR are paired with where the robot was `IR_DELAY_MS` (22,
    measured on wall approaches 10-08) ago (the `trail` positions), and
    used only with readings taken on a straight (for the next curve's start,
    within 15 mm of one); the side IR answer in 0-8 ms on in-place turns,
    20-24 in motion.
  - Centring: the classic wall follower, a PD on the turn rate (`KP` deg/s
    per mm off-centre, `KD` deg per mm the error changes; 400 deg/s at most, the
    robot follows no more): no yaw to learn, no delay to predict. Test centring
    changes with crooked (30-35 deg) and off-centre starts too, not only with the
    few degrees a turn leaves: the old controller passed those and ran a crooked
    robot along a wall.
  - Another light or other walls than home's (12-24; the robot has only run at home):
    between two walls SL + SR says how much brighter or darker the sides read, and
    `ir_mm()` takes it off the four sensors (`ir_as_home()`), learnt afresh in
    each run's start cell (`motion_begin_run()`): compare with raw counts, not mm,
    when calibrating (`docs/measurements.md`).
  - Where there are no side walls (12-24; on the robot 12-25) the posts passed
    centre the robot (`steer_posts()`): one read nearer than on the centre line says
    how far off it is, farther says nothing. Only across the corridor, never along it.
  - Races' position (12-23, `docs/faults/race-position-2026-12-23.md`; on the
    robot 12-25): the lateral error before a curve is along-track after it, the
    wall ahead says where a curve starts (weighed against the path's own place),
    and curves run parallel to the walls at a heading learnt from curve to curve.
    What the front pair reads off, before a curve and at a stop, is learnt from
    where the robot ends up (`FRONT_LEARN`).
    Check a change to any of it with `ratatron rules` first (the real
    recordings; `--light 100`, `--walls 0.85`: another venue), then in the simulator.
  - Side walls are read on the way in (`SIDE_PASS_MM`), not at the stop
    (posts give phantoms); right after a turn in place they are not recorded.
    Squaring on a front wall only within `SQUARE_MAX_SKEW_MM`.
  - `TURNTICKS` (403) is the in-place turn's scrub, calibrated with `CAL
    NOISE` / `CAL TURN` against a wall.
  - Curves are for the speed run only (the user's rule): clothoid-arc-
    clothoid, R 70, in one cell; curve speed capped by the motors (~480);
    each asks the encoders for 90 + `CURVE_SLIP` (v/480)^2 deg (sideways slip).
  - Search legs decide each cell inside it with its three walls in view, at
    most `SEARCH_LEG_SPEED_MAX` (450); no curves in the search.
  - Planner: a race pays 4 a cell and 3 a curve (`FAST_COST_*`, by the 523 real mazes).
    The search's OPTIM phase goes home 240 s after START (`OPTIMIZE_MAX_S`), to leave time for races.
- Memory: the map and planner are sized for 16x16 in every build
  (`PRACTICE_MAZE` only changes the goal). With the tools (`practice`,
  `dev`): RAM 79.5 % (~4.1 KB left for the stack, ~1.7 KB of it
  used), flash 95.6 % of 62 KB (2.7 KB left); `competition`: RAM 47.9 %,
  flash 86.9 % (8.1 KB left).
  Keep that headroom: report sizes after every change,
  reuse buffers (the search's legs borrow the speed run's route buffer).
- Health checks and clock (details in `docs/design.md`): `STATUS` shows the
  stack never used, the slowest SysTick, the reset cause, the flash's free slots and last
  write's times (and, in `DEV_TOOLS` builds, RCC/FLASH registers and the
  chip's identity); "!! ..." lines report stalls, crystal failures and slow
  or failed flash operations. Clock: crystal x 9 = 72 MHz, else HSI 64 MHz
  (at boot, or after a crystal failure; never on purpose).
- Flash (`docs/faults/freezes.md`): the chip is a clone (IDCODE 0x307) whose flash
  sometimes wedges until a power cycle, every operation ~9000x slower (an
  erase ~200 s, stalling the CPU). Hard motor reversals alone cause it (10-04,
  on a stand): the HSI, which times the flash, crawls until restarted. So
  the HSI is stopped except during a flash operation, which starts it fresh
  (sysclock.c stops it after the clock setup; a reset always finds it
  stopped: on a crawling one the chip does not boot at all). Nothing erases
  during runs: the map
  is saved at rest (the search at the goal and at its end; races write
  nothing), only if it changed, into an erased
  slot, a halfword at a time, each timed (the flash controller runs on the
  HSI: the first slow halfword restarts it and the write goes on; a second
  one stops it and blocks the store until a power cycle); only the boot
  erases (compacts). Never add an erase to a run. The defences built on
  correlations before the cause was known (motors-off wait, UART-quiet
  wait, boot probe, `RESET` refusal, oscillator watch) were removed 10-06.
- The UART TX queue drops messages when full (never blocks a control loop): 8 of
  them, 960 bytes/s, and at `LOG 2` a stop of the search nearly fills it. So one
  `print()` per line, never a line in pieces (two more per move lost ~110 messages a
  search, simulated with the real queue, 12-24; ratasim's never fills). Bulk output
  while stopped uses `uart_wait_space()`.
- Only `print()`/`uart_send()` from the main context, never from interrupts.
- Telemetry is sent only between actions, never from a control loop. Any map
  change the per-cell `@C` lines do not cover must be followed by
  `telemetry_map()` (see the map repair in `plan_explore()`).
- The monitor (`software/ratatron/monitor/monitor.py`) ports `maze_plan_to/from`, `maze_best_action`
  (same tie order), `maze_route()` with the route text of the log ("2R1L3":
  cells, then a curve right/left in the last of them) and the OPTIM
  candidates. Change both together; the transcript tests fail if they
  diverge.
- float, never double: the M3 has no FPU (`-Wdouble-promotion` is on).
- Motors are stopped at register level in every fault handler and in
  `Error_Handler()`; fault = slow blink, `Error_Handler` = fast blink.
