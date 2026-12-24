# Docs

| File | What it holds |
|---|---|
| [ISSUES.md](ISSUES.md) | open issues (state and next step) and the closed ones; start here |
| [usage.md](usage.md) | using the robot: buttons, modes, LEDs, the Bluetooth console, the calibration tests |
| [tools.md](tools.md) | the `ratatron` commands, the live monitor, building, flashing and testing |
| [ratasim](https://github.com/JavierIH/ratasim/blob/main/docs/simulator.md) | the simulator, in its own repository: the robot in MuJoCo with its real firmware, use, how it works, what is assumed |
| [design.md](design.md) | how and why the firmware works as it does: speed control, IR, centring, curves, search legs, planner costs, health checks, clock, telemetry format |
| [measurements.md](measurements.md) | the numbers behind the constants in `firmware/src/robot_config.h` |
| [testing.md](testing.md) | what was validated on the robot, getting ready for a 16x16 without one, the competition checklist |
| [mazes.md](mazes.md) | the practice maze's test layouts A-J, drawn |
| [roadmap.md](roadmap.md) | what to do next, in order: robustness, simplicity, efficiency, each with its numbers |
| [lighting.md](lighting.md) | the venue's light and walls on the IR: the manual check, what the robot learns of them as it runs, and the automatic check that was tried and removed (issue 21) |
| [review.md](review.md) | outside reviews of the project (2026-10-04, 2026-10-22: paused, its to-do list and questions) and the work plan |
| [faults/freezes.md](faults/freezes.md) | the flash wedges (2026-09): the investigation |
| [faults/oshwdem2026.md](faults/oshwdem2026.md) | OSHWDEM 2026: the lost map, the flash wedge's cause (motor transients) and fix, other faults |
| [faults/centring.md](faults/centring.md) | the centring far from the centre line (GitHub issue #1): crooked starts, the IR delay, the PD wall follower |
| [faults/front-ir-offset-2026-11-17.md](faults/front-ir-offset-2026-11-17.md) | the front IR ~6 mm short of `FRONT_WALL_REF_MM` (stops before the centre), FR's cubic 10 % steep; `calib.txt` obsolete |
| [faults/race-slip-2026-11-17.md](faults/race-slip-2026-11-17.md) | a race into the inner post with dirty wheels, and the run-up that slips at `ACCEL` 3000 (now 2000) |
| [faults/chained-curves-2026-11-23.md](faults/chained-curves-2026-11-23.md) | the races' errors in the simulator (528 mazes): curves in consecutive cells drift, yawed stops after a last curve; the centring between curves (races failed 5.4 -> 0.8 %) |
| [faults/race-position-2026-12-23.md](faults/race-position-2026-12-23.md) | where a race loses its position, from the recordings of the real races (lateral errors become along-track ones, the wall ahead, the encoders' heading drift), and the rules since: 11.3 -> 5.4 mm off the line after a curve on those recordings; what another light or other walls do to the IR, learnt as it runs; and the centring by the posts where there are no side walls; not yet on the robot |

Logs and recordings before 2026-10-06 are in Spanish. The firmware's
messages now read: `fin=` `end=`, `lados=` `sides=`, `PARED` `WALL`,
`BLOQUEADO` `BLOCKED`, `PERDIDO` `LOST`, `ABORTADO` `ABORTED`, `ATASCADO`
`STALLED`, `DESLIZAMIENTO` `SLIPPED`, `FALLO` `FAILED`, `OBSTACULO`
`OBSTACLE` (until 2026-11-11); phases
`META`/`VUELTA` `GOAL`/`RETURN`, `RAPIDA` `FAST`; actions `AVANZA`, `IZQ`,
`DER`, `MEDIA VUELTA` `FORWARD`, `LEFT`, `RIGHT`, `U-TURN`; route texts with
`D`/`I` (derecha/izquierda) now `R`/`L` (`2D1I3` = `2R1L3`); `TUNE RUEDAS`,
`ESTRES`, `INVERSION` `WHEELS`, `STRESS`, `REVERSAL`; the monitor's `/nota`
`/note`. The calibration CSVs were migrated.
