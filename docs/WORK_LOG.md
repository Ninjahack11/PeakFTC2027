# Work log: PEAK FTC code sessions with Claude (Nov 30 – Dec 13, 2026)

Summaries of every robot-code session, what went wrong, what worked, and what's still open. Values are in [ROBOT_GUIDE.md](ROBOT_GUIDE.md); full conversations (robot parts only) are in [sessions/](sessions/).

## Timeline

### Nov 30: shooter PIDF ([transcript](sessions/2026-11-30-c0575c4b.md))
- Found the FTC project (`PeakFTC2024`) and the PIDF code (`ShooterPIDF`, `ShooterAndIntake`).
- Explained live kP / kV tuning on gamepad 1 in "Shooter + Intake" and "Shooter Outtake".

### Dec 10–11: Limelight, turret tracking, Auto Shooter ([transcript](sessions/2026-12-10-c0fe4feb.md))
- **Limelight saw no tags:** pipeline 0 had an **ID filter of 20** and a tag size of **165.1 mm** (should be 82.55). Fixed both; tags 34–37 then read at ~40 fps.
- Limelight Tracking Test: turret follows tags 34–37; odometry keeps aim between frames.
- Odometry corrected continuously from Limelight; IMU fallback.
- Built the physics RPM model (drag, backspin from the counter-rollers, holed ball) → **Turret Shooter Test**, then the fully automatic **Auto Shooter**, then a manual-control version on request.
- Limelight "not connected" on the robot: the camera itself was fine (seen from the Mac); the problem was the Control Hub USB port / cable / config.
- **Stopper never opened:** telemetry showed the gate always closed while the intake pushed. Added a servo test and stopped the intake pushing into a closed stopper. Port and power checks.
- LT = intake reverse (on purpose, for jams).

### Dec 11–12: cleanup, GitHub, Pedro Pathing ([transcript](sessions/2026-12-11-7fea1be1.md))
- Reopened the project; organized files (kept teammates' `IntakeTracker`, `MecanumIntakeOuttake`), removed stale copies.
- Pushed to `Ninjahack11/PeakFTC2024`, then created **`Ninjahack11/PeakFTC2027`** (this repo).
- Added **Pedro Pathing v3** + goBILDA Pinpoint, upgraded **FTC SDK 10.1 → 12.0**, brought in the team's old Pedro tuning values from Oct.
- Team commits in this period: the 4 autos with visualizer paths, Shooter Tune, CellShot physics on the measured CELL, Path Test, Match RED/BLUE TeleOp with field localization.

### Dec 12: Match TeleOp, shared shooter, autos, RPM ([transcript](sessions/2026-12-12-5e77be11.md))
1. **Red TeleOp review:** geometry checked against blue; no red-only bugs.
2. **Shared shooter:** moved tracking + shooting out of Match TeleOp into `TrackingShooter`, used by TeleOp and all 4 autos (`AutoShooter`), so auto shots match TeleOp.
3. **Autos reworked:** garden autos shoot 3 + 1 after a tip and keep garden balls; partner autos shoot only after a tip with ≥15 s left, else park; parks moved to "just over the line" (~5 in) so partners can park too (LOADING ZONE ~23 × 11 in, partial counts).
4. **R2 auto-drive fought the driver** (kept pulling the robot back to a "safe" spot) → removed; R2 now shoots from wherever the robot is.
5. **Stopper saga:** wasn't opening (distance / solver checks blocked it) → simplified; values swapped twice; final **closed 0.16 / open 0.0**. Added **Stopper Test**, **L1 override**, intake full power once open, then **1 s wait** after opening, then **only opens at target RPM** (driver buzz otherwise).
6. **Intake jitter in Blue Top Garden:** one-at-a-time feeding flicked on/off as the speed reading wobbled → clean pushes.
7. **"RPM way too high / overshooting":** turned out the **shooter encoder was unplugged**. A 15% cut was reverted.
8. Accidental **rollback to 7am** (would have deleted Match TeleOp) → undone right away; nothing lost.
9. **RPM formula:** fitted to 351 simulator spots (39–100 in, 0–50°); then offsets −50 → −150 → −50 → **−125** from field feedback. Finally **fixed 1760 RPM for every shot** at the team's request.
10. Driver **R1 = intake reverse**; **Match RED** field-centric flipped 180° then flipped back (the flip drove wrong).
11. Pushed as commit `3c92892`.

### Dec 13: distance RPM, shot tracker, side spot, shoot on the move
1. Fixed 1760 replaced by a distance-based RPM; head-on 1825 → RPM Test showed **1840 head-on / 1800 angled, all in**, with the wheel held at the shot RPM (no spin-up on R2: `IDLE_RPM_FRACTION 1.0`).
2. **Shot tracker** on the operator pad (Logitech: left stick press): 34 balls logged with distance / side / RPM / result, plus 2 videos. Fit: `1602 + 2600/(d − 26.5)` (29/31 non-rim balls; the 2 misses contradict each other). Checkpoint pushed as `1985e94`.
3. **Aim:** simulation showed the far-tag aim (+ the left +10%) landed only 51–86% from the side (the rim-outs in the test) → turret aims at the mouth centre. L2 intake = hold.
4. **Side spot** for SQUARE and all 4 autos: 45 in, 30°, away from the other HIVE, robot **square to the field** (turned toward the cell, its corner hits the wall at 42 in; the team noticed the extra inch helps).
5. **Second pass (same day):** the 1st fit kept falling past 46 in (to 1602), which the physics says is wrong. Calibrated the ball-flight physics to all 34 balls over launch angle, exit height, drag, backspin and RPM per m/s (Bayes; the 62 in volley counted half, it may have been a sideways miss) → **`RPM = 1090 + 9.11·d + 5117/(d − 25) − 7.8·(side/30)²`**: same at 36–45 in, rises past 49 in. An ensemble of 60 of those models: formula is the best RPM (±20 RPM still 92–96%), best spots 40–52 in, aim errors toward the cell's FAR side cost far more than toward its near side → aim leans 2° to the near side at 30° (95 → 98%).
6. **Shoot on the move** (3D ball flight, robot moving): 15 in/s sideways 35% → 98%, toward the HIVE 71% → 89%. Feeding now also waits for the turret (2°) and for ≤15 in/s / ≤60°/s; shot counter 60 → 35 ticks/s plus "the wheel really fell" and a 200 ms gap (2nd-ball dips were being missed; the digital twin then counted 1295/1296 balls, nothing extra); saved aim trim / RPM scale reset once (old model); every ball logged to `shot_log.csv`; tracker rows use each ball's own wheel speed.
7. **Digital twin:** the real `TrackingShooter` run against simulated hardware (flywheel matching the RPM Test dips, turret, stopper, intake, balls flown in 3D): 100% in still / strafing 10–15 in/s / turning / turret starting 60° off / one-at-a-time, also with a slower wheel, 200–260 RPM dips and a 11.6 V battery. Found and fixed nothing broken in the code; the 2 "failures" were the test driving into the HIVE and turning the cell out of turret range (code correctly held the balls).

## What went wrong (and the lesson)

| Problem | Cause | Fix / lesson |
|---|---|---|
| Limelight saw no tags | Pipeline ID filter = 20, tag size doubled | Check pipeline settings first |
| Limelight "not connected" | USB port / cable / config on the Control Hub, not the camera | Use the blue USB 3.0 port, re-scan config |
| Huge overshoot | Shooter encoder unplugged → wheel reads 0 → PIDF runs near full power | Check the encoder before tuning anything |
| Stopper never opened | Distance + "solved shot" checks, a solver dead spot at 37 in, then swapped servo values | Keep the open rule simple: R2 + at speed |
| Stopper values confusion | Closed/open swapped back and forth | Use **Stopper Test** and save the values |
| R2 dragged the robot to "safe spots" | Auto-drive on R2 | Removed; driver positions the robot |
| Intake jitter in auto | Feed gated on a noisy speed window | Push in whole pulses |
| RPM guesses | Wheel grip (NO_SLIP) is an estimate (0.9 → 0.585 → 0.72) | Calibrate with real shots (RPM Test / CROSS saves), or use a fixed RPM that works |
| Formula past 20° to the side | Solver picks aim + speed together there; formula changes only speed | Formula lower hit rate at far angled spots (sim) |
| Red field-centric | 180° flip made it wrong | Usually the start heading: pick the START SPOT in INIT or press SHARE |
| Rim-outs from the side | Far-tag aim (+10% left) pointed too steep | Aim at the mouth centre, lean slightly to the NEAR side |
| A curve fitted to a few spots extrapolated badly | `A + C/(d − d0)` flattens to a constant far out | Calibrate the physics to the data instead; test the extremes |
| Brown-outs (min 8.7–9.5 V, "Expansion Hub 2 stopped responding") | Shooter + intake + drive current on a tired battery / loose hub cable | Fresh battery, check the hub-to-hub cable |

## What worked

- Shared `TrackingShooter`: one place to change shooting for TeleOp and auto.
- Limelight + odometry localization with tag fixes; turret tracks the CELL.
- R2 = shoot where you are; stopper opens only at speed; 1 s settle before feeding.
- **1760 RPM** fixed from the team's usual spots (team-tested).
- Pedro Pathing v3 routes for all 4 autos.

## Still open

- Field-test the 4 autos end to end (spots, tip detection, parks).
- Re-test Match RED field-centric with the right START SPOT.
- Robot-test the Dec 13 shooting: side spot volleys with the tracker on, then pull `shot_log.csv` + `shot_track.txt` and refit (the formula is fitted at 34–62 in; 62–80 in needs data).
- Autos: parks 6 in off the wall; intake reverse after shooting (empty robot) so no NECTAR is taken in; garden pickup off.
- Autos never touch a wall after the start: side spot 46 in / 35° (3.6 in off the wall), garden corner and park 3 in off the walls (were 0.5 / 1 in); old "Auto BLUE" hidden. Check the garden balls still get picked up 3 in from the corner.
- `PositionLockController.java` is unused; team to decide whether to delete.
- `PathTest` still uses an older Blue Top Garden shoot pose (y 115).
