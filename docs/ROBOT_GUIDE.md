# PEAK FTC 2026-27 (BIOBUZZ): Robot Code Guide

How the robot code is organized, how to drive it, and every value that matters, as of **Dec 12, 2026** (branch `pedro-pathing`).
For the history (what was tried, what broke, what worked), see [WORK_LOG.md](WORK_LOG.md). Session transcripts are in [sessions/](sessions/).

All code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

## What to run

| Driver Hub name | File | Use |
|---|---|---|
| **Match BLUE** / **Match RED** | `MatchBlueTeleOp` / `MatchRedTeleOp` → `MatchTeleOp` | Match TeleOp (use these) |
| **Auto BLUE Top Garden** / **Auto RED Bottom Garden** | `BlueTopGardenAuto` / `RedBottomGardenAuto` → `GardenAuto` | Garden autos |
| **Auto BLUE Bottom** / **Auto RED Top** | `BlueBottomAuto` / `RedTopAuto` → `ShootParkAuto` | Partner (shoot + park) autos |
| **RPM Test** | `RpmTest` | Dial in RPM by hand at a spot and log IN / SHORT / LONG |
| **Stopper Test** | `StopperTest` | Find and save the stopper servo's closed/open positions |
| **Path Test (Blue Top Garden)** | `PathTest` | Drive the Blue Top Garden route slowly (hold A) |
| TeleOp BLUE / RED, Auto Shooter, Shooter Tune, Turret Tracking Test, Limelight Tracking Test, Shooter Outtake, Shooter + Intake, Intake RPM, Tick Reader | older / tuning OpModes | Tuning and testing |

## How the code fits together

- **`TrackingShooter`**: the one shooter brain shared by Match TeleOp and all 4 autos: Limelight + odometry field position, turret aim, RPM, flywheel PIDF, stopper and intake. If you change shooting behavior, change it here and both TeleOp and auto follow.
- **`AutoShooter`**: thin wrapper the autos use (`startVolley(n)`, `volleyDone()`, `update()`); it also runs `follower.update()`.
- **`MatchTeleOp`**: driving (field-centric), buttons, SQUARE favorite-spot / TRIANGLE park auto-drive, telemetry.
- **`GardenAuto`**, **`ShootParkAuto`**: auto step machines. Routes are in `*Paths.java` (Pedro Pathing v3).
- **`CellShot`** / **`ShotModel`**: ball-flight physics (drag + backspin) on the measured HIVE CELL, and the RPM formula.
- **`FieldLocalizer`** / **`BiobuzzField`**: field coordinates, AprilTag position fixes, HIVE tip detection.
- **`FlywheelControl`**: shooter wheel PIDF.
- **`PoseHandoff`**: carries the robot's position from auto into TeleOp.

**Field frame:** origin = field center, +x toward the BLUE wall, +y away from the audience. Pedro coordinates = field + 70.75 in (0–141.5). Red is the exact 180° rotation of blue.

## Match TeleOp controls (PS4)

**Driver (gamepad 1)**

| Button | Does |
|---|---|
| Left stick / right stick X | Drive (field-centric: up = away from you) / turn |
| **R2 (hold)** | **Shoot from where you are.** Wheel at the target RPM → stopper opens (only once within ±25 RPM; long buzz while it isn't) → 1 s wait → intake full power until you let go. A ball is held (short blips) while the turret is more than 2° off the cell, or you move faster than 15 in/s / turn faster than 60°/s. Moving slower than that is fine: it aims and sets the RPM for the moving shot (shoot on the move). Closer than 37 in the screen says TOO CLOSE |
| L2 (hold) | Intake on while held (collect, stopper closed) |
| R1 (hold) | Intake REVERSE (clear a jam), beats everything |
| L1 (press) | Stopper override: toggles forced OPEN / forced CLOSED, beats everything |
| CROSS | Clears stop + stopper override |
| SQUARE (hold) | Auto-drive to THE SIDE SPOT: 46 in from the cell, 35° to the side, on the side AWAY from the other alliance's HIVE, robot square to the field (turret aims). Same spot the autos shoot from |
| TRIANGLE (hold) | Auto-park in our LOADING ZONE (rumbles at 0:20 left) |
| SHARE | "Robot is facing away from me now": resets field-centric forward |
| D-pad left/right (INIT) | Pick the start spot (auto spots or UNKNOWN) |

**Operator (gamepad 2)**

| Button | Does |
|---|---|
| D-pad up / down | RPM trim +50 / −50 (this match) |
| L1 + D-pad up / down | Whole-shot RPM scale ±3% (saved, used by autos too) |
| TRIANGLE | Trim back to 0 |
| D-pad left / right | Aim trim 0.5° left / right (saved) |
| CROSS | "That went in": save a calibration make |
| SHARE (hold 2 s) | Delete all saved makes |
| OPTIONS | Auto-aim on/off |
| SQUARE / CIRCLE | Turn turret by hand |
| R1 (hold) | Intake reverse |
| **LEFT STICK press** | **Shot tracker** on/off (works on a Logitech pad). While on: A in, X short, Y long, B rim, D-pad left/right missed left/right, D-pad down undo, one press per ball; the screen shows only the table. Each row uses that ball's own numbers (wheel speed just before it). Saved to `shot_track.txt` |

## Autos

The Driver Station's Match list has only the 4 autos below (the old "Auto BLUE" / `MainAuto` is hidden with `@Disabled`): all of them shoot with `TrackingShooter`, exactly like Match TeleOp (RPM formula, near-side aim, shoot on the move, feed checks, shot log).


- All 4 autos shoot from **the side spot** (`TrackingShooter.sideSpot`, same as TeleOp SQUARE): 46 in from the cell, 35° to the side away from the other alliance's HIVE, robot square to the field. **Parks are 6 in off the wall (still ~5 in inside the LOADING ZONE).** After the last volley, driving to park with the robot empty, the intake runs in reverse (0.6) so no NECTAR is pulled in; a ball still inside (kept after a TIP) is held gently instead. **No auto touches a wall after leaving its start:** every path keeps the robot's 18 in footprint ≥ 2.7 in from the walls (3.0–3.6 in at every stop), also while turning, and clear of the HIVE and flowers. Only the start pose touches (setup).
- **Garden autos (Blue Top Garden / Red Bottom Garden):** pull straight off the wall → drive to the side spot → shoot 3 → watch for a HIVE tip → shoot the 4th → park, 6 in off the wall. Garden pickup is OFF (`GardenAuto.COLLECT_GARDEN`): after shooting the intake runs in reverse. Bails to park at 24 s.
  - Shoot spot (Pedro): Blue (111.61, 128.88, −90°), Red (29.89, 12.62, 90°). Park: Blue (126.5, 51), Red (15, 90.5).
- **Partner autos (Blue Bottom / Red Top):** pull off the wall → watch for a tip. Tipped with ≥15 s left: drive across the pull-off line, then back to the side spot (the direct line clips a FLOWER), shoot 4, straight to park. Under 15 s or no tip: park. Bails at 24 s.
  - Shoot spot (Pedro): Blue (111.61, 12.62, 90°), Red (29.89, 128.88, −90°).
- **Park** = only partly in the LOADING ZONE (~23 × 11 in), so partners have room. Park poses: Blue Bottom (126.5, 19.5, 90°), Red Top (15, 122, 270°), about 5 in over the line.
- Start poses (Pedro): Blue Top Garden (82.54, 132.5, 270°), Blue Bottom (82.54, 9, 90°), Red Bottom Garden (58.96, 9, 90°), Red Top (58.96, 132.5, 270°).

## Current values (Dec 13)

| What | Value | Where |
|---|---|---|
| **Shooter RPM** | **`RPM = 1090 + 9.11·d + 5117/(d − 25) − 7.8·(side/30)²`** (d = in from the ball exit to the cell mouth, side in °). 36 in 1883, 40 in 1796, 45 in 1756, side spot 46 in / 35°: 1745, lowest at 48.7 in, 55 in 1762, 62 in 1793, 70 in 1842. No distance known: 1790 | `TrackingShooter.testModelRpm`, `FIT_*` |
| How the RPM was found | Ball-flight physics calibrated to the 34 tracked balls (Dec 13) over launch angle, exit height, drag, backspin and RPM per m/s; best RPM per spot averaged over all models that fit | see WORK_LOG Dec 13 |
| Best place to shoot | 40–52 in, up to ~40° to the side (sim 92–99% in). Under 37 in: TOO CLOSE | `TOO_CLOSE_IN` |
| Turret aim | cell mouth centre (odometry + every tag the Limelight sees), leaning toward the cell's NEAR side by `2°·sin(180°·side/60°)` from 44 in out (0 head-on, 2° at 30°) | `AIM_NEAR_DEG`, `nearAimDeg` |
| Shoot on the move | aim + RPM for the mouth minus shooter velocity × flight time (0.0092·d − 0.02 s); 2 in/s dead band | `SOTM`, `flightTimeS` |
| Feed checks | ±25 RPM, turret within 2°, ≤15 in/s and ≤60°/s (L1 override skips them) | `SHOOT_RPM_TOL`, `FEED_AIM_DEG`, `SOTM_MAX_IN_S`, `FEED_MAX_TURN_DEG_S` |
| Saved trims | the first run of this code resets a saved `aimtrim` / `rpmscale` once (they were set for the old aim / RPM) and saves `shotmodel 2` | `SHOT_MODEL_VERSION` |
| Driver screen | `LAST BALLS`: wheel speed vs target and turret aim error for the last 3 balls | `MatchTeleOp` |
| Shot counter | wheel ≥ 35 ticks/s (75 RPM) below target AND it fell ≥ 23 ticks/s in ~100 ms, ≥ 200 ms after the last ball = a ball (digital twin: 1295/1296 counted, 0 extra) | `SHOT_DIP_TPS_TS`, `SHOT_FALL_TPS`, `SHOT_REFRACTORY_MS` |
| Side spot | 46 in, 35°, away from the other HIVE, robot square to the field (sim 97.6%, 3.6 in off the wall) | `SIDE_SPOT_IN`, `SIDE_SPOT_DEG` |
| Whole-shot scale | 1.00 (only used by the old physics path) | `CellShot.RPM_SCALE` (saved as `rpmscale`) |
| Stopper servo | **closed 0.16, open 0.0** | `MainTeleOp.GATE_BLOCK_POS / GATE_OPEN_POS` (saved as `gate c o` by Stopper Test) |
| Stopper → intake wait | 1000 ms | `GATE_TRAVEL_MS`, `GATE_FIRST_MS` |
| Feed power | 1.0 (full) | `FEED_POWER` |
| Wheel PIDF | kP 0.003, kI 0.003 (+ saved `pid` line from Shooter Tune) | `FlywheelControl` |
| Idle near the CELL | wheel AT the shot RPM inside 75 in (no spin-up when R2 is pressed), off past 95 in | `IDLE_RPM_FRACTION = 1.0`, `SPIN_UP/DOWN_RANGE_IN` |
| Max RPM | 2900 | `ShotModel.MAX_RPM` |
| Shooter encoder | 28 ticks/rev, 1:1 (the hub reads speed in 20 ticks/s = 43 RPM steps) | `MainTeleOp.TICKS_PER_REV` |
| Turret | 312 RPM motor (537.7 ticks/rev), 120:24 gearing | `MainTeleOp` |
| Battery | scales down below 10.0 V, critical 9.0 V | `LOW_V`, `CRIT_V` |
| Limelight | pipeline 0, tag size 82.55 mm, no ID filter | Limelight web UI |

Saved-on-robot settings live in `peak_shooter.txt` (robot settings folder, `/sdcard/FIRST/settings/`): `pid`, `make3` (calibration shots), `angle`, `aimtrim`, `tagorder`, `gate`, `rpmscale`. RPM Test logs to `rpm_test.txt`. The shot tracker writes `shot_track.txt`. **Every ball the shooter sees leave** (TeleOp and autos) is logged to `shot_log.csv`: distance, side, target RPM, wheel RPM just before it, lowest RPM in its dip, battery, turret aim error, robot speed. Pull it with Android Studio's Device Explorer after a practice to tune with real data.

If the turret leans off on its own, check the saved `aimtrim` (CALIBRATION line on the screen): one saved for the old far-edge aim now pushes every shot sideways. Operator D-pad left/right back to 0.

## Building / installing

1. Connect to the Control Hub (USB or robot Wi-Fi).
2. Android Studio → pick **TeamCode** → **Run** ▶.
3. Command line (Mac): `export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"; ./gradlew assembleDebug`

## Pre-match checklist

- Shooter **encoder plugged in** (unplugged = wheel reads 0 → huge overshoot, or the stopper never opens and the controller buzzes).
- Hold R2: stopper opens at speed, intake starts 1 s later (short blips = waiting for the turret or for you to slow down). L1 forces it if needed.
- Match RED: stick up drives away from you. If it's sideways, pick the right START SPOT in INIT or press SHARE facing away.
- Turret centered at INIT (unless coming from auto).
