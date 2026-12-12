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
| **R2 (hold)** | **Shoot from where you are.** Wheel spins to the target RPM → stopper opens (only once at speed; controller buzzes while it isn't) → 1 s wait → intake full power until you let go |
| L2 (press) | Intake on/off (collect, stopper closed) |
| R1 (hold) | Intake REVERSE (clear a jam), beats everything |
| L1 (press) | Stopper override: toggles forced OPEN / forced CLOSED, beats everything |
| CROSS | Clears stop + stopper override |
| SQUARE (hold) | Auto-drive to the nearer favorite shooting spot (40 in, ±20°) |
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

## Autos

- **Garden autos (Blue Top Garden / Red Bottom Garden):** drive to the shooting spot (40 in straight in) → shoot 3 → watch for a HIVE tip → shoot the 4th → collect garden balls (kept for TeleOp) → park. Bails to park at 24 s.
  - Shoot spot (Pedro): Blue (83.5, 131.74, −90°), Red (58.0, 9.76, 90°).
- **Partner autos (Blue Bottom / Red Top):** pull off the wall → watch for a tip. Tipped with ≥15 s left: drive to the shot (39 in, −5° side), shoot 4, back out, park. Under 15 s or no tip: park. Bails at 24 s.
  - Shoot spot (Pedro): Blue (79.71, 10.93, 85°), Red (61.79, 130.57, −95°).
- **Park** = only partly in the LOADING ZONE (~23 × 11 in), so partners have room. Park poses: Blue Bottom (126.5, 19.5, 90°), Red Top (15, 122, 270°), about 5 in over the line.
- Start poses (Pedro): Blue Top Garden (82.54, 132.5, 270°), Blue Bottom (82.54, 9, 90°), Red Bottom Garden (58.96, 9, 90°), Red Top (58.96, 132.5, 270°).

## Current values (Dec 12)

| What | Value | Where |
|---|---|---|
| **Shooter RPM** | **Fixed 1760 for every shot** (TeleOp + autos); RPM calculation ignored | `TrackingShooter.FIXED_RPM` (set `Double.NaN` to use the formula) |
| RPM formula (when not fixed) | `RPM = 898 + 8.98·d + 9837/(d − 26.5) − 0.74·(side/10)² − 125` (d = in to the CELL mouth, side in °), for d ≥ 39 in; simulator under 39 in | `CellShot.rpmFormula`, `RPM_OFFSET = -125` |
| RPM formula examples (−125 included) | 40 in 1861, 45 in 1709, 50 in 1641, 60 in 1605, 70 in 1628, 80 in 1675, 90 in 1736 | |
| Whole-shot scale | 1.00 | `CellShot.RPM_SCALE` (saved as `rpmscale`) |
| Stopper servo | **closed 0.16, open 0.0** | `MainTeleOp.GATE_BLOCK_POS / GATE_OPEN_POS` (saved as `gate c o` by Stopper Test) |
| Stopper → intake wait | 1000 ms | `GATE_TRAVEL_MS`, `GATE_FIRST_MS` |
| Stopper opens when | wheel within max(feed window, 60) RPM of target; never opens otherwise (driver buzz) | `TrackingShooter.act` |
| Feed power | 1.0 (full) | `FEED_POWER` |
| Wheel PIDF | kP 0.003, kI 0.003 (+ saved `pid` line from Shooter Tune) | `FlywheelControl` |
| Launch angle / exit height | 55° / 15 in | `ShotModel.LAUNCH_ANGLE_DEG`, `TrackingShooter.EXIT_HEIGHT_IN` |
| Wheel grip estimate | NO_SLIP 0.72 | `ShotModel.NO_SLIP` |
| Max RPM | 2900 | `ShotModel.MAX_RPM` |
| Shooter encoder | 28 ticks/rev, 1:1 | `MainTeleOp.TICKS_PER_REV` |
| Turret | 312 RPM motor (537.7 ticks/rev), 120:24 gearing | `MainTeleOp` |
| Favorite TeleOp spot | 40 in, ±20° side | `FAV_DIST_IN`, `FAV_SIDE_DEG` |
| Idle near the CELL | wheel at 60% of target inside 75 in, off past 95 in | `IDLE_RPM_FRACTION`, `SPIN_UP/DOWN_RANGE_IN` |
| Battery | scales down below 10.0 V, critical 9.0 V | `LOW_V`, `CRIT_V` |
| Limelight | pipeline 0, tag size 82.55 mm, no ID filter | Limelight web UI |

Saved-on-robot settings live in `peak_shooter.txt` (robot settings folder): `pid`, `make3` (calibration shots), `angle`, `aimtrim`, `tagorder`, `gate`, `rpmscale`. RPM Test logs to `rpm_test.txt`.

## Building / installing

1. Connect to the Control Hub (USB or robot Wi-Fi).
2. Android Studio → pick **TeamCode** → **Run** ▶.
3. Command line (Mac): `export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"; ./gradlew assembleDebug`

## Pre-match checklist

- Shooter **encoder plugged in** (unplugged = wheel reads 0 → huge overshoot, or the stopper never opens and the controller buzzes).
- Hold R2: stopper opens at speed, intake starts 1 s later. L1 forces it if needed.
- Match RED: stick up drives away from you. If it's sideways, pick the right START SPOT in INIT or press SHARE facing away.
- Turret centered at INIT (unless coming from auto).
