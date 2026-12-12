# PEAK FTC 2026-27 (BIOBUZZ) robot code

FTC SDK 12 + Pedro Pathing v3 + goBILDA Pinpoint + Limelight 3A. Team code: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Work on branch `pedro-pathing`. Read `docs/ROBOT_GUIDE.md` for controls and current values, and `docs/WORK_LOG.md` for history and known problems.

## Build

- Mac: `export JAVA_HOME="/Applications/Android Studio.app/Contents/jbr/Contents/Home"; ./gradlew assembleDebug -q`. Build after every change; there are no unit tests, so a clean build is the only check before the robot.
- Install = Android Studio → TeamCode → Run, with the Control Hub connected. Nothing is verified until the team runs it on the robot: say "builds, not robot-tested".

## Conventions that aren't obvious from the code

- **Field frame:** origin = field center, +x toward the BLUE wall, +y away from the audience. Pedro coordinates = field + 70.75 in. **Red is the exact 180° rotation of blue:** mirror every blue pose/route, never tune red separately by hand.
- **One shooter brain:** `TrackingShooter` drives aim, RPM, wheel PIDF, stopper and intake for Match TeleOp AND all 4 autos (autos via `AutoShooter`). Change shooting there, not in an OpMode. `MainTeleOp`/`MainAuto`/`Auto Shooter` are older paths.
- **Saved-on-robot overrides:** `peak_shooter.txt` on the Control Hub (`pid`, `make3`, `gate`, `rpmscale`, `aimtrim`, `angle`, `tagorder`) overrides code defaults at INIT. If the robot doesn't match the code, suspect this file.
- **Stopper servo:** closed 0.16, open 0.0 (`MainTeleOp.GATE_BLOCK_POS/GATE_OPEN_POS`). The values were swapped several times by mistake; change them only after checking with the Stopper Test OpMode.
- **RPM:** currently a fixed 1760 for every shot (`TrackingShooter.FIXED_RPM`), the team's choice after field testing. The physics formula (`CellShot.rpmFormula`, `RPM_OFFSET = -125`) is only used if `FIXED_RPM` is `Double.NaN`. Don't "improve" the RPM without real shot data (RPM Test logs).
- **R2 / stopper rules the team asked for:** R2 shoots from wherever the robot is (no distance limits, no auto-drive). The stopper opens only at the target RPM (the controller buzzes otherwise), then waits 1 s before the intake feeds at full power. L1 overrides the stopper; R1 reverses the intake.

## Gotchas

- Unplugged shooter encoder → wheel reads 0 → massive overshoot or the stopper never opens. Check hardware before retuning.
- Limelight: pipeline 0, tag size 82.55 mm, no ID filter. A wrong filter or tag size once made it see no tags.
- Match RED field-centric: a 180° stick flip was tried and was wrong; driving problems are usually the INIT START SPOT / heading (driver SHARE resets).
- The repo is **public**: never commit personal info, passwords, or chat logs.
