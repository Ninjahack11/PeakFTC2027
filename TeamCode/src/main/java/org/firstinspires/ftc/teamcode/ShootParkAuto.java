package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Non-garden auto (the partner position). BlueBottomAuto / RedTopAuto pick the route (ShootParkPaths).
 *
 * This wall starts BEHIND our up-CELL. If the garden robot TIPS our HIVE, our up-CELL flips to THIS side and faces
 * this wall: then we can shoot from right here, with Match TeleOp's shooting (TrackingShooter: same tracking, aim,
 * RPM and feeding), from TeleOp's SQUARE spot (TrackingShooter.sideSpot: 46 in, 35 deg, away from the other HIVE).
 *  1. Pull off the wall (LEAVE), turret looking at our HIVE (wheel idling)
 *  2. Watch for the TIP (our HIVE's tags, from their heights). Seen with SHOOT_MIN_LEFT_S (15 s) or more left:
 *     across the pull-off line, back to the side spot (avoids the FLOWER), shoot all 4, then straight to park.
 *  3. 15 s left and no TIP seen (no tags of our HIVE's new up-CELL): park, preloads kept for TeleOp.
 *  PARK: just over the LOADING ZONE line (manual: "at least partially in the LOADING ZONE", checked at the end of
 *  AUTO), at the zone's audience-side corner, so the garden robot has the zone's HIVE end to park in.
 *
 * Before INIT: turret CENTRED, robot square against its wall, 4 preloads. Don't touch it after INIT.
 */
public abstract class ShootParkAuto extends LinearOpMode {

    protected abstract ShootParkPaths route();
    protected abstract String label();

    static double START_DELAY_MS = 0;     // wait before moving (e.g. to let the partner go first)
    static double AUTO_S = 30;
    static double SHOOT_MIN_LEFT_S = 15;  // start shooting only with this much AUTO left (team plan)
    static double BAIL_TO_PARK_S = 24;    // past this, stop whatever it's doing and park (park is ~45 in, ~3 s)
    static double SETTLE_MS = 250;
    static final double DRIVE_TIMEOUT_MS = 3500, PARK_TIMEOUT_MS = 5000, AT_POSE_IN = 1.5;

    private enum Step { DELAY, PULL_OFF, WATCH, TO_WAY, TO_SPOT, SETTLE, SHOOT, PARK, DONE }

    private Follower follower;

    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        ShootParkPaths paths = route();
        final boolean red = paths.start().x() < 72;
        follower = Constants.create(hardwareMap);
        AutoShooter gun = new AutoShooter(follower, red);
        TrackingShooter sh = gun.sh;

        final int startSigma = red ? BiobuzzField.RED_START_SIGMA : BiobuzzField.BLUE_START_SIGMA;
        final int tippedSigma = -startSigma;                         // after a TIP our up CELL faces THIS wall
        Pose spot = AutoShooter.shootSpot(red, tippedSigma);
        Path pullOff = paths.pulloffthewall();
        // Dec 13: TeleOp's side spot (46 in, 35 deg, away side). Straight there passes a FLOWER, so: across at the pull-off
        // line first, then straight back to the spot. After the volley: straight to park (checked clear, FieldPlanner).
        Pose way = new Pose(spot.x(), paths.pullOffPose().y(), paths.pullOffPose().heading());
        Path toWay = Paths.line(paths.pullOffPose(), way).constant(way);
        Path toSpot = Paths.line(way, spot).linear(way, spot);
        Path parkFromSpot = Paths.line(spot, paths.parkPose()).constant(paths.parkPose());
        Path park = paths.park();

        Thread.sleep(500);
        gun.init(hardwareMap, paths.start());

        while (opModeInInit()) {
            gun.initLoop();
            telemetry.addLine(label());
            telemetry.addLine("Turret CENTRED? Robot against the wall at its start tile? 4 preloads? Don't touch it now.");
            telemetry.addData("Pose", GardenAuto.fmt(follower.pose()));
            telemetry.addData("Start should be", GardenAuto.fmt(paths.start()));
            telemetry.addData("Plan", "LEAVE, watch for the TIP; tipped with %.0f+ s left: shoot 4 from %s, then park. Else park.",
                    SHOOT_MIN_LEFT_S, GardenAuto.fmt(spot));
            telemetry.addData("Park", "%s (just over the LOADING ZONE line)", GardenAuto.fmt(paths.parkPose()));
            telemetry.addData("Calibration", "%d saved makes | %s", sh.savedMakes, sh.fitBusy ? "fitting... (wait before START)" : sh.fitNote);
            telemetry.addData("Limelight", sh.limelight == null ? "NOT FOUND: can't see a TIP, will just park" : sh.limelight.isConnected() ? "connected" : "NOT CONNECTED");
            telemetry.update();
        }
        if (isStopRequested()) return;

        gun.setStart(paths.start());
        ElapsedTime match = new ElapsedTime(), stepTimer = new ElapsedTime();
        Step step = Step.DELAY;
        gun.spinUp = false;
        gun.intake = TrackingShooter.Intake.HOLD;
        int fired = 0;

        while (opModeIsActive()) {
            gun.update();
            PoseHandoff.savePedro(red, follower.pose().x(), follower.pose().y(), follower.pose().heading());   // for Match TeleOp
            double t = match.seconds(), left = AUTO_S - t;
            boolean tipped = sh.loc.sigma(red) == tippedSigma;      // our HIVE's tags (heights) say it tipped

            // until shooting: turret on where our up CELL will be after a TIP (the HIVE side facing us), so its tags show
            if (step.ordinal() <= Step.WATCH.ordinal()) gun.holdTurretDeg = gun.turretToward(red, tippedSigma);

            // Safety: running out of time -> stop and park now
            if (t > BAIL_TO_PARK_S && step.ordinal() < Step.PARK.ordinal() && step != Step.DELAY && step != Step.PULL_OFF) {
                gun.stopVolley();
                step = step.ordinal() >= Step.TO_WAY.ordinal()
                        ? startPark(gun, Paths.line(follower.pose(), paths.parkPose()).constant(paths.parkPose()), stepTimer, step == Step.SHOOT ? gun.volleyFired() : 0)
                        : startPark(gun, park, stepTimer, 0);
            }

            switch (step) {
                case DELAY:
                    if (stepTimer.milliseconds() >= START_DELAY_MS) {
                        follower.follow(pullOff);
                        step = Step.PULL_OFF; stepTimer.reset();
                    }
                    break;
                case PULL_OFF:
                    if (arrived(paths.pullOffPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.hold(paths.pullOffPose());
                        gun.spinUp = false;
                        step = Step.WATCH; stepTimer.reset();
                    }
                    break;
                case WATCH:
                    if (tipped && left >= SHOOT_MIN_LEFT_S) {
                        gun.spinUp = true;                            // full speed on the way (TeleOp: R2 while driving)
                        gun.holdTurretDeg = Double.NaN;               // track our (new) up CELL
                        follower.follow(toWay);
                        step = Step.TO_WAY; stepTimer.reset();
                    } else if (left < SHOOT_MIN_LEFT_S) {
                        step = startPark(gun, park, stepTimer, 0);    // 15 s left, no TIP seen: park (preloads kept)
                    }
                    break;
                case TO_WAY:
                    if (arrived(way, stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.follow(toSpot);
                        step = Step.TO_SPOT; stepTimer.reset();
                    }
                    break;
                case TO_SPOT:
                    if (arrived(spot, stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.hold(spot);
                        step = Step.SETTLE; stepTimer.reset();
                    }
                    break;
                case SETTLE:
                    if (stepTimer.milliseconds() >= SETTLE_MS) {
                        gun.startVolley(4);
                        step = Step.SHOOT; stepTimer.reset();
                    }
                    break;
                case SHOOT:
                    if (gun.volleyDone()) {
                        fired = gun.volleyFired();
                        step = startPark(gun, parkFromSpot, stepTimer, fired);   // rush to park
                    }
                    break;
                case PARK:
                    if (arrived(paths.parkPose(), stepTimer, PARK_TIMEOUT_MS)) {
                        follower.hold(paths.parkPose());
                        if (gun.intake == TrackingShooter.Intake.REVERSE) gun.intake = TrackingShooter.Intake.OFF;   // parked: stop
                        step = Step.DONE;
                    }
                    break;
                case DONE:
                    break;
            }

            telemetry.addData("Step", "%s (%.1f s, %.1f left)", step, t, Math.max(0, left));
            telemetry.addData("Pose", GardenAuto.fmt(follower.pose()));
            telemetry.addData("HIVE", tipped ? "TIPPED: our up cell faces us" : "not tipped (up cell behind the HIVE)");
            telemetry.addData("Shooter", gun.status());
            telemetry.addData("Fired", "%d", fired);
            telemetry.addData("Turret", "%.1f deg | %s", sh.turretDeg, sh.aim);
            telemetry.update();
        }
        gun.stop();
    }

    /** fired = balls shot: all 4 gone -> intake REVERSE on the way (team: never pull in NECTAR); else HOLD (keep them). */
    private Step startPark(AutoShooter gun, Path park, ElapsedTime stepTimer, int fired) {
        gun.spinUp = false;
        gun.holdTurretDeg = 0;
        gun.intake = fired >= 4 ? TrackingShooter.Intake.REVERSE : TrackingShooter.Intake.HOLD;
        follower.follow(park);
        stepTimer.reset();
        return Step.PARK;
    }

    private boolean arrived(Pose target, ElapsedTime t, double timeoutMs) {
        return follower.atParametricEnd() || follower.pose().distance(target) < AT_POSE_IN || t.milliseconds() > timeoutMs;
    }
}
