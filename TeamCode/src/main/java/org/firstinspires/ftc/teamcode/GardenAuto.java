package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Garden-side auto. BlueTopGardenAuto / RedBottomGardenAuto pick the route (GardenPaths).
 *
 *  1. SHOOT preloads from the wall          shooter spins up at START, stopper opens, feeds 1 ball at a time
 *  2. Pull off the wall                     shooter keeps spinning (at shot 2 RPM) for the second volley
 *  3. Turn toward the garden                intake ON (collect)
 *  4. Drive into the corner                 intake ON, then dwell INTAKE_DWELL_MS so the last balls get in
 *  5. Back away from the wall               intake still ON (balls finishing their way in)
 *  6. Back to the shooting spot             intake HOLD (gentle push keeps balls in, stopper stays closed)
 *  7. Settle, SHOOT the garden pollen (from the closer, safer spot: wider RPM window)
 *  8. Park in the loading zone              shooter OFF, intake HOLD
 *  Safety: every drive has a timeout, every volley has a time limit, and after BAIL_TO_PARK_S it goes to park.
 *
 * Before INIT: turret CENTRED, robot square against its wall, 4 preloads. Don't touch it after INIT.
 */
public abstract class GardenAuto extends LinearOpMode {

    protected abstract GardenPaths route();
    protected abstract String label();
    protected abstract boolean blue();

    // RPM and turret aim for both shots come from AutoShot (Mahesh's CellShot physics + the Auto Shooter calibration)
    static int PRELOADS = 4, GARDEN_BALLS = 4;
    static double INTAKE_DWELL_MS = 500;  // time in the corner with the intake running
    static double SETTLE_MS = 250;        // let the robot stop wobbling before a volley
    static double BAIL_TO_PARK_S = 24;    // past this, go park no matter what (30 s auto)

    static final double DRIVE_TIMEOUT_MS = 3500, PARK_TIMEOUT_MS = 5000;
    static final double AT_POSE_IN = 1.5;

    private enum Step { SHOOT1, PULL_OFF, TO_GARDEN, INTO_CORNER, DWELL, BACK_AWAY, TO_SHOOT, SETTLE, SHOOT2, PARK, DONE }

    private Follower follower;

    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        GardenPaths paths = route();
        follower = Constants.create(hardwareMap);
        AutoMechanisms mech = new AutoMechanisms();
        mech.init(hardwareMap);

        Path pullOff = paths.pulloffthewall();
        Path toGarden = paths.turntowardthegarden();
        Path intoCorner = paths.intakegardenpollendriveintothecorner();
        Path backAway = paths.backawayfromthewall();
        Path toShoot = paths.backtotheshootingspot();
        Path park = paths.parkloadingzoneendnearertheHIVE();

        AutoShot planner = new AutoShot(blue(), paths.start(), paths.shootPose());
        planner.startInBackground();

        Thread.sleep(500);                    // let the Pinpoint boot before setting the pose
        follower.setPose(paths.start());

        while (opModeInInit()) {
            follower.update();
            telemetry.addLine(label());
            telemetry.addLine("Turret CENTRED? Robot against the wall at its start tile? 4 preloads? Don't touch it now.");
            telemetry.addData("Pose", fmt(follower.pose()));
            telemetry.addData("Start should be", fmt(paths.start()));
            telemetry.addData("Shot plan", planner.ready ? planner.status : "solving... (wait for this before START)");
            if (planner.ready) {
                telemetry.addData("Shot 1 (wall)", "%.0f in: %s | turret %+.1f deg", planner.plans[0].distIn, planner.plans[0].note, planner.plans[0].turretAimDeg);
                telemetry.addData("Shot 2", "%.0f in: %s | turret %+.1f deg", planner.plans[1].distIn, planner.plans[1].note, planner.plans[1].turretAimDeg);
            }
            telemetry.addData("Shooter gains", mech.gainSource);
            telemetry.update();
        }
        if (isStopRequested()) return;

        follower.setPose(paths.start());
        ElapsedTime match = new ElapsedTime(), stepTimer = new ElapsedTime(), loop = new ElapsedTime();

        // Not solved in time: fall back to a plain shot (straight ahead)
        AutoShot.Plan shot1 = planner.ready ? planner.plans[0] : new AutoShot.Plan();
        AutoShot.Plan shot2 = planner.ready ? planner.plans[1] : new AutoShot.Plan();

        // Step 1 starts right away: spin up for the wall shot
        Step step = Step.SHOOT1;
        mech.targetRpm = shot1.rpm;
        mech.turretAimDeg = shot1.turretAimDeg;
        mech.intakeMode = AutoMechanisms.IntakeMode.HOLD;
        mech.startVolley(PRELOADS, shot1.halfWindowRpm);
        follower.hold(paths.start());

        while (opModeIsActive()) {
            double dt = Math.max(loop.seconds(), 1e-3);
            loop.reset();
            follower.update();

            // Safety: running out of time -> go park now
            if (match.seconds() > BAIL_TO_PARK_S && step.ordinal() < Step.PARK.ordinal()) {
                mech.volley = AutoMechanisms.Volley.IDLE;
                step = startPark(mech, park, stepTimer);
            }

            switch (step) {
                case SHOOT1:
                    if (mech.volleyDone()) {
                        mech.targetRpm = shot2.rpm;              // keep spinning for volley 2
                        mech.turretAimDeg = shot2.turretAimDeg;
                        follower.follow(pullOff);
                        step = Step.PULL_OFF; stepTimer.reset();
                    }
                    break;
                case PULL_OFF:
                    if (arrived(paths.pullOffPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
                        mech.intakeMode = AutoMechanisms.IntakeMode.COLLECT;
                        follower.follow(toGarden);
                        step = Step.TO_GARDEN; stepTimer.reset();
                    }
                    break;
                case TO_GARDEN:
                    if (arrived(paths.gardenTurnPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.follow(intoCorner);
                        step = Step.INTO_CORNER; stepTimer.reset();
                    }
                    break;
                case INTO_CORNER:
                    if (arrived(paths.cornerPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.hold(paths.cornerPose());
                        step = Step.DWELL; stepTimer.reset();
                    }
                    break;
                case DWELL:
                    if (stepTimer.milliseconds() >= INTAKE_DWELL_MS) {
                        follower.follow(backAway);
                        step = Step.BACK_AWAY; stepTimer.reset();
                    }
                    break;
                case BACK_AWAY:
                    if (arrived(paths.backAwayPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
                        mech.intakeMode = AutoMechanisms.IntakeMode.HOLD;
                        follower.follow(toShoot);
                        step = Step.TO_SHOOT; stepTimer.reset();
                    }
                    break;
                case TO_SHOOT:
                    if (arrived(paths.shootPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.hold(paths.shootPose());
                        step = Step.SETTLE; stepTimer.reset();
                    }
                    break;
                case SETTLE:
                    if (stepTimer.milliseconds() >= SETTLE_MS) {
                        mech.startVolley(GARDEN_BALLS, shot2.halfWindowRpm);
                        step = Step.SHOOT2; stepTimer.reset();
                    }
                    break;
                case SHOOT2:
                    if (mech.volleyDone()) step = startPark(mech, park, stepTimer);
                    break;
                case PARK:
                    if (arrived(paths.parkPose(), stepTimer, PARK_TIMEOUT_MS)) {
                        follower.hold(paths.parkPose());
                        step = Step.DONE;
                    }
                    break;
                case DONE:
                    break;
            }

            mech.update(dt);

            telemetry.addData("Step", "%s (%.1f s)", step, match.seconds());
            telemetry.addData("Pose", fmt(follower.pose()));
            telemetry.addData("Shooter", "%s | %.0f / %.0f RPM | volley %s %d/%d",
                    mech.shooterOn ? "ON" : "OFF", mech.rpm, mech.targetRpm, mech.volley, mech.volleyShots, mech.volleyBalls);
            telemetry.addData("Intake", mech.volley == AutoMechanisms.Volley.FEEDING ? (mech.pushing ? "FEEDING" : "waiting for wheel") : mech.intakeMode.toString());
            telemetry.addData("Loop", "%.0f ms", dt * 1000);
            telemetry.update();
        }
        mech.stopAll();
    }

    private Step startPark(AutoMechanisms mech, Path park, ElapsedTime stepTimer) {
        mech.shooterOn = false;
        mech.intakeMode = AutoMechanisms.IntakeMode.HOLD;
        follower.follow(park);
        stepTimer.reset();
        return Step.PARK;
    }

    /** Path finished, or already on the spot, or out of time for this drive. */
    private boolean arrived(Pose target, ElapsedTime t, double timeoutMs) {
        return follower.atParametricEnd() || follower.pose().distance(target) < AT_POSE_IN || t.milliseconds() > timeoutMs;
    }

    static String fmt(Pose p) {
        return String.format("x %.1f  y %.1f  h %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
