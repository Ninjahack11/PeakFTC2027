package org.firstinspires.ftc.teamcode;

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
 *  1. SHOOT preloads from the wall          shooter spins up at START, stopper opens, feeds 1 ball at a time
 *  2. Pull off the wall (LEAVE)             shooter OFF, intake HOLD
 *  3. Park at the wall end of the loading zone (PARK), leaving the hive end for the garden robot
 *
 * Before INIT: turret CENTRED, robot square against its wall, 4 preloads. Don't touch it after INIT.
 */
public abstract class ShootParkAuto extends LinearOpMode {

    protected abstract ShootParkPaths route();
    protected abstract String label();

    protected double shotRpm = 1800;      // from the wall (start spot)
    static int PRELOADS = 4;
    static double START_DELAY_MS = 0;     // wait before shooting (e.g. to let the partner go first)
    static final double DRIVE_TIMEOUT_MS = 3500, PARK_TIMEOUT_MS = 5000, AT_POSE_IN = 1.5;
    static double BAIL_TO_PARK_S = 24;

    private enum Step { DELAY, SHOOT, PULL_OFF, PARK, DONE }

    private Follower follower;

    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        ShootParkPaths paths = route();
        follower = Constants.create(hardwareMap);
        AutoMechanisms mech = new AutoMechanisms();
        mech.init(hardwareMap);
        Path pullOff = paths.pulloffthewall();
        Path park = paths.park();

        Thread.sleep(500);
        follower.setPose(paths.start());

        while (opModeInInit()) {
            follower.update();
            telemetry.addLine(label());
            telemetry.addLine("Turret CENTRED? Robot against the wall at its start tile? 4 preloads? Don't touch it now.");
            telemetry.addData("Pose", GardenAuto.fmt(follower.pose()));
            telemetry.addData("Start should be", GardenAuto.fmt(paths.start()));
            telemetry.addData("Shot", "%.0f RPM | gains: %s", shotRpm, mech.gainSource);
            telemetry.update();
        }
        if (isStopRequested()) return;

        follower.setPose(paths.start());
        follower.hold(paths.start());
        ElapsedTime match = new ElapsedTime(), stepTimer = new ElapsedTime(), loop = new ElapsedTime();
        Step step = Step.DELAY;
        mech.targetRpm = shotRpm;
        mech.shooterOn = true;                        // spin up during any delay
        mech.intakeMode = AutoMechanisms.IntakeMode.HOLD;

        while (opModeIsActive()) {
            double dt = Math.max(loop.seconds(), 1e-3);
            loop.reset();
            follower.update();

            if (match.seconds() > BAIL_TO_PARK_S && step.ordinal() < Step.PARK.ordinal()) {
                mech.volley = AutoMechanisms.Volley.IDLE;
                mech.shooterOn = false;
                follower.follow(park);
                step = Step.PARK; stepTimer.reset();
            }

            switch (step) {
                case DELAY:
                    if (stepTimer.milliseconds() >= START_DELAY_MS) {
                        mech.startVolley(PRELOADS);
                        step = Step.SHOOT; stepTimer.reset();
                    }
                    break;
                case SHOOT:
                    if (mech.volleyDone()) {
                        mech.shooterOn = false;
                        follower.follow(pullOff);
                        step = Step.PULL_OFF; stepTimer.reset();
                    }
                    break;
                case PULL_OFF:
                    if (arrived(paths.pullOffPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.follow(park);
                        step = Step.PARK; stepTimer.reset();
                    }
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
            telemetry.addData("Pose", GardenAuto.fmt(follower.pose()));
            telemetry.addData("Shooter", "%s | %.0f / %.0f RPM | volley %s %d/%d",
                    mech.shooterOn ? "ON" : "OFF", mech.rpm, mech.targetRpm, mech.volley, mech.volleyShots, mech.volleyBalls);
            telemetry.addData("Loop", "%.0f ms", dt * 1000);
            telemetry.update();
        }
        mech.stopAll();
    }

    private boolean arrived(Pose target, ElapsedTime t, double timeoutMs) {
        return follower.atParametricEnd() || follower.pose().distance(target) < AT_POSE_IN || t.milliseconds() > timeoutMs;
    }
}
