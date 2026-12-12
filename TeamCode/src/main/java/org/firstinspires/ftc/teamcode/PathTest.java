package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * ============== PATH TEST: Blue Top Garden route ONLY, slow, no shooter / intake / stopper ==============
 * Same paths and the same pauses as the auto (the shooting / intake times become plain waits).
 *
 * INIT: robot against the top wall, column D, facing the HIVE. Do the ODOMETRY CHECK on the screen first.
 * Then START, and:
 *   HOLD A ............ robot moves (let go = it stops at once)
 *   D-pad up / down ... speed +5% / -5%   (starts at 10%; if the robot stalls, raise it)
 *   B ................. abort (stop for good)
 *
 * SAFETY: if the robot is ever more than OFF_PATH_IN from the path, or outside the field, it STOPS and says
 * the odometry is wrong. That is what a backwards odometry pod looks like (the robot drives away from its target).
 * =======================================================================================================
 */
@TeleOp(name = "Path Test (Blue Top Garden)", group = "Test")
public class PathTest extends LinearOpMode {
    static double START_SPEED = 0.10;
    static final double OFF_PATH_IN = 8, FIELD = 141.5, AT_POSE_IN = 1.5;

    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        ScaledDrivetrain drive = new ScaledDrivetrain(new Mecanum(hardwareMap, Constants.drivetrainConfig));
        Follower follower = new Follower(new PinpointLocalizer(hardwareMap, Constants.localizerConfig), drive, new Foresight(Constants.foresightConfig));
        drive.scale = 0;

        BlueTopGardenPaths r = new BlueTopGardenPaths();
        Object[][] steps = {
                {"WAIT: shoot preloads (3 s)", 3000.0},
                {"Pull off the wall", r.pulloffthewall(), r.pullOffPose()},
                {"Turn toward the garden", r.turntowardthegarden(), r.gardenTurnPose()},
                {"Into the corner", r.intakegardenpollendriveintothecorner(), r.cornerPose()},
                {"WAIT: intake (0.5 s)", 500.0},
                {"Back away from the wall", r.backawayfromthewall(), r.backAwayPose()},
                {"Back to the shooting spot", r.backtotheshootingspot(), r.shootPose()},
                {"WAIT: settle + shoot (3 s)", 3250.0},
                {"Park", r.parkloadingzoneendnearertheHIVE(), r.parkPose()},
        };

        Thread.sleep(500);
        follower.setPose(r.start());
        Pose initPose = r.start();

        while (opModeInInit()) {
            follower.update();
            Pose p = follower.pose();
            telemetry.addLine("PATH TEST - Blue Top Garden. Nothing but the drive moves.");
            telemetry.addData("Pose now", GardenAuto.fmt(p));
            telemetry.addData("Should be", GardenAuto.fmt(initPose));
            telemetry.addLine("ODOMETRY CHECK (push the robot by hand, then put it back):");
            telemetry.addLine("  push it TOWARD the HIVE  -> y must go DOWN");
            telemetry.addLine("  push it toward the BLUE wall (robot's LEFT) -> x must go UP");
            telemetry.addLine("  turn it LEFT (counter-clockwise) -> h must go UP");
            telemetry.addLine("If any of these is backwards, DON'T run it: that pod/IMU direction is wrong.");
            telemetry.addLine("Put it back on the start spot, press STOP then INIT again (resets the pose).");
            telemetry.update();
        }
        if (isStopRequested()) return;

        follower.setPose(r.start());
        int i = 0;
        double speed = START_SPEED;
        boolean upPrev = false, downPrev = false, aborted = false, started = false;
        String fault = null;
        ElapsedTime waitTimer = new ElapsedTime();

        while (opModeIsActive()) {
            follower.update();
            Pose p = follower.pose();

            if (gamepad1.dpad_up && !upPrev) speed = Math.min(1.0, speed + 0.05);
            if (gamepad1.dpad_down && !downPrev) speed = Math.max(0.05, speed - 0.05);
            upPrev = gamepad1.dpad_up; downPrev = gamepad1.dpad_down;
            if (gamepad1.b) aborted = true;

            // ---------- Step through the route ----------
            String stepName = i < steps.length ? (String) steps[i][0] : "DONE";
            double offPath = 0;
            if (fault == null && !aborted && i < steps.length) {
                Object[] s = steps[i];
                if (s[1] instanceof Double) {                          // a pause
                    if (!started) { waitTimer.reset(); started = true; follower.hold(p); }
                    if (waitTimer.milliseconds() >= (Double) s[1]) { i++; started = false; }
                } else {                                               // a path
                    Pose end = (Pose) s[2];
                    if (!started) { follower.follow((Path) s[1]); started = true; }
                    offPath = p.distance(follower.closestPose());
                    if (follower.atParametricEnd() || p.distance(end) < AT_POSE_IN) {
                        follower.hold(end);
                        i++; started = false;
                    }
                }
            }

            // ---------- Safety ----------
            if (fault == null && (offPath > OFF_PATH_IN || p.x() < 0 || p.x() > FIELD || p.y() < 0 || p.y() > FIELD))
                fault = offPath > OFF_PATH_IN
                        ? String.format("OFF THE PATH by %.0f in: odometry is wrong (pod direction / offsets). Re-tune Pinpoint.", offPath)
                        : "OUTSIDE THE FIELD: odometry is wrong. Re-tune Pinpoint.";

            boolean go = gamepad1.a && fault == null && !aborted && i < steps.length;
            drive.scale = go ? speed : 0;
            if (!go) drive.stop();

            telemetry.addData("Step", "%d/%d  %s", Math.min(i + 1, steps.length), steps.length, stepName);
            telemetry.addData("Moving", fault != null ? "STOPPED: " + fault : aborted ? "ABORTED (B)" : go ? "YES (holding A)" : "no: HOLD A");
            telemetry.addData("Speed", "%.0f%%  (D-pad up/down)", speed * 100);
            telemetry.addData("Pose", GardenAuto.fmt(p));
            if (i < steps.length && steps[i].length > 2) telemetry.addData("Target", GardenAuto.fmt((Pose) steps[i][2]));
            telemetry.addData("Off path", "%.1f in (stops at %.0f)", offPath, OFF_PATH_IN);
            telemetry.update();
        }
        drive.scale = 0;
        drive.stop();
    }
}
