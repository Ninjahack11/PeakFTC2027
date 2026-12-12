package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * Garden-side auto. BlueTopGardenAuto / RedBottomGardenAuto pick the route (GardenPaths).
 * Goal: a HIVE TIP in AUTO (20 pts) + LEAVE (3) + PARK (5), with no rule risk.
 *
 * Our up-CELL starts with 3 NECTAR in it (manual 10.3.1); about 3 POLLEN more TIPS the HIVE. After a TIP the CELL
 * we shot at points DOWN, so launching at it again is a G417 risk and can spoil the TIP (manual 10.5.1). So:
 *
 *  1. Drive off the wall to the shooting spot (LEAVE)   shooter spins up on the way. The wall spot is 44-46 in out,
 *                                                        in the dead zone (ball clips the lip); this spot is ~27 in.
 *  2. SHOOT 3 preloads (one at a time, wheel back in the hit window before each)
 *  3. Watch for the TIP (Limelight: our CELL's tags drop ~14 in) up to TIP_WAIT_MS
 *  4. No TIP seen -> SHOOT the 4th ball.  TIP seen -> keep it (TeleOp shoots it at the new up-CELL)
 *  5. Robot EMPTY -> collect the GARDEN POLLEN (G407: never more than 4 at once) and keep them for TeleOp
 *  6. PARK in the loading zone
 *  Safety: every drive has a timeout, every volley has a time limit, and after BAIL_TO_PARK_S it goes to park.
 *  Never crosses to the other alliance's side (G402). Shooter gains / calibration: Shooter Tune + Auto Shooter.
 *
 * Before INIT: turret CENTRED, robot square against its wall, 4 preloads. Don't touch it after INIT.
 */
public abstract class GardenAuto extends LinearOpMode {

    protected abstract GardenPaths route();
    protected abstract String label();
    protected abstract boolean blue();

    static double INTAKE_DWELL_MS = 500;  // time in the corner with the intake running
    static double SETTLE_MS = 250;        // let the robot stop wobbling before a volley
    static double TIP_WAIT_MS = 1500;     // how long to watch for the TIP before shooting the 4th ball
    static double TAGS_GONE_MS = 500;     // our CELL's tags vanish this long = it tipped (they face under the HIVE now)
    static double BAIL_TO_PARK_S = 24;    // past this, go park no matter what (30 s auto)
    static boolean COLLECT_GARDEN = true; // empty after the volley -> pick up the 4 GARDEN POLLEN for TeleOp

    static final double DRIVE_TIMEOUT_MS = 3500, PARK_TIMEOUT_MS = 5000;
    static final double AT_POSE_IN = 1.5;

    private enum Step { TO_SPOT, SETTLE, SHOOT3, WATCH_TIP, SHOOT4, TO_GARDEN, INTO_CORNER, DWELL, BACK_AWAY, PARK, DONE }

    private Follower follower;
    private Limelight3A limelight;
    private final FieldLocalizer hive = new FieldLocalizer();   // used here only to see the HIVE tip
    private int ourCluster, ourTagFrames = 0;
    private double ourTagsMs = -1e9;
    private double llLastTs = -1, cameraPitchDeg = CAMERA_PITCH_DEG == 0 ? 45 : CAMERA_PITCH_DEG;   // team measurement: 45 deg up (Quickstart)

    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        final boolean red = !blue();
        GardenPaths paths = route();
        follower = Constants.create(hardwareMap);
        AutoMechanisms mech = new AutoMechanisms();
        mech.init(hardwareMap);
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        } catch (Exception e) { limelight = null; }
        loadCameraPitch();

        Pose spot = paths.shootPose();
        Path toSpot = Paths.line(paths.start(), spot).constant(spot);
        Path toGarden = Paths.line(spot, paths.gardenTurnPose()).linear(spot, paths.gardenTurnPose());
        Path intoCorner = paths.intakegardenpollendriveintothecorner();
        Path backAway = paths.backawayfromthewall();
        Path parkFromSpot = paths.parkloadingzoneendnearertheHIVE();
        Path parkFromGarden = Paths.line(paths.backAwayPose(), paths.parkPose()).constant(paths.parkPose());

        AutoShot planner = new AutoShot(blue(), spot);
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
            if (planner.ready) telemetry.addData("Shot", "%.0f in: %s | turret %+.1f deg", planner.plans[0].distIn, planner.plans[0].note, planner.plans[0].turretAimDeg);
            telemetry.addData("TIP check", limelight == null ? "NO LIMELIGHT: the 4th ball is kept (can't see a TIP)" : "Limelight OK");
            telemetry.addData("Shooter gains", mech.gainSource);
            telemetry.update();
        }
        if (isStopRequested()) return;

        follower.setPose(paths.start());
        ElapsedTime match = new ElapsedTime(), stepTimer = new ElapsedTime(), loop = new ElapsedTime();
        AutoShot.Plan shot = planner.ready ? planner.plans[0] : new AutoShot.Plan();

        // 1. off the wall to the spot, spinning up on the way
        mech.shooterOn = true;
        mech.targetRpm = shot.rpm;
        mech.turretAimDeg = shot.turretAimDeg;
        mech.intakeMode = AutoMechanisms.IntakeMode.HOLD;
        follower.follow(toSpot);
        Step step = Step.TO_SPOT;
        int shotsBefore = 0, fired = 0;
        boolean tipSeen = false;
        final int startSigma = hive.sigma(red);
        // our up-CELL's 4 tags: BLUE far cell 42-45, RED audience cell 34-37 (match start)
        ourCluster = BiobuzzField.clusterOf(red ? 34 : 42);

        while (opModeIsActive()) {
            double dt = Math.max(loop.seconds(), 1e-3);
            loop.reset();
            follower.update();
            PoseHandoff.savePedro(red, follower.pose().x(), follower.pose().y(), follower.pose().heading());   // for Match TeleOp
            watchHive(red);
            if (hive.sigma(red) != startSigma) tipSeen = true;
            // After a TIP our CELL points down and its tags face under the HIVE: the camera simply loses them
            if (step == Step.WATCH_TIP && ourTagFrames >= 10 && System.nanoTime() / 1e6 - ourTagsMs > TAGS_GONE_MS) tipSeen = true;

            // Safety: running out of time -> go park now
            if (match.seconds() > BAIL_TO_PARK_S && step.ordinal() < Step.PARK.ordinal()) {
                mech.volley = AutoMechanisms.Volley.IDLE;
                step = startPark(mech, step.ordinal() >= Step.TO_GARDEN.ordinal() ? parkFromGarden : parkFromSpot, stepTimer);
            }

            switch (step) {
                case TO_SPOT:
                    if (arrived(spot, stepTimer, DRIVE_TIMEOUT_MS)) {
                        follower.hold(spot);
                        step = Step.SETTLE; stepTimer.reset();
                    }
                    break;
                case SETTLE:
                    if (stepTimer.milliseconds() >= SETTLE_MS) {
                        shotsBefore = mech.shots;
                        mech.startVolley(3, shot.halfWindowRpm);
                        step = Step.SHOOT3; stepTimer.reset();
                    }
                    break;
                case SHOOT3:
                    if (mech.volleyDone()) {
                        fired = mech.shots - shotsBefore;
                        step = Step.WATCH_TIP; stepTimer.reset();
                    }
                    break;
                case WATCH_TIP:
                    // TIP seen: stop shooting at this CELL (it now points down). Not seen: the 4th ball may be the one we need.
                    if (tipSeen || limelight == null || ourTagFrames < 10) {   // can't watch the CELL: keep the 4th ball (safe)
                        step = afterVolley(mech, fired, paths, toGarden, parkFromSpot, stepTimer);
                    } else if (stepTimer.milliseconds() >= TIP_WAIT_MS) {
                        shotsBefore = mech.shots;
                        mech.startVolley(1, shot.halfWindowRpm);
                        step = Step.SHOOT4; stepTimer.reset();
                    }
                    break;
                case SHOOT4:
                    if (mech.volleyDone()) {
                        fired += mech.shots - shotsBefore;
                        step = afterVolley(mech, fired, paths, toGarden, parkFromSpot, stepTimer);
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
                        step = startPark(mech, parkFromGarden, stepTimer);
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
            telemetry.addData("Pose", fmt(follower.pose()));
            telemetry.addData("Shooter", "%s | %.0f / %.0f RPM | volley %s %d/%d | fired %d",
                    mech.shooterOn ? "ON" : "OFF", mech.rpm, mech.targetRpm, mech.volley, mech.volleyShots, mech.volleyBalls, fired);
            telemetry.addData("HIVE", tipSeen ? "TIPPED (20 pts)" : "not tipped yet" + (Double.isNaN(hive.camHeightIn) ? " (learning camera height)" : ""));
            telemetry.addData("Intake", mech.volley == AutoMechanisms.Volley.FEEDING ? (mech.pushing ? "FEEDING" : "waiting for wheel") : mech.intakeMode.toString());
            telemetry.addData("Loop", "%.0f ms", dt * 1000);
            telemetry.update();
        }
        mech.stopAll();
        if (limelight != null) limelight.stop();
    }

    /** After shooting: empty -> collect the GARDEN for TeleOp; still holding a ball -> park (G407: max 4 held). */
    private Step afterVolley(AutoMechanisms mech, int fired, GardenPaths paths, Path toGarden, Path parkFromSpot, ElapsedTime stepTimer) {
        mech.shooterOn = false;
        if (COLLECT_GARDEN && fired >= 4) {
            mech.intakeMode = AutoMechanisms.IntakeMode.COLLECT;
            follower.follow(toGarden);
            stepTimer.reset();
            return Step.TO_GARDEN;
        }
        return startPark(mech, parkFromSpot, stepTimer);
    }

    private Step startPark(AutoMechanisms mech, Path park, ElapsedTime stepTimer) {
        mech.shooterOn = false;
        mech.turretAimDeg = 0;                // back to centre: TeleOp keeps the same encoder zero
        mech.intakeMode = AutoMechanisms.IntakeMode.HOLD;
        follower.follow(park);
        stepTimer.reset();
        return Step.PARK;
    }

    /** Feeds every new Limelight frame of HIVE tags to the FieldLocalizer, which tracks the HIVE tilts from tag heights. */
    private void watchHive(boolean red) {
        Pose p = follower.pose();
        double now = System.nanoTime() / 1e6;
        hive.odom(now, p.x(), p.y(), p.heading(), 0);
        if (limelight == null) return;
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getTimestamp() == llLastTs || r.getStaleness() > VISION_MAX_STALE_MS) return;
        llLastTs = r.getTimestamp();
        double pitch = Math.toRadians(cameraPitchDeg);
        List<FieldLocalizer.Obs> obs = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (!BiobuzzField.isTag(f.getFiducialId())) continue;
            Pose3D cp = f.getTargetPoseCameraSpace();
            if (cp == null) continue;
            Position q = cp.getPosition().toUnit(DistanceUnit.MM);
            if (q.z <= 0) continue;
            double fwd = q.z * Math.cos(pitch) + q.y * Math.sin(pitch), up = q.z * Math.sin(pitch) - q.y * Math.cos(pitch);
            obs.add(new FieldLocalizer.Obs(f.getFiducialId(), fwd / 25.4, -q.x / 25.4, up / 25.4));
            if (BiobuzzField.clusterOf(f.getFiducialId()) == ourCluster) { ourTagsMs = now; ourTagFrames++; }
        }
        hive.frame(now - r.getStaleness() - r.getCaptureLatency() - r.getTargetingLatency(), obs, 0, 0, 0, 0, 0);
    }

    /** Camera tilt measured by the Auto Shooter test (needed to tell a raised CELL's tags from a lowered one's). */
    private void loadCameraPitch() {
        File f = FlywheelControl.gainsFile();
        if (!f.exists()) return;
        for (String line : ReadWriteFile.readFile(f).split("\n")) {
            String[] p = line.trim().split(" ");
            if (p[0].equals("angle") && p.length >= 2) {
                try { cameraPitchDeg = Double.parseDouble(p[1]); } catch (NumberFormatException ignored) { }
            }
        }
    }

    /** Path finished, or already on the spot, or out of time for this drive. */
    private boolean arrived(Pose target, ElapsedTime t, double timeoutMs) {
        return follower.atParametricEnd() || follower.pose().distance(target) < AT_POSE_IN || t.milliseconds() > timeoutMs;
    }

    static String fmt(Pose p) {
        return String.format("x %.1f  y %.1f  h %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
