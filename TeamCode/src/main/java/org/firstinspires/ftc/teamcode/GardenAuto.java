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
 * Garden-side auto. BlueTopGardenAuto / RedBottomGardenAuto pick the route (GardenPaths).
 * Goal: a HIVE TIP in AUTO (20 pts) + LEAVE (3) + PARK (5), with no rule risk.
 *
 * SHOOTING = Match TeleOp's shooting (TrackingShooter via AutoShooter): Limelight + odometry tracking, turret on the
 * CELL the camera sees, "most room" RPM from the saved makes, same wheel control and feeding. From the TeleOp's tested
 * From TeleOp's SQUARE spot (TrackingShooter.sideSpot): 46 in from the ball exit, 35 deg to the side away from the
 * other HIVE, robot square to the field (Dec 13).
 *
 * Our up-CELL starts with 3 NECTAR in it (manual 10.3.1); about 3 POLLEN more TIPS the HIVE. After a TIP the CELL
 * we shot at points DOWN, so launching at it again is a G417 risk and can spoil the TIP (manual 10.5.1). So:
 *
 *  1. Pull straight off the wall, then to the side spot (LEAVE)             wheel spins up, turret tracks
 *  2. SHOOT 3 preloads (TeleOp feeding: each ball in the hit window)
 *  3. Watch for the TIP (tag heights, or our CELL's tags vanish) up to TIP_WAIT_MS
 *  4. No TIP seen -> SHOOT the 4th ball.  TIP seen -> keep it (TeleOp shoots it at the new up-CELL)
 *  5. Robot EMPTY -> collect the GARDEN POLLEN (G407: never more than 4 at once) and keep them for TeleOp
 *  6. PARK in the loading zone (turret back to centre: TeleOp keeps the encoder zero)
 *  Safety: every drive has a timeout, every volley has a time limit, and after BAIL_TO_PARK_S it goes to park.
 *  Never crosses to the other alliance's side (G402).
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
    // Dec 13 (team): after shooting the intake runs in REVERSE while driving (no NECTAR pulled in), so no garden pickup.
    static boolean COLLECT_GARDEN = false; // true = empty after the volley -> pick up the 4 GARDEN POLLEN for TeleOp
    static final int PRELOADS = 4;

    static final double DRIVE_TIMEOUT_MS = 3500, PARK_TIMEOUT_MS = 5000;
    static final double AT_POSE_IN = 1.5;

    private enum Step { PULL_OFF, TO_SPOT, SETTLE, SHOOT3, WATCH_TIP, SHOOT4, TO_GARDEN, INTO_CORNER, DWELL, BACK_AWAY, PARK, DONE }

    private Follower follower;

    @Override
    public void runOpMode() throws InterruptedException {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        final boolean red = !blue();
        GardenPaths paths = route();
        follower = Constants.create(hardwareMap);
        AutoShooter gun = new AutoShooter(follower, red);
        TrackingShooter sh = gun.sh;

        final int startSigma = red ? BiobuzzField.RED_START_SIGMA : BiobuzzField.BLUE_START_SIGMA;
        Pose spot = AutoShooter.shootSpot(red, startSigma);           // TeleOp's SQUARE spot: 46 in, 35 deg, away side
        Path pullOff = paths.pulloffthewall();                         // straight off the wall first (no sliding along it)
        Path toSpot = Paths.line(paths.pullOffPose(), spot).linear(paths.pullOffPose(), spot);
        Path toGarden = Paths.line(spot, paths.gardenTurnPose()).linear(spot, paths.gardenTurnPose());
        Path intoCorner = paths.intakegardenpollendriveintothecorner();
        Path backAway = paths.backawayfromthewall();
        Path parkFromSpot = paths.parkFrom(spot);
        Path parkFromGarden = Paths.line(paths.backAwayPose(), paths.parkPose()).constant(paths.parkPose());

        Thread.sleep(500);                    // let the Pinpoint boot before setting the pose
        gun.init(hardwareMap, paths.start());

        while (opModeInInit()) {
            gun.initLoop();
            telemetry.addLine(label());
            telemetry.addLine("Turret CENTRED? Robot against the wall at its start tile? 4 preloads? Don't touch it now.");
            telemetry.addData("Pose", fmt(follower.pose()));
            telemetry.addData("Start should be", fmt(paths.start()));
            telemetry.addData("Shoots from", "%s (TeleOp SQUARE spot: %.0f in, %.0f deg to the side)", fmt(spot), TrackingShooter.SIDE_SPOT_IN, TrackingShooter.SIDE_SPOT_DEG);
            telemetry.addData("Calibration", "%d saved makes | %s", sh.savedMakes, sh.fitBusy ? "fitting... (wait before START)" : sh.fitNote);
            telemetry.addData("Limelight", sh.limelight == null ? "NOT FOUND: aims by odometry, the 4th ball is kept (can't see a TIP)"
                    : String.format("%s | HIVE tags in view: %d", sh.limelight.isConnected() ? "connected" : "NOT CONNECTED", sh.tagsThisFrame));
            telemetry.addData("HIVE", "our up cell: %s", sh.loc.sigma(red) == startSigma ? "match start (OK)" : "ALREADY TIPPED?");
            telemetry.update();
        }
        if (isStopRequested()) return;

        gun.setStart(paths.start());
        ElapsedTime match = new ElapsedTime(), stepTimer = new ElapsedTime();

        // 1. pull straight off the wall, then to the side spot, spinning up on the way (turret tracks)
        gun.spinUp = true;
        gun.intake = TrackingShooter.Intake.HOLD;
        gun.holdTurretDeg = Double.NaN;
        follower.follow(pullOff);
        Step step = Step.PULL_OFF;
        int fired = 0;
        boolean tipSeen = false;
        int tagFramesAtStart = 0;

        while (opModeIsActive()) {
            gun.update();
            PoseHandoff.savePedro(red, follower.pose().x(), follower.pose().y(), follower.pose().heading());   // for Match TeleOp
            double now = AutoShooter.now();
            if (sh.loc.sigma(red) != startSigma) tipSeen = true;
            // After a TIP our CELL points down and its tags face under the HIVE: the camera simply loses them
            if (step == Step.WATCH_TIP && sh.ourTagFrames - tagFramesAtStart >= 10 && now - sh.ourTagsMs > TAGS_GONE_MS) tipSeen = true;

            // Safety: running out of time -> go park now
            if (match.seconds() > BAIL_TO_PARK_S && step.ordinal() < Step.PARK.ordinal()) {
                gun.stopVolley();
                step = startPark(gun, step.ordinal() >= Step.TO_GARDEN.ordinal() ? parkFromGarden : parkFromSpot, stepTimer, fired + (step == Step.SHOOT3 || step == Step.SHOOT4 ? gun.volleyFired() : 0));
            }

            switch (step) {
                case PULL_OFF:
                    if (arrived(paths.pullOffPose(), stepTimer, DRIVE_TIMEOUT_MS)) {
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
                        tagFramesAtStart = sh.ourTagFrames;
                        gun.startVolley(3);
                        step = Step.SHOOT3; stepTimer.reset();
                    }
                    break;
                case SHOOT3:
                    if (gun.volleyDone()) {
                        fired = gun.volleyFired();
                        step = Step.WATCH_TIP; stepTimer.reset();
                    }
                    break;
                case WATCH_TIP:
                    // TIP seen: stop shooting at this CELL (it now points down). Not seen: the 4th ball may be the one we need.
                    boolean canWatch = sh.limelight != null && sh.ourTagFrames - tagFramesAtStart >= 10;
                    if (tipSeen || !canWatch) {   // can't watch the CELL: keep the 4th ball (safe)
                        step = afterVolley(gun, fired, toGarden, parkFromSpot, stepTimer);
                    } else if (stepTimer.milliseconds() >= TIP_WAIT_MS) {
                        gun.startVolley(1);
                        step = Step.SHOOT4; stepTimer.reset();
                    }
                    break;
                case SHOOT4:
                    if (gun.volleyDone()) {
                        fired += gun.volleyFired();
                        step = afterVolley(gun, fired, toGarden, parkFromSpot, stepTimer);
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
                        step = startPark(gun, parkFromGarden, stepTimer, 0);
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

            telemetry.addData("Step", "%s (%.1f s)", step, match.seconds());
            telemetry.addData("Pose", fmt(follower.pose()));
            telemetry.addData("Shooter", gun.status());
            telemetry.addData("Fired", "%d", fired);
            telemetry.addData("Turret", "%.1f deg | %s", sh.turretDeg, sh.aim);
            telemetry.addData("HIVE", tipSeen ? "TIPPED (20 pts)" : "not tipped yet" + (Double.isNaN(sh.loc.camHeightIn) ? " (learning camera height)" : ""));
            telemetry.addData("Intake", gun.intake.toString());
            telemetry.update();
        }
        gun.stop();
    }

    /** After shooting: empty -> collect the GARDEN for TeleOp; still holding a ball -> park (G407: max 4 held). */
    private Step afterVolley(AutoShooter gun, int fired, Path toGarden, Path parkFromSpot, ElapsedTime stepTimer) {
        gun.spinUp = false;
        if (COLLECT_GARDEN && fired >= 4) {
            gun.intake = TrackingShooter.Intake.COLLECT;
            gun.holdTurretDeg = 0;            // nothing to aim at while collecting
            follower.follow(toGarden);
            stepTimer.reset();
            return Step.TO_GARDEN;
        }
        return startPark(gun, parkFromSpot, stepTimer, fired);
    }

    /** fired = balls shot so far: all PRELOADS gone -> intake REVERSE on the way (team: never pull in NECTAR); a ball still
     *  in the robot (kept after a TIP, or never shot) -> gentle HOLD, so it isn't spat out. */
    private Step startPark(AutoShooter gun, Path park, ElapsedTime stepTimer, int fired) {
        gun.spinUp = false;
        gun.holdTurretDeg = 0;                // back to centre: TeleOp keeps the same encoder zero
        gun.intake = fired >= PRELOADS ? TrackingShooter.Intake.REVERSE : TrackingShooter.Intake.HOLD;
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
