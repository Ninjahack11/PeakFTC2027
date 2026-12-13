package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/* 
 * ============================ MATCH TELEOP (run "Match RED" or "Match BLUE") ============================
 * Knows where the robot is ON THE FIELD: Pinpoint odometry, corrected by EVERY HIVE tag the Limelight sees (30-45,
 * both alliances' HIVEs), assuming the tags are where the HIVEs put them (BiobuzzField / FieldLocalizer).
 * It works out the HIVE tilts itself (tag heights), so it always aims at OUR UP cell, even when no tag is in view.
 * Shooting: CellShot (measured CELL, real ball flight), calibrated by the "Auto Shooter" test (same saved file).
 *
 * START: after our auto, it starts from the auto's last position (PoseHandoff). Otherwise: robot STILL, TURRET
 * CENTERED, facing AWAY from the drivers (driver SHARE re-does that), and the first HIVE tag seen gives the position.
 * Without the Pinpoint it still drives (robot-centric) and shoots at the default RPM (operator D-pad trims).
 *
 * PS4 CONTROLLERS
 * DRIVER (gamepad 1)
 *   Left stick ........ drive (field-centric: up = away from you)      Right stick X ... turn
 *   R2 (hold) ......... SHOOT right where you are: aims, spins to the target RPM, then the stopper opens and stays
 *                       open while R2 is held, intake at full power. No distance limits (Dec 13). Wheel not at
 *                       the target RPM = stopper stays SHUT and the controller buzzes until it is.
 *   L2 (hold) ......... INTAKE while held: collect balls, stopper stays CLOSED
 *   R1 (hold) ......... INTAKE REVERSE (stopper closed), same as the operator's R1
 *   SQUARE (hold) ..... drive to THE SIDE SPOT: 46 in out, 35 deg to the side of our up CELL, on the side AWAY from
 *                       the other alliance's HIVE, robot square to the field (turret aims). Same spot as the autos.
 *   TRIANGLE (hold) ... AUTO-PARK in our LOADING ZONE (rumbles at 0:20 left)
 *   CIRCLE ............ STOP shooter + intake + feeding     CROSS ... back to automatic (stopper too)
 *   L1 ................ STOPPER BY HAND: toggles OPEN / CLOSED, overrides everything (CROSS = automatic again)
 *   SHARE ............. "robot is facing away from me now" (heading reset)
 *   INIT: D-pad left/right picks the START SPOT
 *
 * OPERATOR (gamepad 2) -- optional
 *   D-pad up / down ... RPM +25 / -25   TRIANGLE ... trim 0   SQUARE / CIRCLE ... turret left / right (hold)
 *   OPTIONS ........... turret auto-aim on / off
 *   TARGET = the middle of our up CELL: where the Limelight SEES it (any of its tags, even one far-corner tag from
 *            an angle), carried by the odometry between frames; odometry alone when its tags are out of view.
 *            Aim + RPM = the simulated "most room" shot for that spot (CellShot.solveBest).
 *   HIVE TIPS: found from tag heights (also a HIVE already tipped before TeleOp). Switches to the raised CELL by
 *            itself: RPM, aim and the SQUARE spots all redo for it (driver rumbles twice).
 *   R1 (hold) ......... INTAKE REVERSE (stopper closed) to clear a jam
 *   D-pad left/right .. AIM TRIM 0.5 deg left/right (saved)   CROSS ... "that went in": save this spot + RPM, refit
 *   L1 + D-pad up/down  ALL RPM 3% faster / slower, every distance, saved (autos too)
 *   SHARE (hold 2 s) .. DELETE all saved makes: RPM from physics again (then re-save good ones with CROSS)
 *   LEFT STICK PRESS .. SHOT TRACKER on / off (for RPM testing; works on the Logitech operator pad, PS4 touchpad too).
 *                       While on, the operator's buttons ONLY record the last volley's balls, one press per ball:
 *                       A (PS4 CROSS) in, X (SQUARE) short, Y (TRIANGLE) long, B (CIRCLE) hit the rim and bounced out,
 *                       D-pad left / right missed left / right, D-pad down undo. BACK-hold delete is off while on. The screen shows only
 *                       the table (distance / side angle / target RPM / wheel RPM / result): take ONE photo of it.
 *                       Also saved to /sdcard/FIRST/settings/shot_track.txt.
 * ==========================================================================================================
 */
public abstract class MatchTeleOp extends LinearOpMode {
    protected abstract boolean isRedAlliance();

    static final double IN = 25.4;
    static final double TRIM_STEP = 50;
    // Driving, odometry, motor directions and Pinpoint pods all come from Pedro's tuned config (pedro/Constants.java,
    // same values as the Quickstart's "measured on the current robot" Constants): one source for TeleOp and autos.
    static final double ARRIVE_IN = 3, STICK_TAKEOVER = 0.15, RETARGET_IN = 3;
    // SQUARE: the two favourite shooting spots, one each side of our up CELL (angled, not too sharp), at the tested
    // shooting distance (TrackingShooter.FAV_DIST_IN = 40 in, team field test). One of the 4 spots per alliance hits a
    // wall/flower and is skipped.
    // Dec 13: SQUARE = TrackingShooter.sideSpot (46 in, 35 deg, away from the other HIVE, robot square to the field).
    static final double FAV_DIST_IN = TrackingShooter.SIDE_SPOT_IN, FAV_SIDE_DEG = TrackingShooter.SIDE_SPOT_DEG;
    static final double REPLAN_MS = 500, WAYPOINT_IN = 6, TURN_NEAR_IN = 15;
    static final double AUTO_DRIVE_MAX = 0.55, AUTO_DRIVE_KP = 0.03, AUTO_TURN_KP = 1.2, AUTO_TURN_MAX = 0.4;
    static final double DRIVE_RAMP_PER_S = 4.0;       // drive powers change at most this much per second (0 -> 1 in 0.25 s)
    // Stall guard: pushing a wall at full power stalls all 4 drive motors = the biggest current draw = brown-out.
    static final double SPINUP_DRIVE_CAP = 0.7;                         // drive power cap while the shooter spins up
    static final double STALL_CMD = 0.5, STALL_SPEED_IN_S = 3, STALL_MS = 250, STALL_POWER = 0.3;
    static final double MATCH_S = 120, PARK_WARN_S = 20;
    static final int MIN_FIXES_TO_DRIVE = 15;
    // POSITION LOCK (HOLD) REMOVED: it made the robot drive off at START (Pedro holding the spot with a wrong-way
    // Pinpoint pod chases the wrong direction). Sticks released = wheels stop.

    /** All the tracking, aiming, RPM, wheel, stopper and intake code: shared with the autos. */
    private final TrackingShooter sh = new TrackingShooter();

    /** A straight drive from a to b doesn't go through the HIVE. */
    static boolean clearPath(double ax, double ay, double bx, double by, double bh) {
        return FieldPlanner.fits(bx, by, bh);       // the planner routes around walls / HIVE / FLOWERS; the goal must fit
    }

    static double[] spotFor(boolean red, int sigma, double dIn, double sideDeg) { return TrackingShooter.spotFor(red, sigma, dIn, sideDeg); }

    private Follower follower;
    private final boolean[] held = new boolean[24];

    // ---- SHOT TRACKER (operator TOUCHPAD): one row per ball, for fitting RPM(distance, side angle) ----
    private boolean trackMode = false;
    private final List<String> trackRows = new ArrayList<>();
    private int trackIn = 0, trackNo = 0;
    /** Last volley, captured while R2 was held: {distance in, side deg, target RPM, wheel RPM, battery V}. NaN = none yet. */
    private final double[] trackSnap = {Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    /** Balls of the current / last volley (TrackingShooter's per-ball log): the k-th button press is the k-th ball. */
    private int trackVolleyFirst = 0, trackVolleyUsed = 0;
    private final List<Boolean> trackRowFromBall = new ArrayList<>();

    /** One result button = one ball. Uses that ball's own numbers (wheel speed just before it, aim, speed) when the
     *  shooter saw it leave; else the volley's numbers (marked *). */
    private void trackAdd(String code, TrackingShooter sh) {
        double[] r = trackVolleyFirst + trackVolleyUsed < sh.shotsLogged ? sh.shotRecord(trackVolleyFirst + trackVolleyUsed) : null;
        double d = r != null ? r[1] : trackSnap[0], sd = r != null ? r[2] : trackSnap[1], tgt = r != null ? r[3] : trackSnap[2];
        double wheelBefore = r != null ? r[4] : trackSnap[3], low = r != null ? r[5] : Double.NaN, volts = r != null ? r[6] : trackSnap[4];
        double aimE = r != null ? r[7] : Double.NaN, spd = r != null ? r[8] : Double.NaN;
        if (Double.isNaN(tgt)) return;                               // no volley shot yet: nothing to record
        if (r != null) trackVolleyUsed++;
        trackRowFromBall.add(r != null);
        trackNo++;
        if (code.equals("IN")) trackIn++;
        String ds = Double.isNaN(d) ? "--" : String.format("%.0f", d), ss = Double.isNaN(sd) ? "--" : String.format("%+.0f", sd);
        trackRows.add(String.format("%d) %s/%s/%.0f/%.0f%s %s", trackNo, ds, ss, tgt, wheelBefore, r != null ? "" : "*", code));
        trackSave(String.format(java.util.Locale.US, "%d,%s,%s,%.0f,%.0f,%.0f,%.2f,%.2f,%.1f,%s,%s", trackNo, ds, ss, tgt, wheelBefore, low, volts, aimE, spd,
                code, r != null ? "ball" : "volley"));
    }

    private void trackUndo() {
        if (trackRows.isEmpty()) return;
        String last = trackRows.remove(trackRows.size() - 1);
        if (last.endsWith(" IN")) trackIn--;
        if (trackRowFromBall.remove(trackRowFromBall.size() - 1) && trackVolleyUsed > 0) trackVolleyUsed--;
        trackNo--;
        trackSave("UNDO " + (trackNo + 1));
    }

    private static void trackSave(String line) {
        try (java.io.FileWriter fw = new java.io.FileWriter(AppUtil.getInstance().getSettingsFile("shot_track.txt"), true)) {
            fw.write(line + "\n");
        } catch (Exception ignored) { }
    }

    private boolean pressed(boolean now, int i) { boolean p = now && !held[i]; held[i] = now; return p; }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        telemetry.setMsTransmissionInterval(100);
        final boolean red = isRedAlliance();
        final double allianceFwd = red ? 0 : Math.PI;           // "away from the drivers" in field terms (position / heading)
        // Field-centric STICK direction. Only the sticks use this; position, heading, turret aim and the SHARE reset use
        // allianceFwd. (Dec 12: a 180 deg flip for red was tried and drove wrong on the robot -> back to allianceFwd.)
        final double stickFwd = allianceFwd;
        Gamepad driver = SWAP_CONTROLLERS ? gamepad2 : gamepad1;
        Gamepad operator = SWAP_CONTROLLERS ? gamepad1 : gamepad2;
        final FieldLocalizer loc = sh.loc;

        // ----- hardware -----
        DcMotor[] plain = null;                              // only if Pedro / the Pinpoint can't start
        try {
            follower = Constants.create(hardwareMap);       // drivetrain + Pinpoint, Pedro's tuned values
        } catch (Exception e) {
            follower = null;
            plain = new DcMotor[]{hardwareMap.get(DcMotor.class, FL_NAME), hardwareMap.get(DcMotor.class, FR_NAME),
                    hardwareMap.get(DcMotor.class, BL_NAME), hardwareMap.get(DcMotor.class, BR_NAME)};
            boolean[] rev = {REVERSE_FL, REVERSE_FR, REVERSE_BL, REVERSE_BR};
            for (int i = 0; i < 4; i++) {
                plain[i].setDirection(rev[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                plain[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                plain[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        }
        final boolean pedro = follower != null;
        if (pedro) follower.holdEnd.set(false);              // no hold at the end of an auto-drive: we take over there

        // After our auto the turret encoder still counts from the auto's INIT (turret centred there): keep that zero.
        // Otherwise (practice) the turret must be CENTRED at INIT.
        final boolean afterAuto = PoseHandoff.available(red);
        sh.init(hardwareMap, red, afterAuto);
        boolean podFaultWarned = false;

        // ----- INIT: the robot is still, so the camera can already find where it is -----
        double[] fromAuto = pedro ? PoseHandoff.take(red) : null;
        if (fromAuto != null) follower.setPose(new Pose(fromAuto[0] + BiobuzzField.PEDRO_CENTER, fromAuto[1] + BiobuzzField.PEDRO_CENTER, fromAuto[2]));   // Pedro field coordinates
        if (pedro) {
            follower.update();
            loc.odom(nowMs(), follower.pose().x(), follower.pose().y(), follower.pose().heading(), 0);
        }
        if (fromAuto != null) loc.setFieldPose(fromAuto[0], fromAuto[1], fromAuto[2]);   // the robot can't move between AUTO and TELEOP
        else loc.setFieldHeading(allianceFwd);   // placed facing away from the drivers
        // Where the robot starts (no auto): the auto start tiles, so odometry knows the field position from the
        // first loop with NO tags needed. Pedro coordinates {x, y, heading deg}. Driver D-pad left/right in INIT.
        final double[][] STARTS = red ? new double[][]{{58.96, 9, 90}, {58.96, 132.5, 270}} : new double[][]{{82.54, 132.5, 270}, {82.54, 9, 90}};
        final String[] START_NAMES = red ? new String[]{"RED bottom wall (Red Bottom Garden auto spot)", "RED top wall (Red Top auto spot)", "UNKNOWN: face away from drivers, find with tags"}
                : new String[]{"BLUE top wall (Blue Top Garden auto spot)", "BLUE bottom wall (Blue Bottom auto spot)", "UNKNOWN: face away from drivers, find with tags"};
        int startIdx = 0;
        double[] initPose = null;
        while (opModeInInit()) {
            double tnow = nowMs();
            if (fromAuto == null) {
                if (pressed(driver.dpad_right, 10)) startIdx = (startIdx + 1) % START_NAMES.length;
                if (pressed(driver.dpad_left, 11)) startIdx = (startIdx + START_NAMES.length - 1) % START_NAMES.length;
                double wantH = startIdx < STARTS.length ? Math.toRadians(STARTS[startIdx][2]) : allianceFwd;
                if (Math.abs(BiobuzzField.wrap(loc.pose()[2] - wantH)) > Math.toRadians(1)) loc.setFieldHeading(wantH);   // the spot's heading
                telemetry.addData("START SPOT", START_NAMES[startIdx] + "   (driver D-pad left/right)");
            } else telemetry.addData("START SPOT", "from AUTO (exact)");
            if (pedro) follower.update();
            sh.senseInit(tnow, pedro, pedro ? follower.pose().x() : 0, pedro ? follower.pose().y() : 0, pedro ? follower.pose().heading() : 0);
            telemetry.addData("FIELD POSITION", loc.posKnown ? String.format("FOUND: x %.0f y %.0f in (%s)", loc.pose()[0], loc.pose()[1], loc.note)
                    : "not yet (the turret will search for tags after START)");
            telemetry.addLine(red ? "=== MATCH RED: aims at the RED HIVE's up cell (tags 30-37) ===" : "=== MATCH BLUE: aims at the BLUE HIVE's up cell (tags 38-45) ===");
            telemetry.addLine(afterAuto ? "After AUTO: position + turret zero carried over. START." : "Robot STILL on the chosen START SPOT, TURRET CENTERED. Then START.");
            if (pedro) {
                telemetry.addData("Odometry (Pedro)", "x %.1f  y %.1f  h %.0f deg", follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
                // ODOMETRY CHECK, in the robot's own frame from where INIT started: push the robot by hand
                if (initPose == null) initPose = new double[]{follower.pose().x(), follower.pose().y(), follower.pose().heading()};
                double dx = follower.pose().x() - initPose[0], dy = follower.pose().y() - initPose[1], h0 = initPose[2];
                telemetry.addData("ODOMETRY CHECK (push by hand)", "forward %+.1f in | left %+.1f in | turned left %+.0f deg  (each must go UP)",
                        dx * Math.cos(h0) + dy * Math.sin(h0), -dx * Math.sin(h0) + dy * Math.cos(h0),
                        Math.toDegrees(BiobuzzField.wrap(follower.pose().heading() - h0)));
                telemetry.addData("TURRET CHECK (turn it by hand)", "%+.0f deg  (turn it LEFT 90 deg: must read about +90)", sh.readTurretDeg());
            }
            else telemetry.addLine("!!! PEDRO / PINPOINT FAILED: robot-centric driving only, default RPM. Check the pinpoint cable/config.");
            // "found" = it's in the robot configuration; CONNECTED = pictures are actually arriving
            telemetry.addData("Limelight", sh.limelight == null ? "NOT FOUND in the configuration (odometry only)"
                    : sh.limelight.isConnected() ? String.format("CONNECTED, sending pictures | HIVE tags in view: %d", sh.tagsThisFrame)
                    : "found in the configuration but NOT CONNECTED (no pictures): check its USB cable / port, power-cycle, wait 20 s");
            telemetry.addData("Calibration", sh.savedMakes + " saved shots" + (sh.fitNote.isEmpty() ? "" : " | " + sh.fitNote));
            telemetry.update();
        }

        String startNote = fromAuto != null ? "from AUTO" : "found with tags";
        boolean startKnown = fromAuto != null;
        if (fromAuto == null && pedro && startIdx < STARTS.length) {
            double[] st = STARTS[startIdx];
            // the tags already found the robot during INIT and it ISN'T on the chosen start spot: believe the tags
            double[] tp = loc.fixes >= 10 ? loc.pose() : null;
            double sx = st[0] - BiobuzzField.PEDRO_CENTER, sy = st[1] - BiobuzzField.PEDRO_CENTER, sh0 = Math.toRadians(st[2]);
            // heading ALWAYS from the chosen spot (the Pinpoint carries it); only the POSITION may come from the tags
            boolean tagsSayElsewhere = tp != null && Math.hypot(tp[0] - sx, tp[1] - sy) > 12;
            double px = tagsSayElsewhere ? tp[0] : sx, py = tagsSayElsewhere ? tp[1] : sy;
            follower.setPose(new Pose(px + BiobuzzField.PEDRO_CENTER, py + BiobuzzField.PEDRO_CENTER, sh0));   // odometry = real field spot
            follower.update();
            loc.odom(nowMs(), follower.pose().x(), follower.pose().y(), follower.pose().heading(), 0);
            loc.setFieldPose(px, py, sh0);
            startNote = tagsSayElsewhere ? START_NAMES[startIdx] + " heading, position from the TAGS" : START_NAMES[startIdx];
            startKnown = true;
        }
        sh.forgetCameraView();           // a camera view from INIT is in the odometry's old coordinates (setPose above)
        boolean fieldCentric = true, wasReady = false;
        boolean stopped = false, parkWarned = false;
        String driveNote = "";
        boolean autoActive = false;
        double routeMs = -1e9, fvx = 0, fvy = 0, lastFixCount = 0, lastFixMs = 0;
        java.util.List<double[]> route = null;
        double[] routeGoal = null;
        double dFwd = 0, dLeft = 0, dTurn = 0;
        boolean intakeToggle = false;
        ElapsedTime stallTimer = new ElapsedTime();
        boolean stalled = false;
        ElapsedTime dashTimer = new ElapsedTime();
        String calNote = "";
        ElapsedTime matchTimer = new ElapsedTime();
        boolean driverActive = false;
        ElapsedTime loopTimer = new ElapsedTime();
        boolean driverTookOver = false;
        TrackingShooter.Cmd cmd = new TrackingShooter.Cmd();
        double lastSpeedBuzzMs = -1e9, lastAimBuzzMs = -1e9;
        boolean wasShootingTrack = false;
        ElapsedTime clearHeld = new ElapsedTime();
        boolean clearedThisHold = false;
        int gateOverride = 0;            // driver L1: +1 stopper OPEN, -1 CLOSED, 0 automatic

        while (opModeIsActive()) {
            double dt = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();
            double now = nowMs();

            // ================= WHERE ARE WE =================
            Pose op = new Pose(0, 0, 0);
            double rate = 0, driveSpeed = 0;
            boolean odoOk = false;
            if (pedro) {
                follower.update();
                op = follower.pose();
                Velocity vel = follower.velocity();
                odoOk = !Double.isNaN(op.x()) && !Double.isNaN(op.heading());
                rate = Math.toDegrees(vel.omega);
                driveSpeed = Math.hypot(vel.vx, vel.vy);
            }
            sh.sense(now, dt, odoOk, op.x(), op.y(), op.heading(), rate, driveSpeed);
            boolean podFault = sh.podFault;
            if (podFault && !podFaultWarned) { podFaultWarned = true; driver.rumbleBlips(4); }
            double powerScale = sh.powerScale;
            if (sh.odoResetNow && autoActive) { autoActive = false; follower.manual(DrivePowers.zero()); }
            if (loc.fixes != lastFixCount) { lastFixCount = loc.fixes; lastFixMs = now; }   // last time the tags corrected odometry
            double[] fp = sh.fp;                            // field x, y (in), heading (rad)
            int sigma = sh.sigma;                           // our up CELL (tag heights: follows the HIVE when it tips)
            if (sh.tippedNow) driver.rumbleBlips(2);
            double[] geo = sh.geo;

            // ================= BUTTONS =================
            if (pressed(driver.circle, 7)) stopped = true;                     // stop shooter + intake + feeding
            if (pressed(driver.cross, 8)) { stopped = false; gateOverride = 0; }   // back to automatic (stopper too)
            // L1: stopper BY HAND, toggles OPEN / CLOSED and overrides everything (CROSS = automatic again)
            if (pressed(driver.left_bumper, 9)) gateOverride = gateOverride > 0 ? -1 : 1;
            if (pressed(driver.share, 1) && odoOk) loc.setFieldHeading(allianceFwd);   // "facing away from me now"
            boolean intakeHeld = driver.left_trigger > 0.2 && !stopped;   // L2 HOLD: intake on (stopper CLOSED) while held
            boolean shootHeld = driver.right_trigger > 0.2 && !stopped;    // R2: stopper OPEN + intake feeds (shoot)
            boolean parkHeld = driver.triangle;
            boolean favHeld = driver.square;                               // SQUARE: go to the nearer favourite spot
            // SHOT TRACKER: operator LEFT STICK press (Logitech) or PS4 TOUCHPAD toggles. While on, the operator's buttons only record results (below).
            if (pressed(operator.left_stick_button || operator.touchpad, 16)) {
                trackMode = !trackMode;
                if (trackMode) trackSave("# session " + new java.util.Date() + " | " + (red ? "RED" : "BLUE")
                        + " | n,distIn,sideDeg,targetRpm,wheelBeforeRpm,lowestRpm,batteryV,aimErrDeg,speedInS,result,source");
            }
            if (trackMode) {
                if (pressed(operator.cross, 17)) trackAdd("IN", sh);
                if (pressed(operator.square, 18)) trackAdd("SHORT", sh);
                if (pressed(operator.triangle, 19)) trackAdd("LONG", sh);
                if (pressed(operator.circle, 20)) trackAdd("RIM", sh);
                if (pressed(operator.dpad_left, 21)) trackAdd("LEFT", sh);
                if (pressed(operator.dpad_right, 22)) trackAdd("RIGHT", sh);
                if (pressed(operator.dpad_down, 23)) trackUndo();
            }
            if (pressed(operator.options, 3)) sh.autoAim = !sh.autoAim;
            // operator L1 held + D-pad up/down: ALL shots 3% faster / slower (saved, autos too). Without L1: +-50 RPM now
            boolean scaleMode = operator.left_bumper;
            if (!trackMode && pressed(operator.dpad_up, 4)) { if (scaleMode) calNote = sh.addRpmScale(0.03); else sh.addTrim(TRIM_STEP); }
            if (!trackMode && pressed(operator.dpad_down, 5)) { if (scaleMode) calNote = sh.addRpmScale(-0.03); else sh.addTrim(-TRIM_STEP); }
            if (!trackMode && pressed(operator.triangle, 6)) sh.zeroTrim();
            // AIM TRIM: operator D-pad left/right = 0.5 deg left/right, saved for every match
            if (!trackMode && pressed(operator.dpad_left, 13)) calNote = sh.addAimTrim(0.5);
            if (!trackMode && pressed(operator.dpad_right, 14)) calNote = sh.addAimTrim(-0.5);

            // ================= DRIVE: sticks, or auto-drive (shoot spot / park) =================
            double y = dz(-driver.left_stick_y), x = dz(driver.left_stick_x), rx = dz(driver.right_stick_x);
            boolean sticks = Math.hypot(x, y) > STICK_TAKEOVER || Math.abs(rx) > STICK_TAKEOVER;
            if (sticks || shootHeld || parkHeld || intakeHeld || favHeld) driverActive = true;   // nothing moves until the driver does
            // auto-drive only once the position is confirmed: known start (auto handoff / start spot) or enough tag frames
            boolean confirmed = loc.posKnown && (startKnown || loc.fixes >= MIN_FIXES_TO_DRIVE);
            // the driver moved the sticks during an auto-drive: they're in charge until they let go of SQUARE /
            // TRIANGLE and press it again
            if (!(favHeld || parkHeld)) driverTookOver = false;
            else if (sticks) driverTookOver = true;
            boolean canAuto = confirmed && odoOk && !sticks && !driverTookOver && !podFault;   // bad pod: position is wrong
            double[] auto = null;   // field target {x, y, heading or NaN}
            driveNote = "";
            if (favHeld && canAuto) {
                // THE side spot for the CELL that's up now, on the side AWAY from the other alliance's HIVE (it moves to the
                // other end of the HIVE after a TIP). Robot square to the field, turret turns to the cell (sideSpot).
                double[] best = TrackingShooter.sideSpot(red, sigma);
                double bestD = best == null ? 1e9 : Math.hypot(best[0] - fp[0], best[1] - fp[1]);
                if (best == null) driveNote = "SIDE SPOT: none fits here";
                else if (!clearPath(fp[0], fp[1], best[0], best[1], best[2])) driveNote = "SIDE SPOT: drive around the HIVE first";
                else if (bestD > ARRIVE_IN) {
                    auto = new double[]{best[0], best[1], best[2]};
                    driveNote = String.format("going to the side spot (%.0f in)", bestD);
                } else if (Math.abs(BiobuzzField.wrap(best[2] - fp[2])) > Math.toRadians(4)) {
                    auto = new double[]{fp[0], fp[1], best[2]};                                        // just square up
                    driveNote = "squaring up at the side spot";
                } else driveNote = "AT THE SIDE SPOT: hold R2";
            } else if (parkHeld && canAuto) {
                double zx = red ? -60 : 60, zy = red ? 35 : -35;            // our LOADING ZONE (robot centre partly inside)
                double ph = Math.round(fp[2] / (Math.PI / 2)) * (Math.PI / 2);   // square to the walls: corners clear
                if (clearPath(fp[0], fp[1], zx, zy, ph)) { auto = new double[]{zx, zy, ph}; driveNote = "AUTO-PARK"; }
                else driveNote = "AUTO-PARK: drive around the HIVE first";
            }
            String dbgDrive = "";
            if ((favHeld || parkHeld) && !canAuto && !sticks && driveNote.isEmpty())
                driveNote = !odoOk ? "can't auto-drive: no odometry" : "can't auto-drive yet: position not confirmed (point the camera at a HIVE)";
            if (auto != null && (route == null || routeGoal == null || Math.hypot(auto[0] - routeGoal[0], auto[1] - routeGoal[1]) > RETARGET_IN
                    || now - routeMs > REPLAN_MS)) {
                // plan around the walls, the HIVE legs and the FLOWERS (replanned twice a second as the position updates)
                route = FieldPlanner.plan(fp[0], fp[1], auto[0], auto[1], auto[2]);
                routeGoal = auto;
                routeMs = now;
            }
            if (auto != null && route == null) { driveNote = "no clear way there (walls / HIVE / FLOWER in the way)"; auto = null; }
            if (auto != null) {
                // follow the route: head for the next waypoint, speed from the distance left to the goal. Speed is smoothed
                // in FIELD terms (so turning doesn't bend the path), turning to the final heading only in the last 15 in.
                // move on to the next waypoint only once it's in a straight, clear line (no cutting the HIVE's corners)
                while (route.size() > 1 && (Math.hypot(route.get(0)[0] - fp[0], route.get(0)[1] - fp[1]) < 2
                        || (Math.hypot(route.get(0)[0] - fp[0], route.get(0)[1] - fp[1]) < WAYPOINT_IN
                            && FieldPlanner.clear(fp[0], fp[1], route.get(1)[0], route.get(1)[1])))) route.remove(0);
                double[] wp = route.get(0);
                double toGoal = Math.hypot(auto[0] - fp[0], auto[1] - fp[1]), ex = wp[0] - fp[0], ey = wp[1] - fp[1], d = Math.hypot(ex, ey);
                double sp = toGoal > 0.5 ? Math.min(AUTO_DRIVE_MAX, AUTO_DRIVE_KP * toGoal + 0.08) * powerScale : 0;
                double tvx = d > 0.3 ? sp * ex / d : 0, tvy = d > 0.3 ? sp * ey / d : 0, mx = DRIVE_RAMP_PER_S * dt;
                fvx += clamp(tvx - fvx, mx); fvy += clamp(tvy - fvy, mx);
                double c = Math.cos(fp[2]), sn = Math.sin(fp[2]);
                double tt = toGoal < TURN_NEAR_IN ? clamp(AUTO_TURN_KP * BiobuzzField.wrap(auto[2] - fp[2]), AUTO_TURN_MAX) * powerScale : 0;
                dFwd = fvx * c + fvy * sn; dLeft = -fvx * sn + fvy * c; dTurn += clamp(tt - dTurn, mx);
                double cmdA = Math.hypot(dFwd, dLeft) + Math.abs(dTurn);
                if (cmdA < STALL_CMD || driveSpeed > STALL_SPEED_IN_S || Math.abs(rate) > 20) { stallTimer.reset(); stalled = false; }
                else if (stallTimer.milliseconds() > STALL_MS) stalled = true;
                double kA = stalled ? STALL_POWER / Math.max(cmdA, STALL_POWER) : 1;
                if (sh.spinningUp && cmdA * kA > SPINUP_DRIVE_CAP) kA *= SPINUP_DRIVE_CAP / (cmdA * kA);
                follower.manual(new DrivePowers(dFwd * kA, dLeft * kA, dTurn * kA));
                dbgDrive = String.format("AUTO %.0f in to go, %d legs | fwd %.2f left %.2f turn %.2f", toGoal, route.size(), dFwd, dLeft, dTurn);
                autoActive = true;
            } else {
                if (autoActive) {                            // hand back to the driver
                    autoActive = false;
                    route = null; fvx = 0; fvy = 0;
                }
                // field-centric sticks: up = away from the drivers, whatever way the robot faces
                double h = odoOk ? fp[2] : allianceFwd, a = stickFwd;
                double fx = y * Math.cos(a) + x * Math.sin(a), fy = y * Math.sin(a) - x * Math.cos(a);   // stick -> field
                double fwd = fx * Math.cos(h) + fy * Math.sin(h), left = -fx * Math.sin(h) + fy * Math.cos(h);
                if (!odoOk) { fwd = y; left = -x; }
                // smooth the sticks (big instant changes are the biggest current spikes) and scale on a low battery
                double tf = sticks ? fwd * powerScale : 0, tl = sticks ? left * powerScale : 0, tt = sticks ? -rx * powerScale : 0, mx = DRIVE_RAMP_PER_S * dt;
                dFwd = ramp(dFwd, tf, mx); dLeft = ramp(dLeft, tl, mx); dTurn = ramp(dTurn, tt, mx);   // speed up gently, stop at once
                double cmdD = Math.hypot(dFwd, dLeft) + Math.abs(dTurn);
                if (cmdD < STALL_CMD || driveSpeed > STALL_SPEED_IN_S || Math.abs(rate) > 20) { stallTimer.reset(); stalled = false; }
                else if (stallTimer.milliseconds() > STALL_MS) stalled = true;   // pushing hard, not moving: a wall
                double k = stalled ? STALL_POWER / Math.max(cmdD, STALL_POWER) : 1;
                if (sh.spinningUp && cmdD * k > SPINUP_DRIVE_CAP) k *= SPINUP_DRIVE_CAP / (cmdD * k);   // don't peak with the shooter
                dbgDrive = String.format("fwd %.2f left %.2f turn %.2f%s", dFwd * k, dLeft * k, dTurn * k, stalled ? " | STALLED: power cut" : "");
                if (pedro) follower.manual(new DrivePowers(dFwd * k, dLeft * k, dTurn * k));
                else {                                       // fallback: plain robot-centric mecanum
                    double sx = x * STRAFE_FIX, d = Math.max(Math.abs(y) + Math.abs(sx) + Math.abs(rx), 1.0);
                    plain[0].setPower((y + sx + rx) / d); plain[2].setPower((y - sx + rx) / d);
                    plain[1].setPower((y - sx - rx) / d); plain[3].setPower((y + sx - rx) / d);
                }
            }

            // shooting = R2 held, wherever the robot is (no distance / safe-spot checks for now, Dec 13). Only a SQUARE /
            // TRIANGLE auto-drive in progress holds it off.
            boolean shooting = shootHeld && auto == null;

            // end of match: rumble to go park
            if (!parkWarned && matchTimer.seconds() > MATCH_S - PARK_WARN_S) {
                parkWarned = true;
                driver.rumbleBlips(3);
            }

            // OPERATOR CROSS: "that went in" -> save this spot + RPM (same file as Auto Shooter) and refit the model
            if (!trackMode && pressed(operator.cross, 15)) calNote = sh.saveMake();
            // OPERATOR SHARE held 2 s: delete ALL saved makes (bad saves pushed the RPM up) -> physics RPM again
            if (!operator.share || trackMode) clearHeld.reset();
            else if (clearHeld.milliseconds() > 2000 && !clearedThisHold) { calNote = sh.clearMakes(); clearedThisHold = true; }
            if (!operator.share) clearedThisHold = false;

            // ================= SHOT, TURRET, WHEEL, STOPPER, INTAKE (shared with the autos) =================
            cmd.stopped = stopped;
            cmd.wheelOn = shootHeld || (driverActive && sh.near);   // spins up by itself near our up cell
            cmd.shootHeld = shootHeld;
            cmd.shooting = shooting;
            cmd.reverse = operator.right_bumper || driver.right_bumper;   // R1 (either gamepad): intake REVERSE (clear a jam)
            cmd.intake = intakeHeld ? TrackingShooter.Intake.COLLECT : driverActive ? TrackingShooter.Intake.HOLD : TrackingShooter.Intake.OFF;
            cmd.aimActive = driverActive;
            cmd.manualTurret = !trackMode && (operator.square || operator.circle) ? (operator.square ? TURRET_POWER : 0) - (operator.circle ? TURRET_POWER : 0) : Double.NaN;
            cmd.holdTurretDeg = Double.NaN;
            cmd.searchAllowed = matchTimer.seconds() > 1;
            cmd.gateOverride = gateOverride;
            sh.act(now, dt, cmd);
            boolean ready = sh.ready;
            if (ready && !wasReady) { driver.rumble(60); operator.rumble(60); }
            // R2 held but the wheel isn't up to speed: the stopper stays shut and the driver's controller buzzes
            if (sh.waitingForSpeed && now - lastSpeedBuzzMs > 300) { driver.rumble(200); lastSpeedBuzzMs = now; }
            // at speed but a ball is held: turret not on the cell yet, or moving / turning too fast (short blips)
            if (sh.waitingForAim && now - lastAimBuzzMs > 500) { driver.rumbleBlips(1); lastAimBuzzMs = now; }
            wasReady = ready;
            boolean wheelOn = cmd.wheelOn && !stopped;
            CellShot.Window w = sh.w;
            double targetRpm = sh.targetRpm, rpm = sh.rpm;
            if (shooting && !wasShootingTrack) { trackVolleyFirst = sh.shotsLogged; trackVolleyUsed = 0; }   // new volley: its balls start here
            wasShootingTrack = shooting;
            if (shooting && sh.gateArmed) {   // the volley's numbers, for the SHOT TRACKER
                trackSnap[0] = geo != null ? geo[0] : Double.NaN; trackSnap[1] = geo != null ? geo[1] : Double.NaN;
                trackSnap[2] = targetRpm; trackSnap[3] = sh.rpmFilt; trackSnap[4] = sh.vFilt;
            }

            // ================= TELEMETRY =================
            TelemetryPacket live = new TelemetryPacket();
            live.put("field/x", fp[0]); live.put("field/y", fp[1]); live.put("field/headingDeg", Math.toDegrees(fp[2]));
            live.put("field/tags", sh.tagsThisFrame); live.put("field/jumpIn", loc.lastJumpIn);
            live.put("shooter/rpm", rpm); live.put("shooter/targetRpm", targetRpm); live.put("shooter/feedWindow", sh.feedOk);
            live.put("shot/distIn", geo != null ? geo[0] : 0); live.put("shot/sideDeg", geo != null ? geo[1] : 0);
            live.put("turret/deg", sh.turretDeg); live.put("turret/aimErrDeg", sh.aimErr);
            live.fieldOverlay().setStroke(red ? "red" : "blue").strokeCircle(fp[0], fp[1], 9)
                    .strokeLine(fp[0], fp[1], fp[0] + 12 * Math.cos(fp[2]), fp[1] + 12 * Math.sin(fp[2]));
            if (dashTimer.milliseconds() > 100) { FtcDashboard.getInstance().sendTelemetryPacket(live); dashTimer.reset(); }

            telemetry.addLine(red ? "MATCH RED" : "MATCH BLUE");
            if (podFault) telemetry.addLine("!!! PINPOINT " + sh.ppStatus + " (status light not green): a pod cable is loose. Position can't "
                    + "follow the robot -> turret aims from the camera only, auto-drive OFF. FIX THE CABLE (autos will drive wrong too)");
            else telemetry.addData("PINPOINT", sh.ppStatus == null ? "not found" : sh.ppStatus.toString());
            telemetry.addData("BATTERY", "%.1f V%s%s%s", sh.vFilt, sh.powerNote.isEmpty() ? "" : " | " + sh.powerNote,
                    sh.intakeStalled ? " | intake stalled: holding gently" : "", sh.spinningUp ? " | shooter spin-up: drive capped 70%" : "");
            telemetry.addData("DEBUG drive", "%s | pedro %s", dbgDrive, !pedro ? "OFF" : follower.isBusy() ? "FOLLOWING PATH" : follower.holding() ? "HOLDING" : follower.manual() ? "manual" : "idle");
            telemetry.addData("DEBUG turret", "power %.2f | angle %.1f deg | %s", sh.tcmd, sh.turretDeg, sh.aim);
            telemetry.addData("DEBUG inputs", "driverActive %b | LS %.2f,%.2f RS %.2f | R2 %.2f L2 %.2f | TRIANGLE %b", driverActive,
                    driver.left_stick_x, driver.left_stick_y, driver.right_stick_x, driver.right_trigger, driver.left_trigger, driver.triangle);
            double left = Math.max(0, MATCH_S - matchTimer.seconds());
            telemetry.addData("TIME", String.format("%d:%02d left%s", (int) left / 60, (int) left % 60, left < PARK_WARN_S ? "  >>> PARK: hold TRIANGLE <<<" : ""));
            telemetry.addData("SHOOT", stopped ? "STOPPED (CROSS = automatic again)" : !driveNote.isEmpty() ? driveNote
                    : shooting ? sh.feedNote : ready ? "READY: hold R2" : wheelOn ? "spinning up / aiming" : "shooter idle (spins up near our cell)");
            telemetry.addData("STOPPER", "%s%s (%.2f)%s", gateOverride != 0 ? "BY HAND (L1, CROSS = auto): " : "", sh.gateArmed ? "OPEN" : "closed",
                    sh.gateArmed ? GATE_OPEN_POS : GATE_BLOCK_POS, gateOverride == 0 && shooting && !sh.gateArmed ? " | " + sh.feedNote : "");
            if (sh.tooClose) telemetry.addData("CLOSE IN", String.format("Limelight %.0f in from the tags: can't see them, aiming by odometry", sh.tagDistNow));
            telemetry.addData("SHOT", geo == null ? (loc.posKnown ? "behind / beside the cell: drive in front of it" : "position unknown: default " + (int) targetRpm + " RPM, aim by eye")
                    : w == null ? (sh.winReady ? String.format("%.0f in, %.0f deg: NO SAFE SHOT, move (best: 24-34 in in front, or 54-66 in from the side)", geo[0], geo[1]) : "solving...")
                    : String.format("%.0f in, %.0f deg side | %.0f RPM +-%.0f | aim +-%.1f deg", geo[0], geo[1], sh.shot.rpm(w), sh.half, w.aimHalf()));
            telemetry.addData("RPM", String.format("%.0f / %.0f (all x%.2f)%s", rpm, targetRpm, CellShot.RPM_SCALE, sh.trim != 0 ? String.format(" (trim %+.0f, op TRIANGLE = 0)", sh.trim) : ""));
            // the last 3 balls the shooter saw leave: wheel speed just before each vs its target, and the turret's aim error
            if (sh.shotsLogged > 0) {
                StringBuilder lb = new StringBuilder();
                for (int i = Math.max(0, sh.shotsLogged - 3); i < sh.shotsLogged; i++) {
                    double[] r = sh.shotRecord(i);
                    if (r != null) lb.append(String.format("%s%+.0f rpm %s", lb.length() > 0 ? " | " : "", r[4] - r[3],
                            Double.isNaN(r[7]) ? "" : String.format("%+.1f deg", r[7])));
                }
                telemetry.addData("LAST BALLS", "%s  (%d seen)", lb, sh.shotsLogged);
            }
            telemetry.addData("TURRET", String.format("%.1f deg | %s%s | camera vs odometry %+.1f deg", sh.turretDeg, sh.aim,
                    sh.aimed && sh.autoAim && loc.posKnown ? " | LOCKED" : "", sh.aimCheck));
            // CAMERA CHECK: our CELL's tags in the picture. Head-on and locked, this should be ~0 (the turret points at the
            // CELL); from the side, it's the far-edge offset on purpose.
            telemetry.addData("CAMERA CHECK", now - sh.camTagsMs < 300
                    ? String.format("our tags %+.1f deg from the camera's centre | far-edge aim %.0f%%%s", sh.camTagsDeg, sh.edgeFrac * 100, sh.leftSide ? " | LEFT SIDE +10%" : "")
                    : "our CELL's tags not in view");
            telemetry.addData("FIELD", (loc.posKnown ? String.format("x %.0f  y %.0f in  hdg %.0f deg | %s", fp[0], fp[1], Math.toDegrees(fp[2]), loc.note)
                    : odoOk ? "not found yet: point the camera at any HIVE" : "NO PINPOINT: robot-centric, default RPM") + " | start: " + startNote
                    + (sh.tipNote.isEmpty() ? "" : " | " + sh.tipNote));
            telemetry.addData("HIVES", String.format("our up cell: %s | camera view %s | other HIVE: %s | tag order %s | cam height %s",
                    sigma < 0 ? "AUDIENCE side" : "FAR side",
                    sh.camW > 0 ? String.format("%.1f in off the model (%.0f%%)", sh.mouthOffIn, 100 * sh.camW) : "none (odometry)",
                    loc.sigma(!red) < 0 ? "audience up" : "far up",
                    loc.wSign == 0 ? "learning" : "known", Double.isNaN(loc.camHeightIn) ? "learning" : String.format("%.1f in", loc.camHeightIn)));
            if (sh.limelight != null) telemetry.addData("LIMELIGHT", "%s | last fix %.1f s ago | restarts %d",
                    sh.limelight.isConnected() ? "connected" : "NOT CONNECTED", (now - lastFixMs) / 1000, sh.llRestarts);
            telemetry.addData("CALIBRATION", (sh.fitBusy ? "fitting..." : sh.fitNote) + (calNote.isEmpty() ? "" : " | " + calNote)
                    + (sh.aimTrim != 0 ? String.format(" | aim trim %+.1f", sh.aimTrim) : ""));
            telemetry.addData("DRIVE", (fieldCentric && odoOk ? "FIELD-CENTRIC" : "robot-centric") + String.format(" | intake %s | loop %.0f ms",
                    stopped ? "OFF" : intakeHeld ? "COLLECTING (L2 held)" : "hold", dt * 1000));
            if (trackMode) {   // SHOT TRACKER screen only: one photo = all the data
                telemetry.clear();
                telemetry.addLine(String.format("SHOT TRACKER %s | in %d/%d (%.0f%%) | L-STICK press = exit", red ? "RED" : "BLUE",
                        trackIn, trackNo, trackNo > 0 ? 100.0 * trackIn / trackNo : 0));
                telemetry.addLine("A in  X short  Y long  B rim  <- left  -> right  v undo");
                telemetry.addLine(String.format("NOW %s | %.0f RPM (wheel %.0f) | %.1f V", geo != null
                        ? String.format("%.0f in, %+.0f deg", geo[0], geo[1]) : "no distance", targetRpm, sh.rpmFilt, sh.vFilt));
                telemetry.addLine(Double.isNaN(trackSnap[2]) ? "last volley: none yet (shoot with R2)"
                        : String.format("last volley: %s, %.0f RPM -> press one button per ball",
                        Double.isNaN(trackSnap[0]) ? "no distance" : String.format("%.0f in %+.0f deg", trackSnap[0], trackSnap[1]), trackSnap[2]));
                telemetry.addLine(String.format("balls seen this volley: %d (labelled %d)", sh.shotsLogged - trackVolleyFirst, trackVolleyUsed));
                telemetry.addLine("n) dist/side/target/wheel-before result (* = ball not seen: volley numbers)");
                int from = Math.max(0, trackRows.size() - 40);
                if (from > 0) telemetry.addLine("(" + from + " older rows in shot_track.txt)");
                for (int i = from; i < trackRows.size(); i += 2)
                    telemetry.addLine(trackRows.get(i) + (i + 1 < trackRows.size() ? "   " + trackRows.get(i + 1) : ""));
            }
            telemetry.update();
        }
        if (pedro) follower.stop();
        if (plain != null) for (DcMotor m : plain) m.setPower(0);
        sh.stop();
    }

    private static double nowMs() { return System.nanoTime() / 1e6; }

    /** Speed up gradually (current spikes brown out the hub) but slow down / stop at once, so the robot doesn't drift on. */
    static double ramp(double cur, double target, double maxStep) {
        if (Math.signum(target) * Math.signum(cur) < 0) cur = 0;                 // reversing: stop first, then build up
        if (Math.abs(target) <= Math.abs(cur)) return target;
        return cur + clamp(target - cur, maxStep);
    }

    static final double STICK_DEADZONE = 0.08;
    /** Stick dead zone, rescaled so full stick is still full power. */
    static double dz(double v) { return Math.abs(v) < STICK_DEADZONE ? 0 : Math.signum(v) * (Math.abs(v) - STICK_DEADZONE) / (1 - STICK_DEADZONE); }
}
