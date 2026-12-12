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
 * CENTERED, facing AWAY from the drivers (driver BACK re-does that), and the first HIVE tag seen gives the position.
 * Without the Pinpoint it still drives (robot-centric) and shoots at the default RPM (operator D-pad trims).
 *
 * PS4 CONTROLLERS
 * DRIVER (gamepad 1)
 *   Left stick ........ drive (field-centric: up = away from you)      Right stick X ... turn
 *   R2 (hold) ......... SHOOT, automatic: drives to a safe spot if needed, aims, waits for speed, feeds one at a time
 *                       (touch the left stick to take over)
 *   L2 (press) ........ INTAKE on / off: collect balls, stopper stays CLOSED
 *   SQUARE (hold) ..... drive to the nearer FAVOURITE shooting spot (26 in out, 20 deg to the side of our up CELL)
 *   TRIANGLE (hold) ... AUTO-PARK in our LOADING ZONE (rumbles at 0:20 left)
 *   R2 does nothing when the Limelight is closer than 50 in to our tags (back up)
 *   CIRCLE ............ STOP shooter + intake + feeding     CROSS ... back to automatic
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
 *            itself: RPM, aim, R2 safe spots and the SQUARE spots all redo for it (driver rumbles twice).
 *   R1 (hold) ......... INTAKE REVERSE (stopper closed) to clear a jam
 *   D-pad left/right .. AIM TRIM 0.5 deg left/right (saved)   CROSS ... "that went in": save this spot + RPM, refit
 * ==========================================================================================================
 */
public abstract class MatchTeleOp extends LinearOpMode {
    protected abstract boolean isRedAlliance();

    static final double IN = 25.4;
    static final double EXIT_HEIGHT_IN = 15;         // robot photos: ball leaves ~15-16 in up (12 made the RPM 4-7% high)
    static final double FEED_OK_RPM = 40, FEED_MIN_RPM = 15, RISKY_RPM = 15;
    static final double SPEED_FILTER = 0.3;
    static final double RECOVER_RPM = 80;            // shooting and this far below -> full power
    static final double FEED_POWER = 1.0;            // full push so the LAST ball reaches the wheel
    static final double GATE_FIRST_MS = 600;         // stopper opening time before the first push
    static final double MAX_MOVE_IN_S = 4, MAX_SPIN_DEG_S = 30;   // must be (nearly) stopped to shoot
    static final double TRIM_STEP = 25;
    static final double RESOLVE_IN = 0.75, RESOLVE_DEG = 2;
    static final double TURRET_KS = 0.05;
    // Driving, odometry, motor directions and Pinpoint pods all come from Pedro's tuned config (pedro/Constants.java,
    // same values as the Quickstart's "measured on the current robot" Constants): one source for TeleOp and autos.
    static final double ARRIVE_IN = 3, STICK_TAKEOVER = 0.15, RETARGET_IN = 3;
    static final double MIN_TAG_DIST_IN = 50;        // measured on the robot: Limelight lens to our CELL's tags (straight line)
    static final double CAM_HEIGHT_GUESS_IN = 16;    // robot photos: lens ~16 in up (the localizer learns the exact value)
    // SQUARE: the two favourite shooting spots, one each side of our up CELL (angled, not too sharp).
    // Simulated: 48 in / 30 deg = +-40 RPM, +-4 deg aim window; Limelight ~60 in from the tags. Tune on the field.
    // 26 in / 20 deg: simulated 98% in with the measured 15 in exit height (30 in: 88%; 48 in puts the robot into the
    // wall). The camera can't see the tags this close, so the aim there comes from odometry, corrected on the way in.
    static final double FAV_DIST_IN = 26, FAV_SIDE_DEG = 20;
    static final double TAG_AIM_FRESH_MS = 150;
    static final double SPINUP_GIVEUP_MS = 1500;     // R2: open the stopper after this even if the wheel never got close
    static final double LL_STALE_RESTART_MS = 1500;  // Limelight sent nothing new this long: restart it (every 3 s at most)
    // Aim at where the camera SEES our up CELL: trusted fully this long after its tags were last seen, then fades back
    // to the field model; a view farther than MOUTH_MAX_OFF_IN from the model is ignored (wrong tags / wrong order).
    // (the camera's view of the CELL is trusted even far from where odometry puts it: that's exactly when the robot's
    // position or heading is wrong, and the view is still right RELATIVE to the robot; 120 in = only nonsense is dropped)
    static final double MOUTH_HOLD_MS = 1500, MOUTH_FADE_MS = 4000, MOUTH_MAX_OFF_IN = 120, MOUTH_FILTER = 0.5;
    // Angled shots: aim at the FAR-EDGE tag (more room), centred in the camera, or don't shoot.
    static final double ANGLED_DEG = 10, EDGE_CENTERED_DEG = 1.0;
    // 1.0 = centre the camera on the far-edge tag. Less (e.g. 0.6) moves the aim back toward the middle of the CELL
    // if balls clip the far edge. (The physics model prefers the middle; the team's tests prefer the far edge.)
    static final double EDGE_AIM_FRACTION = 1.0;       // aim off the camera's view of one tag if it's this recent
    static final double SIDE_BUFFER_IN = 6;
    static final double FEED_MAX_WAIT_MS = 800;       // R2: never wait longer than this between balls
    static final double FEED_STILL_IN_S = 8, FEED_AIM_DEG = 3;   // looser "still" / "aimed" checks for feeding
    static final double REPLAN_MS = 500, WAYPOINT_IN = 6, TURN_NEAR_IN = 15;
    static final double NO_FIX_SEARCH_MS = 2500;
    // Local search: aimed where our CELL should be but none of its tags seen for LOST_MS -> look around that spot.
    static final double LOST_MS = 700, LOCAL_DWELL_MS = 350;
    static final double[] LOCAL_SEARCH_DEG = {0, 12, -12, 24, -24, 36, -36};      // no tag correction this long (and not shooting): turret looks for tags
    static final double AUTO_DRIVE_MAX = 0.55, AUTO_DRIVE_KP = 0.03, AUTO_TURN_KP = 1.2, AUTO_TURN_MAX = 0.4;
    // ---- battery protection (brown-outs reset the hub) ----
    static final double SPIN_DOWN_RANGE_IN = 95;      // idle spin starts inside SPIN_UP_RANGE_IN, stops only past this
    static final double IDLE_RPM_FRACTION = 0.6;      // near the cell, not shooting: wheel idles at 60% (no restarts from 0)
    static final double SHOOTER_RAMP_PER_S = 2.0;     // shooter power can rise at most this much per second (0 -> 1 in 0.5 s)
    static final double RECOVER_POWER = 0.85;         // between balls (was 1.0)
    static final double DRIVE_RAMP_PER_S = 4.0;       // drive powers change at most this much per second (0 -> 1 in 0.25 s)
    static final double LOW_V = 10.0, CRIT_V = 9.0;   // battery: scale things down below these
    static final double ODO_JUMP_IN = 12;
    // Stall guard: pushing a wall at full power stalls all 4 drive motors = the biggest current draw = brown-out.
    static final double INTAKE_STALL_TPS = 60, INTAKE_STALL_MS = 400;   // intake pushing but barely turning = stalled
    static final double SPINUP_DRIVE_CAP = 0.7;                         // drive power cap while the shooter spins up
    static final double STALL_CMD = 0.5, STALL_SPEED_IN_S = 3, STALL_MS = 250, STALL_POWER = 0.3;             // odometry moved this far in ONE loop = the Pinpoint reset (brown-out)    // lens height until the localizer learns it (Quickstart: 0.3048 m)
    static final double REDRIVE_WAIT_MS = 1500;      // after arriving, give the shot solver this long before driving again
    static final double HIVE_KEEP_OUT_X = 34, HIVE_KEEP_OUT_Y = 29;   // HIVE frame base + half a robot
    static final double SPIN_UP_RANGE_IN = 75;                        // shooter spins up by itself this close
    static final double MATCH_S = 120, PARK_WARN_S = 20;
    static final double[] SCAN_DEG = {0, -40, -80, -40, 0, 40, 80, 40};   // turret sweep while the position is unknown
    static final double SCAN_DWELL_MS = 450, SCAN_POWER = 0.35;
    static final int MIN_FIXES_TO_DRIVE = 15;
    // POSITION LOCK (HOLD) REMOVED: it made the robot drive off at START (Pedro holding the spot with a wrong-way
    // Pinpoint pod chases the wrong direction). Sticks released = wheels stop. To bring it back, un-comment the
    // positionLock lines below, after the Pedro "Hold" test stays put on this robot.
    // static final boolean POSITION_LOCK = true;

    private final CellShot shot = new CellShot();
    private final FieldLocalizer loc = new FieldLocalizer();
    private final FlywheelControl wheel = new FlywheelControl();
    private final ExecutorService solver = Executors.newSingleThreadExecutor();
    private final ExecutorService spotSolver = Executors.newSingleThreadExecutor();   // safe spots: never delay the shot
    private volatile long solveSeq = 0;              // bumped when our up CELL changes: a solve for the old one is dropped
    // where the camera last saw our up CELL's mouth, in ODOMETRY coordinates (odometry carries it between frames)
    private double[] mouthOdom = null;
    private double mouthSeenMs = -1e9, mouthOffIn = 0;
    private int mouthSigma = 0, mouthTags = 0, savedTagOrder = 0;
    private volatile CellShot.Window win = null;
    private volatile boolean winReady = false, fitBusy = false;
    private volatile String fitNote = "";
    private Future<?> solveJob = null;
    private volatile List<double[]> goodSpots = new ArrayList<>();   // {field x, y} with a safe shot at our up cell
    private volatile int spotsSigma = 0;
    private volatile boolean spotsBusy = false;

    /** Good shooting spots for a HIVE state: close and straight in front, or farther out at the side. Solver thread. */
    private void findSpots(boolean red, int sigma) {
        List<double[]> out = new ArrayList<>();
        // close in front (simulated best: 97-99% in), and farther out at the side; the robot (corners included, facing
        // the cell) must not touch a wall, the HIVE or a FLOWER there
        double[][] cand = {{26, 0}, {26, 20}, {26, -20}, {24, 0}, {28, 10}, {28, -10}, {52, 32}, {52, -32}, {56, 46}, {56, -46}, {60, 52}, {60, -52}};
        for (double[] c : cand) {
            double[] p = spotFor(red, sigma, c[0], c[1]);
            if (!FieldPlanner.fits(p[0], p[1], p[2])) continue;
            CellShot.Window w = shot.solveRobust(c[0], c[1]);
            if (w != null && shot.halfWindowRpm(w) >= RISKY_RPM) out.add(p);
        }
        goodSpots = out;
        spotsSigma = sigma;
    }

    /** Straight-line distance (in) from the Limelight lens at field (x, y) to the middle of our up-CELL's tags. */
    double tagDist(boolean red, int sigma, double x, double y) {
        double tx = 0, ty = 0, tz = 0;
        int first = red ? (sigma < 0 ? 34 : 30) : (sigma > 0 ? 42 : 38);
        for (int id = first; id < first + 4; id++) { double[] p = BiobuzzField.tagPos(id, sigma, 1); tx += p[0] / 4; ty += p[1] / 4; tz += p[2] / 4; }
        double camH = Double.isNaN(loc.camHeightIn) ? CAM_HEIGHT_GUESS_IN : loc.camHeightIn;
        return Math.sqrt((tx - x) * (tx - x) + (ty - y) * (ty - y) + (tz - camH) * (tz - camH));
    }

    static boolean inKeepOut(double x, double y) { return Math.abs(x) < HIVE_KEEP_OUT_X && Math.abs(y) < HIVE_KEEP_OUT_Y; }

    /** A straight drive from a to b doesn't go through the HIVE. */
    static boolean clearPath(double ax, double ay, double bx, double by, double bh) {
        return FieldPlanner.fits(bx, by, bh);       // the planner routes around walls / HIVE / FLOWERS; the goal must fit
    }

    /** Robot centre + heading {x, y, h} that puts the shooter exit dIn from our up CELL's mouth, sideDeg to the side,
     *  facing the mouth (the exit is the turret pivot, TURRET_X_MM in front of the centre). */
    static double[] spotFor(boolean red, int sigma, double dIn, double sideDeg) {
        double sr = Math.toRadians(sideDeg), hx = BiobuzzField.hiveX(red);
        double ex = hx - sigma * dIn * Math.sin(sr), ey = sigma * (CellShot.MOUTH_U + dIn * Math.cos(sr));
        double h = Math.atan2(sigma * CellShot.MOUTH_U - ey, hx - ex), piv = TURRET_X_MM / IN + ShotModel.EXIT_FWD_OF_PIVOT_IN;
        return new double[]{ex - piv * Math.cos(h), ey - piv * Math.sin(h), h};
    }

    private double cameraPitchDeg = CAMERA_PITCH_DEG == 0 ? 45 : CAMERA_PITCH_DEG;   // team measurement: 45 deg up (Quickstart)
    private Follower follower;
    private double aimTrim = 0;                         // deg, + = left; operator D-pad left/right, saved in peak_shooter.txt
    // private PositionLockController positionLock = new PositionLockController();   // position lock removed
    private final boolean[] held = new boolean[16];

    private boolean pressed(boolean now, int i) { boolean p = now && !held[i]; held[i] = now; return p; }

    /** Calibration + shooter gains + camera tilt, all saved by the "Auto Shooter" test. */
    private int loadCalibration() {
        shot.exitHeightIn = EXIT_HEIGHT_IN;
        wheel.kS = 0;
        wheel.kV = kV * NOMINAL_VOLTS / 12;
        wheel.kP = FlywheelControl.SHOOT_KP;
        wheel.kI = FlywheelControl.SHOOT_KI;
        File file = AppUtil.getInstance().getSettingsFile("peak_shooter.txt");
        final List<double[]> makes = new ArrayList<>();
        if (file.exists()) {
            try {
                for (String line : ReadWriteFile.readFile(file).split("\n")) {
                    String[] p = line.trim().split(" ");
                    if (p[0].equals("make2")) makes.add(new double[]{Double.parseDouble(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3])});
                    if (p[0].equals("make") || p[0].equals("shot")) makes.add(new double[]{Double.parseDouble(p[1]), 0, Double.parseDouble(p[2])});
                    if (p[0].equals("angle")) cameraPitchDeg = Double.parseDouble(p[1]);
                    if (p[0].equals("aimtrim") && p.length >= 2) aimTrim = Double.parseDouble(p[1]);
                    if (p[0].equals("tagorder") && p.length >= 2) {      // which way the tags are numbered across a CELL
                        savedTagOrder = (int) Double.parseDouble(p[1]);
                        if (loc.wSign == 0) loc.setTagOrder(savedTagOrder);
                    }
                    if (p[0].equals("pid")) {
                        wheel.kS = Double.parseDouble(p[1]); wheel.kV = Double.parseDouble(p[2]);
                        wheel.kP = Double.parseDouble(p[3]); wheel.kI = Double.parseDouble(p[4]);
                        wheel.tuned = true;
                    }
                }
            } catch (Exception e) {
                fitNote = "couldn't read the saved calibration";
            }
        }
        // same grouping as the Auto Shooter: the middle of every RPM that went in, per spot
        final List<double[]> spots = new ArrayList<>();
        boolean[] used = new boolean[makes.size()];
        for (int i = 0; i < makes.size(); i++) {
            if (used[i]) continue;
            double sd = 0, ss = 0, lo = 1e9, hi = -1e9; int n = 0;
            for (int j = i; j < makes.size(); j++) {
                double[] m = makes.get(j);
                if (used[j] || Math.abs(m[0] - makes.get(i)[0]) > 3 || Math.abs(Math.abs(m[1]) - Math.abs(makes.get(i)[1])) > 10) continue;
                used[j] = true; sd += m[0]; ss += Math.abs(m[1]); lo = Math.min(lo, m[2]); hi = Math.max(hi, m[2]); n++;
            }
            spots.add(new double[]{sd / n, ss / n, (lo + hi) / 2});
        }
        if (!spots.isEmpty()) {
            fitBusy = true;
            solver.submit(() -> { fitNote = shot.fit(spots); fitBusy = false; });
        } else fitNote = "NOT CALIBRATED: run Auto Shooter and save shots (RPM is a guess)";
        return makes.size();
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        telemetry.setMsTransmissionInterval(100);
        final boolean red = isRedAlliance();
        loc.shareOrder = true;                                   // this one knows the turret angle: its tag order is good
        final double allianceFwd = red ? 0 : Math.PI;           // "away from the drivers" in field terms
        final double turretDir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;
        Gamepad driver = SWAP_CONTROLLERS ? gamepad2 : gamepad1;
        Gamepad operator = SWAP_CONTROLLERS ? gamepad1 : gamepad2;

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

        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (REVERSE_OUTTAKE) outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (REVERSE_INTAKE) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        Servo gate = hardwareMap.get(Servo.class, GATE_NAME);
        gate.setPosition(GATE_BLOCK_POS);

        DcMotor turret = hardwareMap.get(DcMotor.class, TURRET_NAME);
        if (REVERSE_TURRET) turret.setDirection(DcMotorSimple.Direction.REVERSE);
        // After our auto the encoder still counts from the auto's INIT (turret centred there): keep that zero.
        // Otherwise (practice) the turret must be CENTRED at INIT.
        final boolean afterAuto = PoseHandoff.available(red);
        if (!afterAuto) turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        Limelight3A limelight = null;
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.setPollRateHz(50);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        } catch (Exception e) { limelight = null; }

        int saved = loadCalibration();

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
        while (opModeInInit()) {
            double tnow = nowMs();
            if (fromAuto == null) {
                if (pressed(driver.dpad_right, 10)) startIdx = (startIdx + 1) % START_NAMES.length;
                if (pressed(driver.dpad_left, 11)) startIdx = (startIdx + START_NAMES.length - 1) % START_NAMES.length;
                telemetry.addData("START SPOT", START_NAMES[startIdx] + "   (driver D-pad left/right)");
            } else telemetry.addData("START SPOT", "from AUTO (exact)");
            if (pedro) {
                follower.update();
                loc.odom(tnow, follower.pose().x(), follower.pose().y(), follower.pose().heading(), 0);
            }
            readTags(limelight, red, turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG, 0, pedro, tnow);
            telemetry.addData("FIELD POSITION", loc.posKnown ? String.format("FOUND: x %.0f y %.0f in (%s)", loc.pose()[0], loc.pose()[1], loc.note)
                    : "not yet (the turret will search for tags after START)");
            telemetry.addLine(red ? "=== MATCH RED: aims at the RED HIVE's up cell (tags 30-37) ===" : "=== MATCH BLUE: aims at the BLUE HIVE's up cell (tags 38-45) ===");
            telemetry.addLine(afterAuto ? "After AUTO: position + turret zero carried over. START." : "Robot STILL on the chosen START SPOT, TURRET CENTERED. Then START.");
            if (pedro) telemetry.addData("Odometry (Pedro)", "x %.1f  y %.1f  h %.0f deg", follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            else telemetry.addLine("!!! PEDRO / PINPOINT FAILED: robot-centric driving only, default RPM. Check the pinpoint cable/config.");
            telemetry.addData("Limelight", limelight == null ? "NOT FOUND (odometry only)" : "found");
            telemetry.addData("Calibration", saved + " saved shots" + (fitNote.isEmpty() ? "" : " | " + fitNote));
            telemetry.update();
        }

        String startNote = fromAuto != null ? "from AUTO" : "found with tags";
        boolean startKnown = fromAuto != null;
        if (fromAuto == null && pedro && startIdx < STARTS.length) {
            double[] st = STARTS[startIdx];
            // the tags already found the robot during INIT and it ISN'T on the chosen start spot: believe the tags
            double[] tp = loc.fixes >= 10 ? loc.pose() : null;
            double sx = st[0] - BiobuzzField.PEDRO_CENTER, sy = st[1] - BiobuzzField.PEDRO_CENTER, sh = Math.toRadians(st[2]);
            boolean tagsSayElsewhere = tp != null && (Math.hypot(tp[0] - sx, tp[1] - sy) > 12
                    || Math.abs(BiobuzzField.wrap(tp[2] - sh)) > Math.toRadians(20));
            if (tagsSayElsewhere) startNote = "from the TAGS (robot isn't on the chosen start spot)";
            else {
                follower.setPose(new Pose(st[0], st[1], sh));                                  // odometry = real field spot
                follower.update();
                loc.odom(nowMs(), follower.pose().x(), follower.pose().y(), follower.pose().heading(), 0);
                loc.setFieldPose(sx, sy, sh);
                startNote = START_NAMES[startIdx];
            }
            startKnown = true;
        }
        mouthOdom = null;                // a camera view from INIT is in the odometry's old coordinates (setPose above)
        boolean wheelOn = false, autoAim = true, fieldCentric = true, wasReady = false;
        boolean stopped = false, parkWarned = false;
        String driveNote = "";
        boolean autoActive = false;
        double arrivedMs = -1e9, routeMs = -1e9, fvx = 0, fvy = 0, lastFixCount = 0, lastFixMs = 0;
        java.util.List<double[]> route = null;
        double[] routeGoal = null;
        double vFilt = 12.5, shooterCmd = 0, dFwd = 0, dLeft = 0, dTurn = 0, lastOx = Double.NaN, lastOy = 0;
        double[] lastGood = null;
        boolean near = false, spinningUp = false, intakeToggle = false;
        ElapsedTime stallTimer = new ElapsedTime();
        boolean stalled = false, intakeStalled = false, intakeEncoderWorks = false;
        ElapsedTime intakeStallTimer = new ElapsedTime(), voltTimer = new ElapsedTime(), dashTimer = new ElapsedTime();
        double vRaw = 12.5;
        String powerNote = "", calNote = "";
        double[] autoTarget = null;
        ElapsedTime matchTimer = new ElapsedTime();
        double trim = 0, targetRpm = 0, rpmFilt = 0, reqD = -1, reqSide = 999;
        int reqSigma = 0;
        double lastAimErr = 99, lastDist = 0, lastPush = 0;
        boolean lastOutOfRange = false;
        String tipNote = "";
        double lastTurretDeg = 0;
        int localIdx = 0, localRounds = 0;
        ElapsedTime localTimer = new ElapsedTime();
        int targetSide = 0, edgeTag = -1, lastSigmaForEdge = 0, edgePick = -1, edgeVotes = 0;
        double lastEdgeFrameMs = -1;
        boolean edgeCentered = false;
        boolean driverActive = false;
        int scanIdx = 0;
        ElapsedTime scanTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime(), gateOpenFor = new ElapsedTime(), steady = new ElapsedTime(), feedWait = new ElapsedTime();
        boolean gateArmed = false;
        int lastSigma = 0;
        boolean tipSolving = false, driverTookOver = false, refitPending = false;
        ElapsedTime shootHeldFor = new ElapsedTime();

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
            if (voltTimer.milliseconds() > 200) { vRaw = battery.getVoltage(); voltTimer.reset(); }   // fewer hub reads
            vFilt += 0.2 * (vRaw - vFilt);
            double powerScale = vFilt < CRIT_V ? 0.4 : vFilt < LOW_V ? 0.65 : 1.0;
            powerNote = vFilt < CRIT_V ? "BATTERY CRITICAL: power cut to 40%" : vFilt < LOW_V ? "battery low: power 65%" : "";
            // Pinpoint reset (brown-out): the pose jumps. Keep the last good field position instead of believing it.
            boolean odoReset = odoOk && !Double.isNaN(lastOx) && Math.hypot(op.x() - lastOx, op.y() - lastOy) > ODO_JUMP_IN;
            if (odoOk) { lastOx = op.x(); lastOy = op.y(); }
            if (odoOk) loc.odom(now, op.x(), op.y(), op.heading(), rate);
            if (odoReset && lastGood != null) {
                loc.setFieldPose(lastGood[0], lastGood[1], lastGood[2]);
                if (autoActive) { autoActive = false; follower.manual(DrivePowers.zero()); }
                mouthOdom = null;
                tipNote = "ODOMETRY RESET (brown-out?): kept last position, tags will fix it";
            }
            if (loc.posKnown) lastGood = loc.pose();
            double turretDeg = turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
            // turret encoder reset (hub brown-out): it reads exactly 0 after being well off centre -> its zero is lost
            if (turret.getCurrentPosition() == 0 && Math.abs(lastTurretDeg) > 10) {
                autoAim = false;
                tipNote = "TURRET ZERO LOST (brown-out?): centre the turret by hand (op SQUARE/CIRCLE), then op OPTIONS";
            }
            double turretRate = (turretDeg - lastTurretDeg) / dt;
            lastTurretDeg = turretDeg;
            readTags(limelight, red, turretDeg, turretRate, odoOk, now);
            if (loc.fixes != lastFixCount) { lastFixCount = loc.fixes; lastFixMs = now; }   // last time the tags corrected odometry
            if (loc.wSign != 0 && loc.wSign != savedTagOrder) { savedTagOrder = loc.wSign; saveLine("tagorder " + savedTagOrder, "tagorder"); }
            double[] fp = loc.pose();                       // field x, y (in), heading (rad)
            int sigma = loc.sigma(red);                     // our up CELL (tag heights: follows the HIVE when it tips)
            if (sigma != lastSigma) {
                // our up CELL changed (HIVE tipped, or TeleOp found it already tipped): the shot, the safe spots and the
                // camera's view were all for the other CELL. Drop them; everything below redoes itself for this one.
                if (lastSigma != 0) {
                    tipNote = "HIVE TIPPED: now aiming at our " + (sigma < 0 ? "AUDIENCE" : "FAR") + "-side cell";
                    driver.rumbleBlips(2);
                    tipSolving = true;                      // no feeding until the new cell's shot is solved
                }
                solveSeq++; win = null; winReady = false; reqD = -1; reqSigma = 0;
                goodSpots = new ArrayList<>();
                lastSigma = sigma;
            }
            if (winReady) tipSolving = false;
            if (sigma != lastSigmaForEdge || !(driver.right_trigger > 0.2)) edgeTag = -1;
            lastSigmaForEdge = sigma;
            // shooter exit = turret pivot
            double exX = fp[0] + (TURRET_X_MM * Math.cos(fp[2]) - TURRET_Y_MM * Math.sin(fp[2])) / IN;
            double exY = fp[1] + (TURRET_X_MM * Math.sin(fp[2]) + TURRET_Y_MM * Math.cos(fp[2])) / IN;
            // WHERE TO AIM: the middle of our up CELL's mouth where the camera last saw it (Limelight), moved with the
            // robot by the odometry (Pedro / Pinpoint) between frames; fades to the field model once out of view.
            double[] mModel = BiobuzzField.mouth(red, sigma);
            double camW = 0;
            if (mouthOdom != null && mouthSigma == sigma && loc.posKnown) {
                double age = now - mouthSeenMs;
                camW = age < MOUTH_HOLD_MS ? 1 : Math.max(0, (MOUTH_FADE_MS - age) / (MOUTH_FADE_MS - MOUTH_HOLD_MS));
            }
            double mX = mModel[0], mY = mModel[1];
            if (camW > 0) {
                double[] mc = loc.field(mouthOdom[0], mouthOdom[1], 0);
                mX += camW * (mc[0] - mX);
                mY += camW * (mc[1] - mY);
            }
            // the ball leaves EXIT_FWD_OF_PIVOT_IN in front of the pivot, along the aim: that's what the shot distance is from
            double toM = Math.hypot(mX - exX, mY - exY), ef = toM > 1 ? ShotModel.EXIT_FWD_OF_PIVOT_IN / toM : 0;
            double[] geo = loc.posKnown ? BiobuzzField.shotGeometry(sigma, mX, mY, exX + ef * (mX - exX), exY + ef * (mY - exY)) : null;
            // camera position (on the turret, CAMERA_FWD_OF_PIVOT_MM in front of the pivot)
            double camX = exX + (CAMERA_ON_TURRET ? CAMERA_FWD_OF_PIVOT_MM / IN * Math.cos(fp[2] + Math.toRadians(turretDeg)) : 0);
            double camY = exY + (CAMERA_ON_TURRET ? CAMERA_FWD_OF_PIVOT_MM / IN * Math.sin(fp[2] + Math.toRadians(turretDeg)) : 0);
            double tagDistNow = loc.posKnown ? tagDist(red, sigma, camX, camY) : 0;
            boolean tooClose = geo != null && tagDistNow < MIN_TAG_DIST_IN;

            // ================= BUTTONS =================
            if (pressed(driver.circle, 7)) stopped = true;                     // stop shooter + intake + feeding
            if (pressed(driver.cross, 8)) stopped = false;                    // back to automatic
            if (pressed(driver.share, 1) && odoOk) loc.setFieldHeading(allianceFwd);   // "facing away from me now"
            if (pressed(driver.left_trigger > 0.2, 12)) intakeToggle = !intakeToggle;   // L2: toggle intake (stopper CLOSED)
            if (stopped) intakeToggle = false;
            boolean intakeHeld = intakeToggle;
            boolean shootHeld = driver.right_trigger > 0.2 && !stopped;    // R2: stopper OPEN + intake feeds (shoot)
            boolean parkHeld = driver.triangle;
            boolean favHeld = driver.square;                               // SQUARE: go to the nearer favourite spot
            if (pressed(operator.options, 3)) autoAim = !autoAim;
            double step = 0;
            if (pressed(operator.dpad_up, 4)) step += TRIM_STEP;
            if (pressed(operator.dpad_down, 5)) step -= TRIM_STEP;
            trim += step;
            if (pressed(operator.triangle, 6) && trim != 0) { step = -trim; trim = 0; }
            // AIM TRIM: operator D-pad left/right = 0.5 deg left/right, saved for every match
            if (pressed(operator.dpad_left, 13)) { aimTrim += 0.5; saveLine("aimtrim " + aimTrim, "aimtrim"); calNote = String.format("aim trim %+.1f deg (saved)", aimTrim); }
            if (pressed(operator.dpad_right, 14)) { aimTrim -= 0.5; saveLine("aimtrim " + aimTrim, "aimtrim"); calNote = String.format("aim trim %+.1f deg (saved)", aimTrim); }

            // good spots for our up cell (recomputed when the HIVE tips or the calibration changes)
            if (!spotsBusy && !fitBusy && spotsSigma != sigma) {
                spotsBusy = true;
                final int sg = sigma;
                spotSolver.submit(() -> { findSpots(red, sg); spotsBusy = false; });
            }

            // ================= DRIVE: sticks, or auto-drive (shoot spot / park) =================
            double y = dz(-driver.left_stick_y), x = dz(driver.left_stick_x), rx = dz(driver.right_stick_x);
            boolean sticks = Math.hypot(x, y) > STICK_TAKEOVER || Math.abs(rx) > STICK_TAKEOVER;
            if (sticks || shootHeld || parkHeld || intakeHeld || favHeld) driverActive = true;   // nothing moves until the driver does
            // auto-drive only once the position has been confirmed by several tag frames (the first fix can be rough)
            // position confirmed: known start (auto handoff / start spot) or enough tag frames
            boolean confirmed = loc.posKnown && (startKnown || loc.fixes >= MIN_FIXES_TO_DRIVE);
            // the driver moved the sticks during an auto-drive: they're in charge until they let go of SQUARE / R2 /
            // TRIANGLE and press it again (before, it drove back to the spot as soon as the sticks were released)
            if (!(favHeld || parkHeld || shootHeld)) driverTookOver = false;
            else if (sticks) driverTookOver = true;
            boolean canAuto = confirmed && odoOk && !sticks && !driverTookOver;
            CellShot.Window wNow = winReady && geo != null ? win : null;
            boolean safeHere = wNow != null && shot.halfWindowRpm(wNow) >= RISKY_RPM;   // close in: odometry aims
            double[] auto = null;   // field target {x, y, heading or NaN}
            driveNote = "";
            if (favHeld && canAuto) {
                // the two spots for the CELL that's up now (they move to the other side of the HIVE after a TIP)
                double[] m = BiobuzzField.mouth(red, sigma), best = null;
                double bestD = 1e9;
                for (int sd = -1; sd <= 1; sd += 2) {
                    double[] p = spotFor(red, sigma, FAV_DIST_IN, sd * FAV_SIDE_DEG);
                    double d = Math.hypot(p[0] - fp[0], p[1] - fp[1]);
                    if (d < bestD && clearPath(fp[0], fp[1], p[0], p[1], p[2])) { bestD = d; best = p; }
                }
                if (best == null) driveNote = "FAVOURITE SPOT: drive around the HIVE first";
                else if (bestD > ARRIVE_IN) {
                    auto = new double[]{best[0], best[1], Math.atan2(m[1] - best[1], m[0] - best[0])};   // face the cell
                    driveNote = String.format("going to favourite spot (%.0f in)", bestD);
                } else if (Math.abs(BiobuzzField.wrap(Math.atan2(m[1] - fp[1], m[0] - fp[0]) - fp[2])) > Math.toRadians(4)) {
                    auto = new double[]{fp[0], fp[1], Math.atan2(m[1] - fp[1], m[0] - fp[0])};       // just turn to face it
                    driveNote = "turning to face the cell";
                } else driveNote = "AT FAVOURITE SPOT: hold R2";
            } else if (parkHeld && canAuto) {
                double zx = red ? -60 : 60, zy = red ? 35 : -35;            // our LOADING ZONE (robot centre partly inside)
                double ph = Math.round(fp[2] / (Math.PI / 2)) * (Math.PI / 2);   // square to the walls: corners clear
                if (clearPath(fp[0], fp[1], zx, zy, ph)) { auto = new double[]{zx, zy, ph}; driveNote = "AUTO-PARK"; }
                else driveNote = "AUTO-PARK: drive around the HIVE first";
            } else if (shootHeld && canAuto && safeHere && lastOutOfRange) {
                double[] m = BiobuzzField.mouth(red, sigma);                 // safe here, but behind the turret's reach: turn
                auto = new double[]{fp[0], fp[1], Math.atan2(m[1] - fp[1], m[0] - fp[0])};
                driveNote = "turning to face the cell";
            } else if (shootHeld && canAuto && !safeHere && winReady && now - arrivedMs > REDRIVE_WAIT_MS) {
                double[] best = null; double bestD = 1e9;
                for (double[] sp : spotsSigma == sigma ? goodSpots : new ArrayList<double[]>()) {   // spots for THIS cell
                    double d = Math.hypot(sp[0] - fp[0], sp[1] - fp[1]);
                    if (d < bestD && clearPath(fp[0], fp[1], sp[0], sp[1], sp[2])) { bestD = d; best = sp; }
                }
                if (best != null && bestD > ARRIVE_IN) {
                    double[] m = BiobuzzField.mouth(red, sigma);
                    auto = new double[]{best[0], best[1], Math.atan2(m[1] - best[1], m[0] - best[0])};   // face the cell
                    driveNote = String.format("AUTO-DRIVE to a safe spot (%.0f in)", bestD);
                } else if (best == null) driveNote = spotsBusy ? "finding spots..." : "no clear way to a safe spot: drive around the HIVE";
                else arrivedMs = now;                                         // arrived: stop driving, re-solve, shoot
            }
            String dbgDrive = "";
            if ((favHeld || parkHeld || shootHeld) && !canAuto && !sticks && driveNote.isEmpty() && (favHeld || parkHeld))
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
                double d0 = toGoal;
                double cmdA = Math.hypot(dFwd, dLeft) + Math.abs(dTurn);
                if (cmdA < STALL_CMD || driveSpeed > STALL_SPEED_IN_S || Math.abs(rate) > 20) { stallTimer.reset(); stalled = false; }
                else if (stallTimer.milliseconds() > STALL_MS) stalled = true;
                double kA = stalled ? STALL_POWER / Math.max(cmdA, STALL_POWER) : 1;
                if (spinningUp && cmdA * kA > SPINUP_DRIVE_CAP) kA *= SPINUP_DRIVE_CAP / (cmdA * kA);
                follower.manual(new DrivePowers(dFwd * kA, dLeft * kA, dTurn * kA));
                dbgDrive = String.format("AUTO %.0f in to go, %d legs | fwd %.2f left %.2f turn %.2f", d0, route.size(), dFwd, dLeft, dTurn);
                autoActive = true;
                autoTarget = auto;
            } else {
                if (autoActive) {                            // hand back to the driver
                    autoActive = false;
                    route = null; fvx = 0; fvy = 0;
                    // positionLock = new PositionLockController();   // position lock removed
                }
                // field-centric sticks: up = away from the drivers, whatever way the robot faces
                double h = odoOk ? fp[2] : allianceFwd, a = allianceFwd;
                double fx = y * Math.cos(a) + x * Math.sin(a), fy = y * Math.sin(a) - x * Math.cos(a);   // stick -> field
                double fwd = fx * Math.cos(h) + fy * Math.sin(h), left = -fx * Math.sin(h) + fy * Math.cos(h);
                if (!odoOk) { fwd = y; left = -x; }
                // Position lock removed:
                // if (pedro && POSITION_LOCK) positionLock.update(follower, new DrivePowers(fwd, left, -rx),
                //         Math.hypot(x, y), Math.abs(rx), System.nanoTime());   // sticks released -> holds its spot
                // smooth the sticks (big instant changes are the biggest current spikes) and scale on a low battery
                double tf = sticks ? fwd * powerScale : 0, tl = sticks ? left * powerScale : 0, tt = sticks ? -rx * powerScale : 0, mx = DRIVE_RAMP_PER_S * dt;
                dFwd = ramp(dFwd, tf, mx); dLeft = ramp(dLeft, tl, mx); dTurn = ramp(dTurn, tt, mx);   // speed up gently, stop at once
                double cmd = Math.hypot(dFwd, dLeft) + Math.abs(dTurn);
                if (cmd < STALL_CMD || driveSpeed > STALL_SPEED_IN_S || Math.abs(rate) > 20) { stallTimer.reset(); stalled = false; }
                else if (stallTimer.milliseconds() > STALL_MS) stalled = true;   // pushing hard, not moving: a wall
                double k = stalled ? STALL_POWER / Math.max(cmd, STALL_POWER) : 1;
                if (spinningUp && cmd * k > SPINUP_DRIVE_CAP) k *= SPINUP_DRIVE_CAP / (cmd * k);   // don't peak with the shooter
                dbgDrive = String.format("fwd %.2f left %.2f turn %.2f%s", dFwd * k, dLeft * k, dTurn * k, stalled ? " | STALLED: power cut" : "");
                if (pedro) follower.manual(new DrivePowers(dFwd * k, dLeft * k, dTurn * k));
                else {                                       // fallback: plain robot-centric mecanum
                    double sx = x * STRAFE_FIX, d = Math.max(Math.abs(y) + Math.abs(sx) + Math.abs(rx), 1.0);
                    plain[0].setPower((y + sx + rx) / d); plain[2].setPower((y - sx + rx) / d);
                    plain[1].setPower((y - sx - rx) / d); plain[3].setPower((y + sx - rx) / d);
                }
            }

            // shooting = RT (once at a safe spot, or where you are if the position isn't known) or LT
            boolean shooting = shootHeld && auto == null;
            // the shooter spins up by itself near our up cell, and always while shooting
            if (geo == null || geo[0] > SPIN_DOWN_RANGE_IN) near = false;
            else if (geo[0] < SPIN_UP_RANGE_IN) near = true;
            wheelOn = !stopped && (shootHeld || (driverActive && near));

            // end of match: rumble to go park
            if (!parkWarned && matchTimer.seconds() > MATCH_S - PARK_WARN_S) {
                parkWarned = true;
                driver.rumbleBlips(3);
            }

            // OPERATOR CROSS: "that went in" -> save this spot + RPM (same file as Auto Shooter) and refit the model
            if (pressed(operator.cross, 15)) {
                if (geo != null && targetRpm > 500) {
                    boolean ok = saveLine(String.format("make2 %.2f %.2f %.1f", geo[0], geo[1], CellShot.makeRpmToSave(targetRpm)), null);
                    calNote = ok ? String.format("saved: %.0f in, %.0f deg = %.0f RPM. Refitting...", geo[0], geo[1], targetRpm) : "COULD NOT SAVE";
                    if (ok && !fitBusy) {                       // refit, re-solve the shot and the spots
                        loadCalibration(); reqD = -1; spotsSigma = 0;
                        solveSeq++; win = null; winReady = false; refitPending = true;   // the trim goes once the new shot is in
                    }
                } else calNote = "not saved: position unknown or shooter off";
            }

            // ================= THE SHOT FOR THIS SPOT (solver thread) =================
            boolean jobFree = solveJob == null || solveJob.isDone();
            if (geo != null && jobFree && !fitBusy && (!shooting || !winReady || lastPush == 0)
                    && (Math.abs(geo[0] - reqD) > RESOLVE_IN || Math.abs(geo[1] - reqSide) > RESOLVE_DEG || sigma != reqSigma)) {
                reqD = geo[0]; reqSide = geo[1]; reqSigma = sigma;
                final double sd = reqD, ss = reqSide;
                final long seq = solveSeq;
                solveJob = solver.submit(() -> {
                    CellShot.Window r = shot.solveBest(sd, ss);      // the aim + RPM with the most room (simulated)
                    if (seq == solveSeq) { win = r; winReady = true; }
                });
            }
            if (refitPending && winReady && !fitBusy) { trim = 0; refitPending = false; }   // the refit now includes it
            CellShot.Window w = winReady && geo != null ? win : null;
            boolean noShot = geo == null || (winReady && win == null);
            boolean reachable = w != null && shot.rpm(w) <= ShotModel.MAX_RPM;
            if (!shooting || step != 0 || lastPush == 0) {   // never change the RPM while a ball is going through
                double base = reachable ? shot.rpm(w) : targetRpm > 0 ? targetRpm - trim : outtakeRpm;
                double want = Math.max(0, Math.min(ShotModel.MAX_RPM, base + trim));
                if (step != 0 || Math.abs(want - targetRpm) > 8) targetRpm = want;
            }

            // ================= TURRET (aims from the FIELD position, tags or not) =================
            double aimCheck = 0;
            double aimErr = 99, aimTol = w != null ? Math.max(0.5, Math.min(AIM_TOLERANCE_DEG, 0.6 * w.aimHalf())) : AIM_TOLERANCE_DEG;
            double tcmd = 0;
            String aim;
            int aimTag = -1;
            boolean angled = false;
            edgeCentered = false;
            double limit = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
            if (operator.square || operator.circle) {
                tcmd = (operator.square ? TURRET_POWER : 0) - (operator.circle ? TURRET_POWER : 0);
                aim = "MANUAL";
            } else if (!autoAim) aim = "auto-aim OFF (operator OPTIONS)";
            else if (!driverActive) aim = "waiting: nothing moves until you drive or hold R2";
            else if (!loc.posKnown) {
                // Don't know where we are yet: sweep the camera (on the turret) across the field until it sees a tag.
                // Stop at each angle so the picture's turret angle is exact.
                double sweep = SCAN_DEG[scanIdx];
                if (Math.abs(sweep - turretDeg) < 2 && scanTimer.milliseconds() > SCAN_DWELL_MS) { scanIdx = (scanIdx + 1) % SCAN_DEG.length; scanTimer.reset(); }
                else if (Math.abs(sweep - turretDeg) >= 2) scanTimer.reset();
                double e = SCAN_DEG[scanIdx] - turretDeg;
                if (Math.abs(e) > TURRET_DEADBAND_DEG / 2) tcmd = clamp(TURRET_KP * e + Math.signum(e) * TURRET_KS, SCAN_POWER);
                aim = "SEARCHING for HIVE tags (turret sweep)" + (odoOk ? "" : " -- no odometry!");
            }
            else {
                double realTarget = Math.toDegrees(BiobuzzField.wrap(Math.atan2(mY - exY, mX - exX) - fp[2]))
                        + (w != null ? w.aimMid() : 0) + aimTrim;      // operator D-pad left/right trims this (saved)
                double target = realTarget;
                aim = Math.abs(target) > limit ? "OUT OF RANGE: turn the robot"
                        : camW > 0.99 ? String.format("ON TARGET (camera %d tag%s + odometry)", mouthTags, mouthTags == 1 ? "" : "s")
                        : camW > 0 ? "ON TARGET (camera fading, odometry)" : "ON TARGET (odometry)";
                // LOST: no tag has corrected the position for LOST_MS (drift, a bump, the camera pointed away) and we're
                // not shooting -> look around where the CELL should be, then sweep wide, until the Limelight finds tags
                boolean lost = limelight != null && !shooting && now - anyTagMs > LOST_MS && matchTimer.seconds() > 1;
                if (!lost) { localIdx = 0; localRounds = 0; localTimer.reset(); }
                else {
                    boolean near2 = localRounds < 1 && Math.abs(realTarget) <= limit;   // once near the CELL, then wide
                    int n = near2 ? LOCAL_SEARCH_DEG.length : SCAN_DEG.length;
                    double want = near2 ? realTarget + LOCAL_SEARCH_DEG[localIdx % n] : SCAN_DEG[localIdx % n];
                    if (Math.abs(clamp(want, limit) - turretDeg) >= 2) localTimer.reset();
                    else if (localTimer.milliseconds() > LOCAL_DWELL_MS) {
                        localTimer.reset();
                        if (++localIdx >= n) { localIdx = 0; localRounds++; }
                    }
                    target = want;
                    aim = String.format("LOOKING FOR TAGS (none seen for %.1f s)", Math.min(99, (now - anyTagMs) / 1000));
                }
                aimErr = clamp(target, limit) - turretDeg;
                aimCheck = Math.toDegrees(BiobuzzField.wrap(Math.atan2(mY - exY, mX - exX) - Math.atan2(mModel[1] - exY, mModel[0] - exX)));
                if (Math.abs(aimErr) > TURRET_DEADBAND_DEG / 2) tcmd = TURRET_KP * aimErr + Math.signum(aimErr) * TURRET_KS;
                if (odoOk) tcmd -= TURRET_FF_GAIN * rate / TURRET_MAX_DEG_PER_SEC;
                tcmd = clamp(tcmd, TURRET_MAX_POWER);
                if (Math.abs(realTarget) > limit) aimErr = 99;
                lastOutOfRange = Math.abs(realTarget) > limit;
            }
            if (turretDeg >= limit && tcmd > 0) tcmd = 0;
            if (turretDeg <= -limit && tcmd < 0) tcmd = 0;
            turret.setPower(turretDir * tcmd);
            // position unknown (no Pinpoint / no tag yet): don't block the driver, they aim by eye at the default RPM
            boolean aimed = !autoAim || !loc.posKnown || Math.abs(aimErr) < aimTol;
            lastAimErr = Math.abs(aimErr);
            lastDist = geo != null ? geo[0] : 0;

            // ================= SHOOTER WHEEL =================
            double velocity = outtake.getVelocity();
            double rpm = velocity * 60 / (TICKS_PER_REV * GEAR_RATIO);
            rpmFilt = wheelOn ? rpmFilt + SPEED_FILTER * (rpm - rpmFilt) : rpm;
            double half = reachable ? shot.halfWindowRpm(w) : Double.NaN;
            double feedOk = Double.isNaN(half) ? FEED_OK_RPM : Math.max(FEED_MIN_RPM, Math.min(FEED_OK_RPM, 0.6 * half));
            double power = 0;
            double wheelRpm = shootHeld ? targetRpm : IDLE_RPM_FRACTION * targetRpm;   // idle at 60% until R2
            // smoothed battery voltage for the compensation: the raw value sags with every load spike, which made the
            // controller push harder and sag it more (simulated: +2-3% balls within 20 RPM, 14% less power jitter).
            // The speed itself is NOT smoothed: that lag made shots worse in the simulation.
            if (wheelOn) power = wheel.power(wheelRpm * GEAR_RATIO * TICKS_PER_REV / 60, velocity, dt, vFilt, shooting, 0);
            else wheel.reset();
            if (wheelOn && shooting && targetRpm - rpm > RECOVER_RPM) power = RECOVER_POWER;
            power = Math.min(power, shooting ? 1.0 : powerScale);                 // low battery: no full-power idling
            shooterCmd = power > shooterCmd ? Math.min(power, shooterCmd + SHOOTER_RAMP_PER_S * dt) : power;   // ramp up only
            power = shooterCmd;
            spinningUp = wheelOn && shooterCmd > 0.8 && rpm < 0.9 * wheelRpm;    // big draw: next loop caps the drive
            outtake.setPower(power);
            if (!wheelOn || Math.abs(targetRpm - rpm) > 40) steady.reset();
            boolean ready = steady.milliseconds() > 150 && aimed && (reachable || !loc.posKnown);
            if (ready && !wasReady) { driver.rumble(60); operator.rumble(60); }
            wasReady = ready;

            // ================= STOPPER + INTAKE =================
            boolean reverseHeld = operator.right_bumper;                  // operator R1: intake REVERSE (clear a jam)
            boolean still = !odoOk || (driveSpeed < FEED_STILL_IN_S && Math.abs(rate) < MAX_SPIN_DEG_S);
            boolean shotOk = (!loc.posKnown || !noShot || trim != 0) && !tipSolving;
            boolean nearSpeed = wheelOn && Math.abs(targetRpm - rpmFilt) < Math.max(feedOk, 60);
            // the stopper opens only once we're at a safe spot and the wheel is about at speed, then stays open
            if (!shooting) shootHeldFor.reset();
            if (!shooting || reverseHeld) gateArmed = false;
            else if (shotOk && (nearSpeed || shootHeldFor.milliseconds() > SPINUP_GIVEUP_MS)) gateArmed = true;
            gate.setPosition(gateArmed ? GATE_OPEN_POS : GATE_BLOCK_POS);
            if (!gateArmed) { gateOpenFor.reset(); feedWait.reset(); }
            double push;
            String feedNote = "";
            if (reverseHeld) { push = -INTAKE_POWER; feedNote = "INTAKE REVERSE (operator R1)"; }   // beats everything else
            else if (stopped) push = 0;
            else if (shooting) {
                // feed when the wheel is in the hit window (short pause between balls so it can't clog), but never
                // wait more than FEED_MAX_WAIT_MS: holding R2 at a safe spot always ends in shooting
                boolean inWindow = Math.abs(targetRpm - rpmFilt) < feedOk && still && (!autoAim || !loc.posKnown || Math.abs(aimErr) < FEED_AIM_DEG || aimed);
                boolean edgeOk = true;                                    // (far-edge tag requirement removed)
                boolean go = gateArmed && edgeOk && gateOpenFor.milliseconds() > GATE_FIRST_MS && (inWindow || feedWait.milliseconds() > FEED_MAX_WAIT_MS);
                push = go ? FEED_POWER : 0;
                if (go) feedWait.reset();
                feedNote = tipSolving && geo != null ? "HIVE tipped: solving the new cell's shot" : !shotOk ? "getting to a safe spot" : !gateArmed ? "spinning up" : !edgeOk ? "waiting: far-edge tag not centred"
                        : push > 0 ? "FEEDING" : "opening stopper / recovering";
            } else if (intakeHeld) push = INTAKE_POWER;                   // L2: collect, stopper stays closed
            else push = !driverActive ? 0 : INTAKE_IDLE_POWER;            // gentle hold so balls don't roll out
            if (!reverseHeld) push *= Math.max(powerScale, 0.6);               // low battery: gentler intake
            // INTAKE STALL: pushing hard but barely turning (balls jammed against the closed stopper, or full) ->
            // drop to the gentle hold instead of drawing stall current. Reset when it turns again or the push changes.
            double intakeTps = Math.abs(intake.getVelocity());
            if (intakeTps > 300) intakeEncoderWorks = true;                   // only trust "not turning" if the encoder works
            if (!intakeEncoderWorks || Math.abs(push) < 0.5 || intakeTps > INTAKE_STALL_TPS || (shooting && push > 0)) { intakeStallTimer.reset(); intakeStalled = false; }
            else if (intakeStallTimer.milliseconds() > INTAKE_STALL_MS) intakeStalled = true;
            if (intakeStalled) push = Math.signum(push) * INTAKE_IDLE_POWER;
            intake.setPower(push);
            lastPush = shooting ? push : 0;

            // ================= TELEMETRY =================
            TelemetryPacket live = new TelemetryPacket();
            live.put("field/x", fp[0]); live.put("field/y", fp[1]); live.put("field/headingDeg", Math.toDegrees(fp[2]));
            live.put("field/tags", tagsThisFrame); live.put("field/jumpIn", loc.lastJumpIn);
            live.put("shooter/rpm", rpm); live.put("shooter/targetRpm", targetRpm); live.put("shooter/feedWindow", feedOk);
            live.put("shot/distIn", geo != null ? geo[0] : 0); live.put("shot/sideDeg", geo != null ? geo[1] : 0);
            live.put("turret/deg", turretDeg); live.put("turret/aimErrDeg", aimErr);
            live.fieldOverlay().setStroke(red ? "red" : "blue").strokeCircle(fp[0], fp[1], 9)
                    .strokeLine(fp[0], fp[1], fp[0] + 12 * Math.cos(fp[2]), fp[1] + 12 * Math.sin(fp[2]));
            if (dashTimer.milliseconds() > 100) { FtcDashboard.getInstance().sendTelemetryPacket(live); dashTimer.reset(); }

            telemetry.addLine(red ? "MATCH RED" : "MATCH BLUE");
            telemetry.addData("BATTERY", "%.1f V%s%s%s", vFilt, powerNote.isEmpty() ? "" : " | " + powerNote,
                    intakeStalled ? " | intake stalled: holding gently" : "", spinningUp ? " | shooter spin-up: drive capped 70%" : "");
            telemetry.addData("DEBUG drive", "%s | pedro %s", dbgDrive, !pedro ? "OFF" : follower.isBusy() ? "FOLLOWING PATH" : follower.holding() ? "HOLDING" : follower.manual() ? "manual" : "idle");
            telemetry.addData("DEBUG turret", "power %.2f | angle %.1f deg | %s", tcmd, turretDeg, aim);
            telemetry.addData("DEBUG inputs", "driverActive %b | LS %.2f,%.2f RS %.2f | R2 %.2f L2 %.2f | TRIANGLE %b", driverActive,
                    driver.left_stick_x, driver.left_stick_y, driver.right_stick_x, driver.right_trigger, driver.left_trigger, driver.triangle);
            double left = Math.max(0, MATCH_S - matchTimer.seconds());
            telemetry.addData("TIME", String.format("%d:%02d left%s", (int) left / 60, (int) left % 60, left < PARK_WARN_S ? "  >>> PARK: hold TRIANGLE <<<" : ""));
            telemetry.addData("SHOOT", stopped ? "STOPPED (CROSS = automatic again)" : !driveNote.isEmpty() ? driveNote
                    : shooting ? feedNote : ready ? "READY: hold R2" : wheelOn ? "spinning up / aiming" : "shooter idle (spins up near our cell)");
            if (tooClose) telemetry.addData("CLOSE IN", String.format("Limelight %.0f in from the tags: can't see them, aiming by odometry", tagDistNow));
            telemetry.addData("SHOT", geo == null ? (loc.posKnown ? "behind / beside the cell: drive in front of it" : "position unknown: default " + (int) targetRpm + " RPM, aim by eye")
                    : w == null ? (winReady ? String.format("%.0f in, %.0f deg: NO SAFE SHOT, move (best: 24-34 in in front, or 54-66 in from the side)", geo[0], geo[1]) : "solving...")
                    : String.format("%.0f in, %.0f deg side | %.0f RPM +-%.0f | aim +-%.1f deg", geo[0], geo[1], shot.rpm(w), half, w.aimHalf()));
            telemetry.addData("RPM", String.format("%.0f / %.0f%s", rpm, targetRpm, trim != 0 ? String.format(" (trim %+.0f, op TRIANGLE = 0)", trim) : ""));
            telemetry.addData("TURRET", String.format("%.1f deg | %s%s | camera vs odometry %+.1f deg", turretDeg, aim,
                    aimed && autoAim && loc.posKnown ? " | LOCKED" : "", aimCheck));
            telemetry.addData("FIELD", (loc.posKnown ? String.format("x %.0f  y %.0f in  hdg %.0f deg | %s", fp[0], fp[1], Math.toDegrees(fp[2]), loc.note)
                    : odoOk ? "not found yet: point the camera at any HIVE" : "NO PINPOINT: robot-centric, default RPM") + " | start: " + startNote
                    + (tipNote.isEmpty() ? "" : " | " + tipNote));
            telemetry.addData("HIVES", String.format("our up cell: %s | camera view %s | other HIVE: %s | tag order %s | cam height %s",
                    sigma < 0 ? "AUDIENCE side" : "FAR side",
                    camW > 0 ? String.format("%.1f in off the model (%.0f%%)", mouthOffIn, 100 * camW) : "none (odometry)",
                    loc.sigma(!red) < 0 ? "audience up" : "far up",
                    loc.wSign == 0 ? "learning" : "known", Double.isNaN(loc.camHeightIn) ? "learning" : String.format("%.1f in", loc.camHeightIn)));
            if (limelight != null) telemetry.addData("LIMELIGHT", "%s | last fix %.1f s ago | restarts %d",
                    limelight.isConnected() ? "connected" : "NOT CONNECTED", (now - lastFixMs) / 1000, llRestarts);
            telemetry.addData("CALIBRATION", (fitBusy ? "fitting..." : fitNote) + (calNote.isEmpty() ? "" : " | " + calNote)
                    + (aimTrim != 0 ? String.format(" | aim trim %+.1f", aimTrim) : ""));
            telemetry.addData("DRIVE", (fieldCentric && odoOk ? "FIELD-CENTRIC" : "robot-centric") + String.format(" | intake %s | %d safe spots | loop %.0f ms",
                    stopped ? "OFF" : intakeHeld ? "COLLECTING (L2 to stop)" : "hold", goodSpots.size(), dt * 1000));
            telemetry.update();
        }
        if (pedro) follower.stop();
        if (plain != null) for (DcMotor m : plain) m.setPower(0);
        outtake.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
        gate.setPosition(GATE_BLOCK_POS);
        if (limelight != null) limelight.stop();
        solver.shutdownNow();
        spotSolver.shutdownNow();
    }

    private static double nowMs() { return System.nanoTime() / 1e6; }

    /** Adds a line to peak_shooter.txt (or replaces the line starting with replaceKey). Keeps everything else. */
    private static boolean saveLine(String line, String replaceKey) {
        try {
            File f = AppUtil.getInstance().getSettingsFile("peak_shooter.txt");
            StringBuilder out = new StringBuilder();
            if (f.exists()) for (String l : ReadWriteFile.readFile(f).split("\n")) {
                if (l.trim().isEmpty() || (replaceKey != null && l.trim().startsWith(replaceKey + " "))) continue;
                out.append(l.trim()).append('\n');
            }
            out.append(line).append('\n');
            ReadWriteFile.writeFileOrThrow(f, out.toString());
            return true;
        } catch (Exception e) { return false; }
    }

    /** Speed up gradually (current spikes brown out the hub) but slow down / stop at once, so the robot doesn't drift on. */
    static double ramp(double cur, double target, double maxStep) {
        if (Math.signum(target) * Math.signum(cur) < 0) cur = 0;                 // reversing: stop first, then build up
        if (Math.abs(target) <= Math.abs(cur)) return target;
        return cur + clamp(target - cur, maxStep);
    }

    static final double STICK_DEADZONE = 0.08;
    /** Stick dead zone, rescaled so full stick is still full power. */
    static double dz(double v) { return Math.abs(v) < STICK_DEADZONE ? 0 : Math.signum(v) * (Math.abs(v) - STICK_DEADZONE) / (1 - STICK_DEADZONE); }

    // ----- Limelight -> FieldLocalizer -----
    private double llLastTs = -1, llFrameMs = -1e9, ourTagsMs = -1e9, anyTagMs = -1e9, llRestartMs = -1e9;
    private int llRestarts = 0;
    private int ourTagFrames = 0, tagsThisFrame = 0;
    private final double[] tagBearing = new double[16], tagSeenMs = new double[16], tagTurretDeg = new double[16], tagRange = new double[16];
    { java.util.Arrays.fill(tagSeenMs, -1e9); }
    static final double TURRET_STILL_DEG_S = 45;     // position fixes: only while the turret turns slower than this
    static final double TURRET_SEE_DEG_S = 150;      // aiming at the CELL it sees: up to this

    /** Reads a new Limelight frame (if any) into the localizer. turretRate in deg/s. Returns true if a frame was read. */
    private boolean readTags(Limelight3A limelight, boolean red, double turretDeg, double turretRate, boolean odoOk, double now) {
        if (limelight == null) return false;
        // nothing new from the Limelight for a while (unplugged / stalled): start it again
        if ((!limelight.isRunning() || limelight.getTimeSinceLastUpdate() > LL_STALE_RESTART_MS) && now - llRestartMs > 2 * LL_STALE_RESTART_MS) {
            llRestartMs = now; llRestarts++;
            try { limelight.pipelineSwitch(LIMELIGHT_PIPELINE); limelight.start(); } catch (Exception ignored) { }
        }
        LLResult r = limelight.getLatestResult();
        // (frames up to 250 ms old are fine: the localizer matches each to where the robot was when it was taken)
        if (r == null || !r.isValid() || r.getTimestamp() == llLastTs || r.getStaleness() >= 250) return false;
        llLastTs = r.getTimestamp();
        double pitch = Math.toRadians(cameraPitchDeg);
        List<FieldLocalizer.Obs> obs = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (!BiobuzzField.isTag(f.getFiducialId())) continue;
            Pose3D cp = f.getTargetPoseCameraSpace();
            if (cp == null) continue;
            Position p = cp.getPosition().toUnit(DistanceUnit.MM);   // x right, y down, z forward
            if (p.z <= 0) continue;
            double fwd = p.z * Math.cos(pitch) + p.y * Math.sin(pitch), up = p.z * Math.sin(pitch) - p.y * Math.cos(pitch);
            obs.add(new FieldLocalizer.Obs(f.getFiducialId(), fwd / IN, -p.x / IN, up / IN));
        }
        tagsThisFrame = obs.size();
        llFrameMs = now;
        if (!obs.isEmpty()) anyTagMs = now;                                  // saw at least one HIVE tag
        for (FieldLocalizer.Obs o : obs) {
            tagBearing[o.id - 30] = Math.toDegrees(Math.atan2(o.left, o.fwd));   // + = left of the camera's centre
            tagRange[o.id - 30] = Math.hypot(o.fwd, o.left);
            tagSeenMs[o.id - 30] = now;
            tagTurretDeg[o.id - 30] = turretDeg;
        }
        int sg = loc.sigma(red), ourCl = BiobuzzField.clusterOf(red ? (sg < 0 ? 34 : 30) : (sg > 0 ? 42 : 38));
        for (FieldLocalizer.Obs o : obs) if (BiobuzzField.clusterOf(o.id) == ourCl) { ourTagsMs = now; ourTagFrames++; break; }
        // the position fix needs a nearly still turret (exact angle); seeing our CELL to aim at doesn't: the angle at the
        // picture is corrected for its speed, and the turret then stops on the tags and the fixes start
        if (odoOk && Math.abs(turretRate) < TURRET_SEE_DEG_S) {
            double capture = now - r.getStaleness() - r.getCaptureLatency() - r.getTargetingLatency();
            double turretAtCapture = Math.toRadians(turretDeg - turretRate * (now - capture) / 1000);   // where it pointed THEN
            double pivF = TURRET_X_MM / IN, pivL = TURRET_Y_MM / IN, camF = CAMERA_ON_TURRET ? CAMERA_FWD_OF_PIVOT_MM / IN : 0;
            double camYaw = Math.toRadians(CAMERA_YAW_OFFSET_DEG);
            if (Math.abs(turretRate) < TURRET_STILL_DEG_S) loc.frame(capture, obs, turretAtCapture, pivF, pivL, camF, camYaw);
            // our up CELL as the camera sees it (any of its tags: from a corner only the far one may show). Stored in
            // odometry coordinates, so the odometry carries it while the robot and turret move between frames.
            int sgNow = loc.sigma(red);
            int cl = BiobuzzField.clusterOf(red ? (sgNow < 0 ? 34 : 30) : (sgNow > 0 ? 42 : 38));
            double[] off = loc.clusterOffset(capture, obs, cl, turretAtCapture, pivF, pivL, camF, camYaw);
            if (off != null && Math.hypot(off[0], off[1]) < MOUTH_MAX_OFF_IN) {
                double[] m = BiobuzzField.mouth(red, sgNow), mo = loc.toOdom(m[0] + off[0], m[1] + off[1], 0);
                if (mouthOdom == null || mouthSigma != sgNow || now - mouthSeenMs > MOUTH_FADE_MS) mouthOdom = new double[]{mo[0], mo[1]};
                else { mouthOdom[0] += MOUTH_FILTER * (mo[0] - mouthOdom[0]); mouthOdom[1] += MOUTH_FILTER * (mo[1] - mouthOdom[1]); }
                mouthSigma = sgNow; mouthSeenMs = now; mouthTags = (int) off[2]; mouthOffIn = Math.hypot(off[0], off[1]);
            }
        }
        return true;
    }
}
