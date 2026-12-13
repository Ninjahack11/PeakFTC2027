package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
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

/**
 * THE shooting code, shared by Match TeleOp and every auto, so a shot in AUTO is made exactly like a shot in TeleOp:
 *   - WHERE: Pinpoint odometry corrected by every HIVE tag the Limelight sees (FieldLocalizer), HIVE tips from tag heights
 *   - AIM:   turret on our up CELL's mouth where the camera last saw it, carried by odometry between frames
 *   - RPM:   CellShot.solveBest (simulated "most room" shot) for this spot, fitted to the saved makes (peak_shooter.txt)
 *   - WHEEL: FlywheelControl (saved "pid" gains), battery-compensated, ramped
 *   - FEED:  stopper opens at speed only from MIN_SHOT_IN or farther, balls pushed only in the hit window
 *
 * Every loop: sense(...) with the odometry, then (drive), then act(cmd). Hardware is created by init().
 * Before INIT the turret must be CENTRED (or keepTurretZero after our auto, which centred it at its INIT).
 */
class TrackingShooter {
    static final double IN = 25.4;
    static final double EXIT_HEIGHT_IN = 15;         // robot photos: ball leaves ~15-16 in up (12 made the RPM 4-7% high)
    static final double FEED_OK_RPM = 40, FEED_MIN_RPM = 15, RISKY_RPM = 15;
    static final double SPEED_FILTER = 0.3;
    static final double RECOVER_RPM = 80;            // shooting and this far below -> full power
    static final double FEED_POWER = 1.0;            // full push so the LAST ball reaches the wheel
    static final double GATE_FIRST_MS = 1000;        // stopper opens, then 1 s with the intake OFF before the first push (team, Dec 12)
    static final double GATE_TRAVEL_MS = 1000;       // stopper opens, then 1 s with the intake OFF so it is fully out of the way (team, Dec 12)
    static final double MAX_SPIN_DEG_S = 30;
    static final double RESOLVE_IN = 0.75, RESOLVE_DEG = 2;
    static final double TURRET_KS = 0.05;
    static final double MIN_TAG_DIST_IN = 50;        // measured on the robot: Limelight lens to our CELL's tags (straight line)
    static final double CAM_HEIGHT_GUESS_IN = 16;    // robot photos: lens ~16 in up (the localizer learns the exact value)
    // Shooting distance (team field test, Dec 12): 40 in goes in, closer missed. R2 / the autos shoot from
    // FAV_DIST_IN or farther; SHOOT_DIST_SLOP_IN lets a spot that stops a little short still count.
    static final double FAV_DIST_IN = 40, SHOOT_DIST_SLOP_IN = 3, MIN_SHOT_IN = FAV_DIST_IN - SHOOT_DIST_SLOP_IN;
    /** NaN = DISTANCE-BASED RPM (TeleOp R2 + all autos): the simulated shot for this exact spot (CellShot, with saved
     *  makes), else the fitted formula (CellShot.rpmFormula, RPM_OFFSET -125). Operator D-pad still trims +-50.
     *  Set a number (e.g. 1760, the team's tested fixed RPM) to shoot every shot at that RPM again. */
    static final double FIXED_RPM = Double.NaN;
    // HEAD-ON BOOST: straight in, the RPM was too low on the field (Dec 13). Added in full at 0 deg, fading to 0 at
    // HEAD_ON_FADE_DEG to the side. Tune with the operator D-pad / RPM Test.
    static final double HEAD_ON_BOOST_RPM = 0, HEAD_ON_FADE_DEG = 20;   // (boost replaced by STRAIGHT_RPM)
    /** STRAIGHT SHOTS: head-on the RPM is this (team, Dec 13: the boost was way too high). Blends back to the distance
     *  formula by HEAD_ON_FADE_DEG to the side. */
    static final double STRAIGHT_RPM = 1825;
    /**
     * RPM (Dec 13, 2nd pass). The CellShot ball flight, calibrated to the 34 tracker balls by Bayes over everything we
     * don't know exactly: launch angle 53-67 deg, ball exit height 14-19 in, drag (Cd 0.35-0.55), backspin 0-0.35 and
     * RPM per m/s of ball speed. The 62 in volley (old far-edge aim, -54 deg) counts half: it may have been a sideways
     * miss. For every spot: the RPM that lands the most balls over all those models (posterior-weighted), then fitted:
     *     RPM(d, side) = 1090 + 9.11 d + 5117 / (d - 25) - 7.8 (side / 30)^2      d = in from the ball exit to the mouth
     * (3 RPM rms from the table, never outside its 90% band.) 36 in 1883 | 40 in 1796 | 45 in 1756 (30 deg: 1748, the
     * side spot) | lowest at 48.7 in (a distance error there changes nothing) | 55 in 1762 | 62 in 1793 | 70 in 1842.
     * Same as the 1st fit at 36-45 in; past 46 in it RISES like the physics says (the 1st fit kept falling to 1602).
     * Most room: 40-52 in, 92-94% in even counting the model uncertainty (98-99% for each model on its own).
     */
    static final boolean TEST_MODEL = true;   // true = this formula; false = the older physics formula path
    /** Bumped when the aim / RPM model changes so much that a saved aim trim / RPM scale must be reset (loadCalibration). */
    static final int SHOT_MODEL_VERSION = 2;
    static final double FIT_A = 1090, FIT_B = 9.11, FIT_C = 5117, FIT_D0 = 25, FIT_SIDE = 7.8, FIT_MIN_IN = 32, NO_DISTANCE_RPM = 1790;
    static double testModelRpm(double dIn, double sideDeg) {
        if (Double.isNaN(dIn)) return NO_DISTANCE_RPM;
        double d = Math.max(FIT_MIN_IN, dIn), q = Double.isNaN(sideDeg) ? 0 : Math.min(Math.abs(sideDeg), 60) / 30;
        return FIT_A + FIT_B * d + FIT_C / (d - FIT_D0) - FIT_SIDE * q * q;
    }
    /**
     * SHOOT ON THE MOVE (Dec 13, 3D ball-flight sim at the side spot, 1.5 in position + 1 in/s velocity noise): the ball
     * keeps the robot's speed, so the aim and the RPM are for the VIRTUAL mouth = mouth - shooter velocity x flight time.
     * Moving 15 in/s: sideways 35% -> 98% in, toward the HIVE 71% -> 89%, away 99% either way; standing still: no change
     * (2 in/s dead band). Velocity = odometry, field frame, smoothed. Feeding pauses above SOTM_MAX_IN_S / FEED_MAX_TURN.
     */
    static final boolean SOTM = true;
    static final double SOTM_DEADBAND_IN_S = 2, SOTM_MAX_IN_S = 15, VEL_FILTER = 0.35, FEED_MAX_TURN_DEG_S = 60;
    /** Ball flight time (s) to the mouth, from the calibrated physics (0.27 s at 34 in ... 0.61 s at 70 in, +-0.02). */
    static double flightTimeS(double dIn) { return Math.max(0.2, 0.0092 * dIn - 0.02); }
    /** A ball leaving = the wheel this far below target (ticks/s; 35 = 75 RPM). Was MainTeleOp's 60 (129 RPM): the RPM
     *  Test showed 2nd balls dipping only ~85-130 RPM, so some balls weren't counted (auto pushes ran on, volleys ran long).
     *  Alone, 35 also counted things that weren't balls (the target jumping while driving, the reading bouncing one step
     *  at the end of a dip): the fall + gap checks below remove those. */
    static final double SHOT_DIP_TPS_TS = 35;
    /** ...and the wheel itself fell this much in the last ~100 ms (more than one 20 tps hub reading step), and not within
     *  SHOT_REFRACTORY_MS of the last ball. Digital twin, 432 balls: 35/23/200 counted every ball, nothing extra. */
    static final double SHOT_FALL_TPS = 23, SHOT_REFRACTORY_MS = 200;
    /** Closer than this (in) the sim lands < 85% of balls from any angle: TeleOp says so (R2 still shoots, team rule). */
    static final double TOO_CLOSE_IN = 37;
    /** LEFT SIDE: the turret aims too sharp from the left of a HIVE -> add this fraction of the turret angle to the LEFT.
     *  "Left" = left of the HIVE as you face it, more than LEFT_SIDE_MIN_DEG off centre. LEFT_SIDE_SIGN -1 flips sides. */
    static final double LEFT_AIM_FRACTION = 0.0,   // Dec 13 aim sim: OFF (was 0.10)
            LEFT_SIDE_MIN_DEG = 10, LEFT_SIDE_SIGN = 1;
    /** NO BALL leaves unless the wheel is within this of the target (smoothed speed): stopper opens and the intake
     *  feeds only inside +-SHOOT_RPM_TOL; feeding pauses whenever the wheel drops out of it. (Team, Dec 13.) */
    static final double SHOOT_RPM_TOL = 25;
    /**
     * TURRET AIM (Dec 13 simulation, CellShot ball flight calibrated to the 34 tracker balls: launch 60 deg, 312.5 RPM
     * per m/s; 300-400 balls per spot with aim +-1 deg, RPM +-25, distance +-1.5 in, side +-2 deg, launch +-0.5 deg):
     * aim at the CENTRE of our up CELL's mouth, from the field position (odometry, corrected by every tag the Limelight
     * sees). Over 77 spots (40-64 in, side -50..+50 deg) the centre lands 94.3% of balls; the best possible aim at each
     * spot lands 94.9% (it is 0.3-1.8 deg toward the NEAR side). The old far-tag aim (edge shift) landed only 51-86% from
     * the side (e.g. 43 in +34 deg: 65% vs 97%), the rim-outs seen in the test; the old LEFT +10% of the turret angle
     * depended on which way the robot faced. Both are OFF. The solver's own aim offset is off too (it was solved at the
     * simulator's speed, not the real one). Operator D-pad left/right still trims (saved).
     */
    static final boolean USE_SIM_AIM_OFFSET = false;
    /**
     * NEAR-SIDE AIM (Dec 13, 2nd pass: ensemble of 60 physics models drawn from the calibration, turret noise 1.5 deg).
     * From the side, an aim error toward the CELL's FAR side costs far more than one toward its NEAR side (45 in, 30 deg:
     * 3 deg far = 85% in, 3 deg near = 98%), so the aim leans a little toward the near side:
     *     AIM_NEAR_DEG x sin(180 deg x side / 60 deg)     0 head-on, 2 deg at 30 deg, 1 deg at 10 / 50 deg
     * faded in from 38 to 44 in (closer, it doesn't help). Inside the best band at every tested spot; side spot 95% -> 98%.
     */
    static final double AIM_NEAR_DEG = 2.0;
    /** Near-side lean in deg (+ = left, like the turret), for a shot at dIn / sideDeg (CellShot side sign). */
    static double nearAimDeg(double dIn, double sideDeg) {
        if (Double.isNaN(dIn) || Double.isNaN(sideDeg)) return 0;
        double fade = Math.max(0, Math.min(1, (dIn - 38) / 6));
        return -Math.signum(sideDeg) * AIM_NEAR_DEG * Math.sin(Math.PI * Math.min(Math.abs(sideDeg), 60) / 60) * fade;
    }
    // FAR-EDGE AIM: from the side, aim at the CELL's far outer tag (e.g. 44/45 from the top-right corner, not 43): the
    // most room. Field geometry (not camera steering): the aim point moves EDGE_SHIFT_IN along the CELL toward its far
    // edge, fading in from EDGE_START_DEG to EDGE_FULL_DEG to the side. EDGE_AIM_FRACTION 1 = on the outer tag.
    // Aim at the MIDDLE of the far pair of tags (2.75 and 6.5 in from the CELL centre -> 4.625 in), not the corner tag.
    static final double EDGE_SHIFT_IN = (2.75 + 6.5) / 2, EDGE_START_DEG = 10, EDGE_FULL_DEG = 20, EDGE_AIM_FRACTION = 0.0;   // Dec 13 aim sim: OFF (was 1.0)
    // STEEP-ANGLE BOOST: from the side the RPM needs ~50 more (team, Dec 13). Fades in from 20 to 30 deg, full beyond.
    static final double SIDE_BOOST_RPM = 50, SIDE_BOOST_START_DEG = 20, SIDE_BOOST_FULL_DEG = 30;
    static final double SPINUP_GIVEUP_MS = 1500;     // spin-up allowance in the autos' volley time limit (the stopper no longer opens without speed)
    static final double LL_STALE_RESTART_MS = 1500;  // Limelight sent nothing new this long: restart it (every 3 s at most)
    // Aim at where the camera SEES our up CELL: trusted fully this long after its tags were last seen, then fades back
    // to the field model; a view farther than MOUTH_MAX_OFF_IN from the model is ignored (wrong tags / wrong order).
    static final double MOUTH_HOLD_MS = 1500, MOUTH_FADE_MS = 4000, MOUTH_MAX_OFF_IN = 120, MOUTH_FILTER = 0.7;
    static final double FEED_MAX_WAIT_MS = 800;       // never wait longer than this between balls
    static final double FEED_STILL_IN_S = 8, FEED_AIM_DEG = 2;   // feeding: turret within 2 deg of its aim (sim: with the near lean, +-2 deg keeps 96%+)
    // Local search: aimed where our CELL should be but no tag seen for LOST_MS -> look around that spot.
    static final double LOST_MS = 700, LOCAL_DWELL_MS = 350;
    static final double[] LOCAL_SEARCH_DEG = {0, 12, -12, 24, -24, 36, -36};
    static final double[] SCAN_DEG = {0, -40, -80, -40, 0, 40, 80, 40};   // turret sweep while the position is unknown
    static final double SCAN_DWELL_MS = 450, SCAN_POWER = 0.35;
    static final double SPIN_UP_RANGE_IN = 75, SPIN_DOWN_RANGE_IN = 95;   // "near": spin up inside 75, stop past 95
    static final double IDLE_RPM_FRACTION = 1.00;      // Dec 13 RPM Test (all in): wheel held AT the shot RPM, no spin-up on R2. Was 0.90.
    //      // near the cell, not shooting: idle at 90% (sim Dec 13: 100% of balls within +-25 at 1650-2000 RPM, fastest volleys, smaller spin-up spikes)
    static final double SHOOTER_RAMP_PER_S = 2.0;     // shooter power can rise at most this much per second (0 -> 1 in 0.5 s)
    static final double RECOVER_POWER = 0.85;         // between balls
    static final double LOW_V = 10.0, CRIT_V = 9.0;   // battery: scale things down below these
    static final double ODO_JUMP_IN = 12;             // odometry moved this far in ONE loop = the Pinpoint reset (brown-out)
    static final double INTAKE_STALL_TPS = 60, INTAKE_STALL_MS = 400;   // intake pushing but barely turning = stalled
    static final double VIS_FRESH_MS = 150;
    static final double NEAREST_SHOT_IN = 6;          // no shot at this exact distance: use one up to this much nearer / farther
    static final double IN_RANGE_MIN_IN = 20, IN_RANGE_MAX_IN = 80;   // stopper safety net: "in range" without a solved shot
    static final double TURRET_STILL_DEG_S = 45;     // position fixes: only while the turret turns slower than this
    static final double TURRET_SEE_DEG_S = 150;      // aiming at the CELL it sees: up to this

    enum Intake { OFF, HOLD, COLLECT, REVERSE }
    /** Autos, moving after the last volley with the robot empty: intake spins outward so no NECTAR gets pulled in. */
    static final double AUTO_REVERSE_POWER = 0.6;

    /** What the OpMode wants this loop. */
    static class Cmd {
        boolean wheelOn;            // wheel spinning (idle 60% unless shootHeld)
        boolean shootHeld;          // full target RPM (R2 held / auto about to shoot)
        boolean shooting;           // stopped at the spot: stopper may open, balls are fed
        boolean stopped;            // everything off (TeleOp CIRCLE)
        boolean reverse;            // intake reverse (jam)
        Intake intake = Intake.HOLD;
        boolean aimActive = true;   // false: turret stays put (TeleOp before the driver moves)
        double manualTurret = Double.NaN;   // turret power by hand (TeleOp operator); NaN = automatic
        double holdTurretDeg = Double.NaN;  // hold this turret angle (auto: centre before TeleOp); NaN = aim
        boolean searchAllowed = true;       // may look around for tags when lost
        double rpmOverride = Double.NaN;    // RPM by hand (RPM Test); NaN = the solver's RPM
        int gateOverride = 0;               // stopper by hand: +1 OPEN, -1 CLOSED, 0 automatic
        boolean fullFeed = true;            // stopper open = intake full power; false = one ball at a time (auto: stop after N)
    }

    // ---- shot model + localization ----
    final CellShot shot = new CellShot();
    final FieldLocalizer loc = new FieldLocalizer();
    final FlywheelControl wheel = new FlywheelControl();
    private final ExecutorService solver = Executors.newSingleThreadExecutor();
    private volatile long solveSeq = 0;              // bumped when our up CELL changes: a solve for the old one is dropped
    volatile CellShot.Window win = null;
    volatile boolean winReady = false, fitBusy = false;
    volatile String fitNote = "";
    private Future<?> solveJob = null;
    double cameraPitchDeg = CAMERA_PITCH_DEG == 0 ? 45 : CAMERA_PITCH_DEG;   // team measurement: 45 deg up
    double aimTrim = 0;                              // deg, + = left; saved in peak_shooter.txt
    int savedTagOrder = 0, savedMakes = 0;

    // ---- hardware ----
    boolean red;
    DcMotorEx outtake, intake;
    Servo gate;
    DcMotor turret;
    Limelight3A limelight;
    VoltageSensor battery;
    GoBildaPinpointDriver pinpoint;
    double turretDir;

    // ---- sensed this loop (sense) ----
    double[] fp = {0, 0, 0};                         // field x, y (in), heading (rad)
    int sigma = 0;                                   // our up CELL: -1 audience side, +1 far side
    boolean tippedNow = false;                       // our up CELL changed this loop (HIVE tipped)
    boolean odoResetNow = false;                     // the Pinpoint jumped this loop (brown-out)
    boolean podFault = false;
    GoBildaPinpointDriver.DeviceStatus ppStatus = null;
    double vFilt = 12.5, powerScale = 1.0;
    String powerNote = "";
    double turretDeg = 0, turretRate = 0;
    double exX, exY, mX, mY, camW;
    double[] mModel = {0, 0, 0};
    double[] geo = null;                             // {distance in, side deg} from the exit to our up CELL, null = no shot
    double tagDistNow = 0;
    boolean tooClose = false, near = false;
    String tipNote = "";
    boolean tipSolving = false;
    private boolean odoOk = false;
    private double rate = 0, driveSpeed = 0, odoHeading = 0;
    private double lastOx = Double.NaN, lastOy = 0, lastTurretDeg = 0;
    private double[] lastGood = null;
    private int lastSigma = 0;
    private final ElapsedTime voltTimer = new ElapsedTime();
    private double vRaw = 12.5;

    // ---- results of act ----
    double trim = 0, targetRpm = 0, rpm = 0, rpmFilt = 0, feedOk = FEED_OK_RPM, half = Double.NaN;
    CellShot.Window w = null;
    boolean reachable = false, noShot = true;
    double aimErr = 99, aimTol = AIM_TOLERANCE_DEG, tcmd = 0, aimCheck = 0;
    String aim = "";
    boolean aimed = false, lastOutOfRange = false, ready = false, spinningUp = false;
    boolean gateArmed = false, shotOk = false, intakeStalled = false;
    double push = 0, lastPush = 0, shooterCmd = 0;
    String feedNote = "";
    boolean waitingForSpeed = false;                 // R2 held but the wheel isn't at the target RPM: stopper kept shut
    int shots = 0;                                   // balls seen leaving (wheel dips while the stopper is open)
    /** One row per ball seen leaving: {time ms, dist in, side deg, target RPM, wheel RPM just before it, lowest RPM in its
     *  dip, battery V, turret aim error deg, shooter speed in/s}. Also appended to shot_log.csv on the hub. */
    final List<double[]> shotRecords = new ArrayList<>();
    /** How many balls have ever been logged (shotRecords keeps the last 300). */
    int shotsLogged = 0;
    /** The ball logged as number absIdx (0 = first ever), or null if it's no longer kept. */
    double[] shotRecord(int absIdx) {
        int i = absIdx - (shotsLogged - shotRecords.size());
        return i >= 0 && i < shotRecords.size() ? shotRecords.get(i) : null;
    }
    private final double[] rpmHist = new double[4];
    private int rpmHistN = 0;
    private double[] dipRec = null;
    // shooter (turret pivot) velocity in the FIELD frame (in/s, smoothed), and the SOTM aim point + its distance/side
    double velX = 0, velY = 0, shooterSpeed = 0;
    double sotmX = 0, sotmY = 0;
    double[] sotmGeo = null;
    private double velOx = Double.NaN, velOy = 0;
    /** Shooting, at speed, stopper open, but the ball is held: turret not on the cell or the robot moving too fast. */
    boolean waitingForAim = false;
    double lastShotMs = -1e9;
    private boolean pushing = false;                 // one-at-a-time feeding: a push in progress
    private int shotsAtPush = 0;
    private final ElapsedTime pushTimer = new ElapsedTime();
    static final double PUSH_MAX_MS = 400;           // one push never runs longer than this (a ball that didn't go)
    private boolean inDip = false, refitPending = false, intakeEncoderWorks = false;
    private double step = 0;
    private int scanIdx = 0, localIdx = 0, localRounds = 0;
    private double lostSince = 0;
    private final ElapsedTime scanTimer = new ElapsedTime(), localTimer = new ElapsedTime(), steady = new ElapsedTime(),
            gateOpenFor = new ElapsedTime(), feedWait = new ElapsedTime(), shootHeldFor = new ElapsedTime(),
            intakeStallTimer = new ElapsedTime(), started = new ElapsedTime();

    // ---- camera's view of our up CELL ----
    private double[] mouthOdom = null;               // where the camera last saw the mouth, in ODOMETRY coordinates
    private double mouthSeenMs = -1e9;
    double mouthOffIn = 0;
    int mouthSigma = 0, mouthTags = 0;
    /** How far toward the far edge the aim is (0..1), and where our CELL's tags sit in the camera (deg, + = left). */
    double edgeFrac = 0, camTagsDeg = Double.NaN, camTagsMs = -1e9;
    boolean leftSide = false;
    // POD FAULT FALLBACK: the turret aims from each camera frame + the gyro's turn since (no position needed)
    private double visTargetDeg = 0, visHeadOdo = 0, visMs = -1e9;
    private double[] visGeo = null;
    private int visSigma = 0;

    // ---- Limelight bookkeeping ----
    private double llLastTs = -1, llRestartMs = -1e9;
    double anyTagMs = -1e9, ourTagsMs = -1e9;
    int llRestarts = 0, ourTagFrames = 0, tagsThisFrame = 0;

    /**
     * Creates the shooter, intake, stopper, turret, Limelight, battery and Pinpoint-status hardware.
     * keepTurretZero: true right after our auto (its encoder zero = turret centred at the auto's INIT).
     */
    void init(HardwareMap hw, boolean red, boolean keepTurretZero) {
        this.red = red;
        loc.tagHeading = false;                                  // heading = Pinpoint only (tag heading flips broke field-centric)
        loc.shareOrder = true;                                   // this one knows the turret angle: its tag order is good
        turretDir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;

        outtake = hw.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (REVERSE_OUTTAKE) outtake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake = hw.get(DcMotorEx.class, INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (REVERSE_INTAKE) intake.setDirection(DcMotorSimple.Direction.REVERSE);

        gate = hw.get(Servo.class, GATE_NAME);
        gate.setPosition(GATE_BLOCK_POS);

        turret = hw.get(DcMotor.class, TURRET_NAME);
        if (REVERSE_TURRET) turret.setDirection(DcMotorSimple.Direction.REVERSE);
        if (!keepTurretZero) turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        battery = hw.voltageSensor.iterator().next();
        try { pinpoint = hw.get(GoBildaPinpointDriver.class, "pinpoint"); } catch (Exception e) { pinpoint = null; }

        try {
            limelight = hw.get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.setPollRateHz(50);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        } catch (Exception e) { limelight = null; }

        savedMakes = loadCalibration();
        started.reset();
    }

    /** Calibration + shooter gains + camera tilt + aim trim + tag order, all in peak_shooter.txt. Returns the make count. */
    int loadCalibration() {
        shot.exitHeightIn = EXIT_HEIGHT_IN;
        wheel.kS = 0;
        wheel.kV = kV * NOMINAL_VOLTS / 12;
        wheel.kP = FlywheelControl.SHOOT_KP;
        wheel.kI = FlywheelControl.SHOOT_KI;
        File file = AppUtil.getInstance().getSettingsFile("peak_shooter.txt");
        final List<double[]> makes = new ArrayList<>();
        boolean modelMarker = false;
        if (file.exists()) {
            try {
                for (String line : ReadWriteFile.readFile(file).split("\n")) {
                    String[] p = line.trim().split(" ");
                    // "make3": saved with the measured geometry (Dec 12: camera 5 in ahead, ball out at 15 in). Older make2 / make / shot
                    // lines were measured with the old geometry and fit badly (worst miss 101 RPM): ignored.
                    if (p[0].equals("make3")) makes.add(new double[]{Double.parseDouble(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3])});
                    if (p[0].equals("angle")) cameraPitchDeg = Double.parseDouble(p[1]);
                    if (p[0].equals("gate") && p.length >= 3) { GATE_BLOCK_POS = Double.parseDouble(p[1]); GATE_OPEN_POS = Double.parseDouble(p[2]); }
                    if (p[0].equals("aimtrim") && p.length >= 2) aimTrim = Double.parseDouble(p[1]);
                    if (p[0].equals("rpmscale") && p.length >= 2) CellShot.RPM_SCALE = Double.parseDouble(p[1]);
                    if (p[0].equals("shotmodel") && p.length >= 2 && Double.parseDouble(p[1]) >= SHOT_MODEL_VERSION) modelMarker = true;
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
        // NEW SHOT MODEL (Dec 13): an aim trim / RPM scale saved for the OLD aim (far-edge + left +10%) and the old RPM would
        // now push every shot off. Reset them ONCE (first run of this code), then mark the file so it never happens again.
        String migrateNote = "";
        if (!modelMarker) {
            if (aimTrim != 0 || CellShot.RPM_SCALE != 1.0)
                migrateNote = String.format("new shot model: old aim trim %+.1f / RPM scale x%.2f reset | ", aimTrim, CellShot.RPM_SCALE);
            aimTrim = 0; CellShot.RPM_SCALE = 1.0;
            saveLine("aimtrim 0.0", "aimtrim");
            saveLine("rpmscale 1.0", "rpmscale");
            saveLine("shotmodel " + SHOT_MODEL_VERSION, "shotmodel");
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
        final String mig = migrateNote;
        if (!spots.isEmpty()) {
            fitBusy = true;
            solver.submit(() -> {                       // never leave fitBusy stuck: it blocks every shot solve
                try { fitNote = mig + (TEST_MODEL ? "RPM: Dec 13 formula (old makes only tune the backup physics: " : "") + shot.fit(spots) + (TEST_MODEL ? ")" : ""); }
                catch (Exception e) { fitNote = "calibration fit failed (" + e.getMessage() + "): RPM from physics"; }
                finally { fitBusy = false; }
            });
        } else fitNote = migrateNote + (TEST_MODEL ? "RPM: Dec 13 formula (x" + CellShot.RPM_SCALE + ", op L1 + D-pad up/down)"
                : "RPM from physics (no make3 saved yet): when a ball goes in, operator CROSS calibrates");
        return makes.size();
    }

    /** Stopper CLOSED / OPEN saved by the Stopper Test (peak_shooter.txt "gate <closed> <open>"), if any. */
    static void loadGatePositions() {
        try {
            File f = AppUtil.getInstance().getSettingsFile("peak_shooter.txt");
            if (!f.exists()) return;
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] p = line.trim().split(" ");
                if (p[0].equals("gate") && p.length >= 3) { GATE_BLOCK_POS = Double.parseDouble(p[1]); GATE_OPEN_POS = Double.parseDouble(p[2]); }
            }
        } catch (Exception ignored) { }
    }

    /** Robot centre + heading {x, y, h} that puts the shooter exit dIn from our up CELL's mouth, sideDeg to the side,
     *  facing the mouth (the exit is the turret pivot, TURRET_X_MM in front of the centre). */
    /**
     * THE SIDE SHOOTING SPOT (Dec 13), for TeleOp SQUARE and all 4 autos: the ball exit SIDE_SPOT_IN from our up CELL's
     * mouth, SIDE_SPOT_DEG to the side, on the side AWAY from the other alliance's HIVE (blue: +x, red: -x). The robot
     * stays SQUARE to the field (facing the HIVE's line) and the turret turns the rest: the robot is a 18 in box, and
     * turned toward the cell its corner hits the wall (at 30 deg it could only get to 42 in; square it fits farther:
     * the extra inch the team saw helping). 46 in / 35 deg: 97.6% in the ensemble sim (48 / 35: 97.8%, 45 / 30: 97.8%)
     * with the robot 3.6 in off the wall (48 / 35: 2.0 in, team: autos must NOT touch the wall), farther from the flower,
     * and the RPM nearly flat there (-2.5 RPM per in). Every auto drive to / from it checked clear (FieldPlanner) and
     * >= 2.7 in from the walls, also while turning (WallCheck).
     * Returns the robot centre {x, y, heading} (field), or null if no spot fits (FieldPlanner: walls, HIVE, flowers).
     */
    static final double SIDE_SPOT_IN = 46, SIDE_SPOT_DEG = 35;
    static double[] sideSpot(boolean red, int sigma) {
        for (double s = SIDE_SPOT_DEG; s >= 20; s -= 5)
            for (double d = SIDE_SPOT_IN; d >= MIN_SHOT_IN; d -= 1) {
                double[] p = sideSpotAt(red, sigma, d, s);
                if (FieldPlanner.fits(p[0], p[1], p[2])) return p;
            }
        return null;
    }
    static double[] sideSpotAt(boolean red, int sigma, double dIn, double sideAbsDeg) {
        double away = red ? -1 : 1, side = Math.toRadians(-sigma * away * sideAbsDeg), hx = BiobuzzField.hiveX(red);
        double ex = hx - sigma * dIn * Math.sin(side), ey = sigma * (CellShot.MOUTH_U + dIn * Math.cos(side));   // ball exit
        double mx = hx, my = sigma * CellShot.MOUTH_U, L = Math.hypot(mx - ex, my - ey), ux = (mx - ex) / L, uy = (my - ey) / L;
        double h = -sigma * Math.PI / 2;                                    // square to the field, facing the HIVE's line
        double px = ex - ShotModel.EXIT_FWD_OF_PIVOT_IN * ux, py = ey - ShotModel.EXIT_FWD_OF_PIVOT_IN * uy;   // turret pivot
        return new double[]{px - (TURRET_X_MM * Math.cos(h) - TURRET_Y_MM * Math.sin(h)) / IN,
                py - (TURRET_X_MM * Math.sin(h) + TURRET_Y_MM * Math.cos(h)) / IN, h};
    }

    static double[] spotFor(boolean red, int sigma, double dIn, double sideDeg) {
        double sr = Math.toRadians(sideDeg), hx = BiobuzzField.hiveX(red);
        double ex = hx - sigma * dIn * Math.sin(sr), ey = sigma * (CellShot.MOUTH_U + dIn * Math.cos(sr));
        double h = Math.atan2(sigma * CellShot.MOUTH_U - ey, hx - ex), piv = TURRET_X_MM / IN + ShotModel.EXIT_FWD_OF_PIVOT_IN;
        return new double[]{ex - piv * Math.cos(h), ey - piv * Math.sin(h), h};
    }

    /** Straight-line distance (in) from the Limelight lens at field (x, y) to the middle of our up-CELL's tags. */
    double tagDist(int sigma, double x, double y) {
        double tx = 0, ty = 0, tz = 0;
        int first = red ? (sigma < 0 ? 34 : 30) : (sigma > 0 ? 42 : 38);
        for (int id = first; id < first + 4; id++) { double[] p = BiobuzzField.tagPos(id, sigma, 1); tx += p[0] / 4; ty += p[1] / 4; tz += p[2] / 4; }
        double camH = Double.isNaN(loc.camHeightIn) ? CAM_HEIGHT_GUESS_IN : loc.camHeightIn;
        return Math.sqrt((tx - x) * (tx - x) + (ty - y) * (ty - y) + (tz - camH) * (tz - camH));
    }

    /** First tag id of our up CELL (red: audience 34 / far 30, blue: audience 38 / far 42). */
    int ourFirstTag(int sg) { return red ? (sg < 0 ? 34 : 30) : (sg > 0 ? 42 : 38); }

    /** Turret angle (deg, + = left) without moving anything: for INIT telemetry and the auto's checks. */
    double readTurretDeg() { return turretDir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG; }

    /** INIT only: robot still, feed odometry + camera frames to the localizer. */
    void senseInit(double now, boolean odoOk, double ox, double oy, double oh) {
        if (odoOk) loc.odom(now, ox, oy, oh, 0);
        readTags(readTurretDeg(), 0, odoOk, now);
    }

    /**
     * Part 1 of a loop: where the robot is, where our up CELL is, distance + side to it.
     * ox, oy, oh: odometry (Pedro) pose; rateDegS: turn rate; speedInS: drive speed.
     */
    void sense(double now, double dt, boolean odoOk, double ox, double oy, double oh, double rateDegS, double speedInS) {
        this.odoOk = odoOk; rate = rateDegS; driveSpeed = speedInS; odoHeading = oh;
        tippedNow = false; odoResetNow = false;
        if (voltTimer.milliseconds() > 200) { vRaw = battery.getVoltage(); voltTimer.reset(); }   // fewer hub reads
        ppStatus = pinpoint == null ? null : pinpoint.getDeviceStatus();
        podFault = ppStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED
                || ppStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                || ppStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED
                || ppStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
        vFilt += 0.2 * (vRaw - vFilt);
        powerScale = vFilt < CRIT_V ? 0.4 : vFilt < LOW_V ? 0.65 : 1.0;
        powerNote = vFilt < CRIT_V ? "BATTERY CRITICAL: power cut to 40%" : vFilt < LOW_V ? "battery low: power 65%" : "";
        // Pinpoint reset (brown-out): the pose jumps. Keep the last good field position instead of believing it.
        boolean odoReset = odoOk && !Double.isNaN(lastOx) && Math.hypot(ox - lastOx, oy - lastOy) > ODO_JUMP_IN;
        if (odoOk) { lastOx = ox; lastOy = oy; }
        if (odoOk) loc.odom(now, ox, oy, oh, rateDegS);
        if (odoReset && lastGood != null) {
            loc.setFieldPose(lastGood[0], lastGood[1], lastGood[2]);
            odoResetNow = true;
            mouthOdom = null;
            tipNote = "ODOMETRY RESET (brown-out?): kept last position, tags will fix it";
        }
        if (loc.posKnown) lastGood = loc.pose();
        turretDeg = readTurretDeg();
        // turret encoder reset (hub brown-out): it reads exactly 0 after being well off centre -> its zero is lost
        if (turret.getCurrentPosition() == 0 && Math.abs(lastTurretDeg) > 10) {
            autoAim = false;
            tipNote = "TURRET ZERO LOST (brown-out?): centre the turret by hand (op SQUARE/CIRCLE), then op OPTIONS";
        }
        turretRate = (turretDeg - lastTurretDeg) / dt;
        lastTurretDeg = turretDeg;
        readTags(turretDeg, turretRate, odoOk, now);
        if (loc.wSign != 0 && loc.wSign != savedTagOrder) { savedTagOrder = loc.wSign; saveLine("tagorder " + savedTagOrder, "tagorder"); }
        fp = loc.pose();
        // shooter velocity in the FIELD frame: odometry differences, turned by the odometry -> field correction, plus the
        // turret pivot swinging with the robot's turn (it sits TURRET_X_MM in front of the centre). For SOTM.
        if (odoOk && !odoReset && !Double.isNaN(velOx) && dt > 1e-3 && dt < 0.25) {
            double vxo = (ox - velOx) / dt, vyo = (oy - velOy) / dt, c = Math.cos(loc.dTh), s = Math.sin(loc.dTh);
            double vfx = c * vxo - s * vyo, vfy = s * vxo + c * vyo, wz = Math.toRadians(rateDegS);
            double rx = (TURRET_X_MM * Math.cos(fp[2]) - TURRET_Y_MM * Math.sin(fp[2])) / IN, ry = (TURRET_X_MM * Math.sin(fp[2]) + TURRET_Y_MM * Math.cos(fp[2])) / IN;
            vfx -= wz * ry; vfy += wz * rx;
            velX += VEL_FILTER * (vfx - velX); velY += VEL_FILTER * (vfy - velY);
        } else if (!odoOk || odoReset) { velX = 0; velY = 0; }
        if (odoOk) { velOx = ox; velOy = oy; }
        shooterSpeed = Math.hypot(velX, velY);
        sigma = loc.sigma(red);                     // our up CELL (tag heights: follows the HIVE when it tips)
        if (sigma != lastSigma) {
            // our up CELL changed (HIVE tipped, or we found it already tipped): the shot and the camera's view were for
            // the other CELL. Drop them; everything below redoes itself for this one.
            if (lastSigma != 0) {
                tipNote = "HIVE TIPPED: now aiming at our " + (sigma < 0 ? "AUDIENCE" : "FAR") + "-side cell";
                tippedNow = true;
                tipSolving = true;                      // no feeding until the new cell's shot is solved
            }
            solveSeq++; win = null; winReady = false; reqD = -1; reqSigma = 0;
            lastSigma = sigma;
        }
        if (winReady) tipSolving = false;
        // shooter exit = turret pivot
        exX = fp[0] + (TURRET_X_MM * Math.cos(fp[2]) - TURRET_Y_MM * Math.sin(fp[2])) / IN;
        exY = fp[1] + (TURRET_X_MM * Math.sin(fp[2]) + TURRET_Y_MM * Math.cos(fp[2])) / IN;
        // WHERE TO AIM: the middle of our up CELL's mouth where the camera last saw it (Limelight), moved with the
        // robot by the odometry (Pedro / Pinpoint) between frames; fades to the field model once out of view.
        mModel = BiobuzzField.mouth(red, sigma);
        camW = 0;
        if (mouthOdom != null && mouthSigma == sigma && loc.posKnown) {
            double age = now - mouthSeenMs;
            camW = age < MOUTH_HOLD_MS ? 1 : Math.max(0, (MOUTH_FADE_MS - age) / (MOUTH_FADE_MS - MOUTH_HOLD_MS));
        }
        mX = mModel[0]; mY = mModel[1];
        if (camW > 0) {
            double[] mc = loc.field(mouthOdom[0], mouthOdom[1], 0);
            mX += camW * (mc[0] - mX);
            mY += camW * (mc[1] - mY);
        }
        // the ball leaves EXIT_FWD_OF_PIVOT_IN in front of the pivot, along the aim: that's what the shot distance is from
        double toM = Math.hypot(mX - exX, mY - exY), ef = toM > 1 ? ShotModel.EXIT_FWD_OF_PIVOT_IN / toM : 0;
        geo = loc.posKnown ? BiobuzzField.shotGeometry(sigma, mX, mY, exX + ef * (mX - exX), exY + ef * (mY - exY)) : null;
        if (podFault && visGeo != null && visSigma == sigma && now - visMs < 1000) geo = visGeo;   // bad pod: camera's distance
        // camera position (on the turret, CAMERA_FWD_OF_PIVOT_MM in front of the pivot)
        double camX = exX + (CAMERA_ON_TURRET ? CAMERA_FWD_OF_PIVOT_MM / IN * Math.cos(fp[2] + Math.toRadians(turretDeg)) : 0);
        double camY = exY + (CAMERA_ON_TURRET ? CAMERA_FWD_OF_PIVOT_MM / IN * Math.sin(fp[2] + Math.toRadians(turretDeg)) : 0);
        tagDistNow = loc.posKnown ? tagDist(sigma, camX, camY) : 0;
        tooClose = geo != null && tagDistNow < MIN_TAG_DIST_IN;
        // the shooter spins up by itself near our up cell (TeleOp)
        if (geo == null || geo[0] > SPIN_DOWN_RANGE_IN) near = false;
        else if (geo[0] < SPIN_UP_RANGE_IN) near = true;
        // SHOOT ON THE MOVE: aim (and pick the RPM) for where the mouth will be relative to a ball that keeps our velocity
        sotmX = mX; sotmY = mY; sotmGeo = geo;
        if (SOTM && geo != null && !podFault && shooterSpeed > SOTM_DEADBAND_IN_S) {
            // compensate at most for SOTM_MAX_IN_S + 5 in/s: faster than that nothing is fed anyway, so don't swing the
            // turret far off while just driving past (autos drive 30+ in/s to the spot)
            double sEff = Math.min(shooterSpeed, SOTM_MAX_IN_S + 5), f = (sEff - SOTM_DEADBAND_IN_S) / shooterSpeed;
            double ux = velX * f, uy = velY * f, d = geo[0];
            for (int i = 0; i < 3; i++) {
                double t = flightTimeS(d), vx = mX - ux * t, vy = mY - uy * t;
                double toV = Math.hypot(vx - exX, vy - exY), e2 = toV > 1 ? ShotModel.EXIT_FWD_OF_PIVOT_IN / toV : 0;
                double[] g = BiobuzzField.shotGeometry(sigma, vx, vy, exX + e2 * (vx - exX), exY + e2 * (vy - exY));
                if (g == null) break;
                sotmX = vx; sotmY = vy; sotmGeo = g; d = g[0];
            }
        }
    }

    /** Turret auto-aim (TeleOp operator OPTIONS). Turned off by itself if the turret encoder zero is lost. */
    boolean autoAim = true;
    private double reqD = -1, reqSide = 999;
    private int reqSigma = 0;

    /** RPM trim (+ = faster). Changing it is allowed even while a ball is going through. */
    void addTrim(double d) { if (d != 0) { trim += d; step += d; } }
    void zeroTrim() { if (trim != 0) { step -= trim; trim = 0; } }

    /** Whole-shot RPM scale (every distance, TeleOp + autos), saved. d = change, e.g. -0.03 = 3% lower. */
    String addRpmScale(double d) {
        CellShot.RPM_SCALE = Math.max(0.5, Math.min(1.5, Math.round((CellShot.RPM_SCALE + d) * 100) / 100.0));
        saveLine("rpmscale " + CellShot.RPM_SCALE, "rpmscale");
        solveSeq++; win = null; winReady = false;           // re-solve so the new RPM shows now
        return String.format("ALL RPM x%.2f (saved)", CellShot.RPM_SCALE);
    }

    /** Aim trim (deg, + = left), saved for every match. */
    String addAimTrim(double d) { aimTrim += d; saveLine("aimtrim " + aimTrim, "aimtrim"); return String.format("aim trim %+.1f deg (saved)", aimTrim); }

    /** "That went in": save this spot + RPM (same file as Auto Shooter) and refit the model. */
    String saveMake() {
        if (geo == null || targetRpm <= 500) return "not saved: position unknown or shooter off";
        boolean ok = saveLine(String.format("make3 %.2f %.2f %.1f", geo[0], geo[1], CellShot.makeRpmToSave(targetRpm)), null);
        String note = ok ? String.format("saved: %.0f in, %.0f deg = %.0f RPM. Refitting...", geo[0], geo[1], targetRpm) : "COULD NOT SAVE";
        if (ok && !fitBusy) {                       // refit, re-solve the shot
            savedMakes = loadCalibration(); reqD = -1;
            solveSeq++; win = null; winReady = false; refitPending = true;   // the trim goes once the new shot is in
            calibrationChanged = true;
        }
        return note;
    }
    /** Deletes every saved make (make3 lines) and goes back to the pure physics RPM. For bad saves. */
    String clearMakes() {
        try {
            File f = AppUtil.getInstance().getSettingsFile("peak_shooter.txt");
            StringBuilder out = new StringBuilder();
            int n = 0;
            if (f.exists()) for (String l : ReadWriteFile.readFile(f).split("\n")) {
                if (l.trim().startsWith("make3 ")) { n++; continue; }
                if (!l.trim().isEmpty()) out.append(l.trim()).append('\n');
            }
            ReadWriteFile.writeFileOrThrow(f, out.toString());
            shot.rpmPerSpeed = new ShotModel().rpmPerSpeed;       // the fit is gone: back to the physics
            shot.launchDeg = ShotModel.LAUNCH_ANGLE_DEG;
            savedMakes = loadCalibration(); reqD = -1;
            solveSeq++; win = null; winReady = false; trim = 0;
            calibrationChanged = true;
            return "deleted " + n + " saved makes: RPM from physics now";
        } catch (Exception e) { return "COULD NOT DELETE the saved makes"; }
    }

    /** Set by saveMake(): the OpMode recomputes anything else built on the shot model (TeleOp safe spots). */
    boolean calibrationChanged = false;

    /** Part 2 of a loop: solve the shot, aim the turret, run the wheel, stopper and intake. */
    void act(double now, double dt, Cmd c) {
        boolean shooting = c.shooting && !c.stopped;
        boolean shootHeld = c.shootHeld && !c.stopped;
        boolean wheelOn = c.wheelOn && !c.stopped;

        // ================= THE SHOT FOR THIS SPOT (solver thread) =================
        boolean jobFree = solveJob == null || solveJob.isDone();
        if (geo != null && jobFree && !fitBusy && (!shooting || !winReady || lastPush == 0)
                && (Math.abs(geo[0] - reqD) > RESOLVE_IN || Math.abs(geo[1] - reqSide) > RESOLVE_DEG || sigma != reqSigma)) {
            reqD = geo[0]; reqSide = geo[1]; reqSigma = sigma;
            final double sd = reqD, ss = reqSide;
            final long seq = solveSeq;
            solveJob = solver.submit(() -> {
                CellShot.Window r = null;
                try {
                    r = shot.solveBest(sd, ss);                  // the aim + RPM with the most room (simulated)
                    if (r == null) r = shot.solveBest(sd, 0);   // no clean shot at this angle: the straight-in RPM for this distance
                    // the physics has small dead spots (e.g. 37 in straight on): take the nearest distance that has a shot
                    for (double k = 1; r == null && k <= NEAREST_SHOT_IN; k++) {
                        r = shot.solveBest(sd + k, 0);
                        if (r == null) r = shot.solveBest(sd - k, 0);
                    }
                } catch (Exception e) { r = null; }
                if (seq == solveSeq) { win = r; winReady = true; }
            });
        }
        if (refitPending && winReady && !fitBusy) { trim = 0; refitPending = false; }   // the refit now includes it
        w = winReady && geo != null ? win : null;
        noShot = geo == null || (winReady && win == null);
        reachable = w != null && shot.rpm(w) <= ShotModel.MAX_RPM;
        if (!shooting || step != 0 || lastPush == 0) {   // never change the RPM while a ball is going through
            // the formula covers every spot 39+ in out, even where the simulator finds no clean shot (team, Dec 12)
            double fAt = geo != null ? shot.formulaRpmAt(geo[0], geo[1]) : Double.NaN;
            double base = reachable ? shot.rpm(w) : !Double.isNaN(fAt) ? fAt : targetRpm > 0 ? targetRpm - trim : outtakeRpm;
            if (TEST_MODEL) base = testModelRpm(sotmGeo != null ? sotmGeo[0] : Double.NaN, sotmGeo != null ? sotmGeo[1] : Double.NaN)
                    * CellShot.RPM_SCALE;   // Dec 13 formula, for the (moving) shot; operator L1 + D-pad = all shots +-3% (saved)
            else if (!Double.isNaN(FIXED_RPM)) base = FIXED_RPM;   // fixed RPM: the calculation is ignored
            else if (geo != null) {
                double w0 = Math.max(0, 1 - Math.abs(geo[1]) / HEAD_ON_FADE_DEG);
                base = base * (1 - w0) + STRAIGHT_RPM * w0;                                         // head-on: 1825
                base += SIDE_BOOST_RPM * Math.max(0, Math.min(1, (Math.abs(geo[1]) - SIDE_BOOST_START_DEG)
                        / (SIDE_BOOST_FULL_DEG - SIDE_BOOST_START_DEG)));                                  // steep angle: more
            }
            double want = Math.max(0, Math.min(ShotModel.MAX_RPM, base + trim));
            if (step != 0 || Math.abs(want - targetRpm) > 8) targetRpm = want;
        }
        step = 0;
        if (!Double.isNaN(c.rpmOverride)) targetRpm = Math.max(0, Math.min(ShotModel.MAX_RPM, c.rpmOverride));   // RPM Test: by hand

        // ================= TURRET (aims from the FIELD position, tags or not) =================
        aimCheck = 0;
        aimErr = 99;
        aimTol = w != null ? Math.max(0.5, Math.min(AIM_TOLERANCE_DEG, 0.6 * w.aimHalf())) : AIM_TOLERANCE_DEG;
        tcmd = 0;
        double limit = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
        if (!Double.isNaN(c.manualTurret)) {
            tcmd = c.manualTurret;
            aim = "MANUAL";
        } else if (!Double.isNaN(c.holdTurretDeg)) {
            double e = clamp(c.holdTurretDeg, limit) - turretDeg;
            if (Math.abs(e) > TURRET_DEADBAND_DEG / 2) tcmd = clamp(TURRET_KP * e + Math.signum(e) * TURRET_KS, TURRET_MAX_POWER);
            aim = String.format("HOLD %.0f deg", c.holdTurretDeg);
        } else if (!autoAim) aim = "auto-aim OFF (operator OPTIONS)";
        else if (!c.aimActive) aim = "waiting: nothing moves until you drive or hold R2";
        else if (!loc.posKnown) {
            // Don't know where we are yet: sweep the camera (on the turret) across the field until it sees a tag.
            // Stop at each angle so the picture's turret angle is exact.
            double sweep = SCAN_DEG[scanIdx];
            if (Math.abs(sweep - turretDeg) < 2 && scanTimer.milliseconds() > SCAN_DWELL_MS) { scanIdx = (scanIdx + 1) % SCAN_DEG.length; scanTimer.reset(); }
            else if (Math.abs(sweep - turretDeg) >= 2) scanTimer.reset();
            double e = SCAN_DEG[scanIdx] - turretDeg;
            if (Math.abs(e) > TURRET_DEADBAND_DEG / 2) tcmd = clamp(TURRET_KP * e + Math.signum(e) * TURRET_KS, SCAN_POWER);
            aim = "SEARCHING for HIVE tags (turret sweep)" + (odoOk ? "" : " -- no odometry!");
        } else {
            boolean camOnly = podFault && odoOk && visSigma == sigma && now - visMs < VIS_FRESH_MS;
            // aim point: the mouth, moved toward the CELL's FAR edge (the outer tag on the side away from us) when we're
            // off to the side. The CELL runs along field x, so "far" = the x direction away from the robot.
            double sideDeg = geo != null ? Math.abs(geo[1]) : 0;
            edgeFrac = EDGE_AIM_FRACTION * Math.max(0, Math.min(1, (sideDeg - EDGE_START_DEG) / (EDGE_FULL_DEG - EDGE_START_DEG)));
            double bX = sotmX, bY = sotmY;                // the mouth, moved for our motion (SOTM; = the mouth when still)
            double aimX = bX - Math.signum(exX - bX) * EDGE_SHIFT_IN * edgeFrac, aimY = bY;
            double edgeDeg = Math.toDegrees(BiobuzzField.wrap(Math.atan2(aimY - exY, aimX - exX) - Math.atan2(mY - exY, mX - exX)));
            double realTarget = (camOnly
                    ? visTargetDeg - Math.toDegrees(BiobuzzField.wrap(odoHeading - visHeadOdo)) + edgeDeg   // camera + gyro
                    : Math.toDegrees(BiobuzzField.wrap(Math.atan2(aimY - exY, aimX - exX) - fp[2])))
                    + (USE_SIM_AIM_OFFSET && w != null ? w.aimMid() : 0) + aimTrim   // operator D-pad left/right trims this (saved)
                    + (sotmGeo != null ? nearAimDeg(sotmGeo[0], sotmGeo[1]) : 0);  // lean to the CELL's near side (sim)
            // LEFT SIDE: aiming too sharp from there -> add 10% of the turret angle toward the left (+)
            // (shotGeometry side > 0 = robot to the RIGHT of the CELL as you face it, so left = side < 0)
            leftSide = geo != null && LEFT_SIDE_SIGN * geo[1] < -LEFT_SIDE_MIN_DEG;
            if (leftSide) realTarget += LEFT_AIM_FRACTION * Math.abs(realTarget);
            double target = realTarget;
            aim = Math.abs(target) > limit ? "OUT OF RANGE: turn the robot"
                    : camW > 0.99 ? String.format("ON TARGET (camera %d tag%s + odometry)", mouthTags, mouthTags == 1 ? "" : "s")
                    : camW > 0 ? "ON TARGET (camera fading, odometry)" : "ON TARGET (odometry)";
            // LOST: no tag for LOST_MS while stopped on the predicted spot (the odometry's guess is shown WRONG) and not
            // shooting -> look around where the CELL should be, then sweep wide, until the Limelight finds tags.
            // While driving, tags drop out (blur, turret catching up): keep aiming by odometry.
            boolean stoppedOnIt = driveSpeed < 3 && Math.abs(rate) < 15 && Math.abs(clamp(realTarget, limit) - turretDeg) < 3;
            if (!stoppedOnIt || now - anyTagMs < LOST_MS) lostSince = now;
            boolean lost = limelight != null && !shooting && c.searchAllowed
                    && (now - lostSince > LOST_MS || (loc.fixes == 0 && now - anyTagMs > LOST_MS));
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
        // position unknown (no Pinpoint / no tag yet): don't block, aim by eye at the default RPM
        aimed = !autoAim || !loc.posKnown || Math.abs(aimErr) < aimTol;

        // ================= SHOOTER WHEEL =================
        double velocity = outtake.getVelocity();
        rpm = velocity * 60 / (TICKS_PER_REV * GEAR_RATIO);
        rpmFilt = wheelOn ? rpmFilt + SPEED_FILTER * (rpm - rpmFilt) : rpm;
        half = reachable ? shot.halfWindowRpm(w) : Double.NaN;
        feedOk = Double.isNaN(half) ? FEED_OK_RPM : Math.max(FEED_MIN_RPM, Math.min(FEED_OK_RPM, 0.6 * half));
        double power = 0;
        double wheelRpm = shootHeld ? targetRpm : IDLE_RPM_FRACTION * targetRpm;   // idle at 60% until shooting
        // smoothed battery voltage for the compensation (the raw value sags with every load spike); speed NOT smoothed
        if (wheelOn) power = wheel.power(wheelRpm * GEAR_RATIO * TICKS_PER_REV / 60, velocity, dt, vFilt, shooting, 0);
        else wheel.reset();
        if (wheelOn && shooting && targetRpm - rpm > RECOVER_RPM) power = RECOVER_POWER;
        power = Math.min(power, shooting ? 1.0 : powerScale);                 // low battery: no full-power idling
        shooterCmd = power > shooterCmd ? Math.min(power, shooterCmd + SHOOTER_RAMP_PER_S * dt) : power;   // ramp up only
        power = shooterCmd;
        spinningUp = wheelOn && shooterCmd > 0.8 && rpm < 0.9 * wheelRpm;    // big draw: the OpMode caps the drive
        outtake.setPower(power);
        if (!wheelOn || Math.abs(targetRpm - rpm) > 40) steady.reset();
        ready = steady.milliseconds() > 150 && aimed && (reachable || !loc.posKnown);

        // ================= STOPPER + INTAKE =================
        // FEED CHECKS (Dec 13): a ball goes only with the turret ON the cell and the robot not moving faster than SOTM can make
        // up for (sim at 45 in: 3 deg off = 2.4 in sideways; 20 in/s toward the HIVE = 82% in). Driver L1 skips them.
        boolean blindAim = !autoAim || !loc.posKnown || !Double.isNaN(c.manualTurret) || !Double.isNaN(c.holdTurretDeg);
        boolean aimOkFeed = blindAim || Math.abs(aimErr) <= FEED_AIM_DEG;
        boolean moveOkFeed = !odoOk || ((SOTM ? shooterSpeed <= SOTM_MAX_IN_S : driveSpeed < FEED_STILL_IN_S)
                && Math.abs(rate) <= (SOTM ? FEED_MAX_TURN_DEG_S : MAX_SPIN_DEG_S));
        boolean still = moveOkFeed;
        // No range / distance checks for now (team, Dec 13): R2 or an auto volley = shoot from wherever the robot is.
        shotOk = true;
        boolean nearSpeed = wheelOn && Math.abs(targetRpm - rpmFilt) <= SHOOT_RPM_TOL;   // +-25 RPM, nothing looser
        // STOPPER: shooting (R2 held / auto volley) -> the stopper opens ONLY once the wheel is at the target RPM (within
        // max(feedOk, 60)), then is told OPEN every loop until shooting stops (R2 let go). Never at speed = never opens
        // (team, Dec 12: no more "open anyway after 1.5 s"); TeleOp buzzes the driver while it waits (waitingForSpeed).
        if (!shooting) { shootHeldFor.reset(); pushing = false; waitingForAim = false; }
        if (!shooting || c.reverse) gateArmed = false;
        else if (nearSpeed) gateArmed = true;
        waitingForSpeed = shooting && !c.reverse && !gateArmed && c.gateOverride == 0;
        // MANUAL OVERRIDE (TeleOp driver L1): beats everything above. Open = the intake feeds like a shot while shooting.
        if (c.gateOverride > 0) gateArmed = true;
        else if (c.gateOverride < 0) gateArmed = false;
        gate.setPosition(gateArmed ? GATE_OPEN_POS : GATE_BLOCK_POS);
        if (!gateArmed) { gateOpenFor.reset(); feedWait.reset(); }
        feedNote = "";
        if (c.reverse) { push = -INTAKE_POWER; feedNote = "INTAKE REVERSE (R1)"; }   // beats everything else
        else if (c.stopped) push = 0;
        else if (shooting) {
            // STOPPER OPEN = intake at FULL power the whole time (team, Dec 13), after GATE_TRAVEL_MS for the servo to
            // move out of the way. (Was: pushed only while the wheel was in the hit window, after 600 ms: too timid.)
            boolean checksOk = c.gateOverride > 0 || (aimOkFeed && moveOkFeed);
            boolean go = gateArmed && gateOpenFor.milliseconds() > GATE_TRAVEL_MS && nearSpeed && checksOk;   // pause outside +-25 / off aim / moving
            if (!c.fullFeed) {
                // ONE AT A TIME (auto volleys that must stop after N balls). A push STARTS when the wheel is in the hit
                // window (or after FEED_MAX_WAIT_MS), then runs without stopping until that ball is seen leaving (wheel
                // dip) or PUSH_MAX_MS, then waits for the wheel again. (Was: on only in the loops the speed was in the
                // window -> the speed reading wobbling across the edge flicked the intake on/off = jitter, Dec 13.)
                boolean inWindow = nearSpeed && checksOk;
                boolean canStart = gateArmed && gateOpenFor.milliseconds() > GATE_FIRST_MS;
                // ...or the wheel left +-25 after the push began: the ball went even if the counter missed its dip (never
                // push the next ball into a dipping wheel)
                boolean dipped = !nearSpeed && pushTimer.milliseconds() > 60;
                if (pushing && (shots > shotsAtPush || dipped || pushTimer.milliseconds() > PUSH_MAX_MS || !gateArmed)) { pushing = false; feedWait.reset(); }
                else if (!pushing && canStart && inWindow) { pushing = true; shotsAtPush = shots; pushTimer.reset(); }   // only inside +-25 RPM
                go = pushing;
            } else pushing = false;
            push = go ? FEED_POWER : 0;
            waitingForAim = gateArmed && !c.reverse && gateOpenFor.milliseconds() > GATE_TRAVEL_MS && nearSpeed && !checksOk;
            feedNote = !gateArmed ? String.format("spinning up: %.0f / %.0f RPM (opens at +-%.0f)", rpmFilt, targetRpm, SHOOT_RPM_TOL)
                    : push > 0 ? "FEEDING" : !nearSpeed ? String.format("PAUSED: %.0f / %.0f RPM, waiting for +-%.0f", rpmFilt, targetRpm, SHOOT_RPM_TOL)
                    : !aimOkFeed ? (Math.abs(aimErr) >= 90 ? "PAUSED: cell out of turret range, turn the robot" : String.format("PAUSED: turret %.1f deg off the cell", aimErr))
                    : !moveOkFeed ? String.format("PAUSED: moving %.0f in/s / turning %.0f deg/s (max %.0f / %.0f)", shooterSpeed, Math.abs(rate), SOTM_MAX_IN_S, FEED_MAX_TURN_DEG_S)
                    : "opening stopper";
            if (geo != null && geo[0] < TOO_CLOSE_IN) feedNote += String.format(" | TOO CLOSE (%.0f in): back up to 40-52 in", geo[0]);
        } else if (c.intake == Intake.COLLECT) push = INTAKE_POWER;   // collect, stopper stays closed
        else if (c.intake == Intake.HOLD) push = INTAKE_IDLE_POWER;   // gentle hold so balls don't roll out
        else if (c.intake == Intake.REVERSE) push = -AUTO_REVERSE_POWER;   // auto after shooting: push away, take nothing in
        else push = 0;
        if (!c.reverse && !(shooting && gateArmed)) push *= Math.max(powerScale, 0.6);   // low battery: gentler intake (never while feeding)
        // INTAKE STALL: pushing hard but barely turning (balls jammed against the closed stopper, or full) ->
        // drop to the gentle hold instead of drawing stall current. Reset when it turns again or the push changes.
        double intakeTps = Math.abs(intake.getVelocity());
        if (intakeTps > 300) intakeEncoderWorks = true;                   // only trust "not turning" if the encoder works
        if (!intakeEncoderWorks || Math.abs(push) < 0.5 || intakeTps > INTAKE_STALL_TPS || (shooting && push > 0)) { intakeStallTimer.reset(); intakeStalled = false; }
        else if (intakeStallTimer.milliseconds() > INTAKE_STALL_MS) intakeStalled = true;
        if (intakeStalled) push = Math.signum(push) * INTAKE_IDLE_POWER;
        intake.setPower(push);
        lastPush = shooting ? push : 0;

        // ================= SHOT COUNTER: each ball leaving makes the wheel dip =================
        double errTps = (targetRpm - rpm) * GEAR_RATIO * TICKS_PER_REV / 60;
        // the wheel's speed just BEFORE now (highest of the last ~4 readings, ~80-100 ms)
        double pre = 0; for (int i = 0; i < Math.min(rpmHistN, rpmHist.length); i++) pre = Math.max(pre, rpmHist[i]);
        double fallTps = rpmHistN > 0 ? (pre - rpm) * GEAR_RATIO * TICKS_PER_REV / 60 : 0;
        // a ball = below target AND the wheel itself just FELL (a target that jumps up while driving is not a ball: the
        // digital twin counted 25-27 balls for 24 that way; coasting after a target drop falls ~27 tps in 100 ms, and only after a big target DROP)
        // ...and not within SHOT_REFRACTORY_MS of the last one (the reading bouncing one 43 RPM step at the end of a dip
        // counted the same ball twice; balls are >= 0.37 s apart even at full feed)
        if (gateArmed && !inDip && errTps > SHOT_DIP_TPS_TS && fallTps > SHOT_FALL_TPS && now - lastShotMs > SHOT_REFRACTORY_MS) {
            inDip = true; shots++; lastShotMs = now;
            dipRec = new double[]{now, geo != null ? geo[0] : Double.NaN, geo != null ? geo[1] : Double.NaN, targetRpm, pre, rpm,
                    vFilt, Math.abs(aimErr) < 90 ? aimErr : Double.NaN, shooterSpeed};
        }
        if (inDip && dipRec != null) dipRec[5] = Math.min(dipRec[5], rpm);
        if (inDip && errTps < SHOT_DIP_TPS_TS / 2) { inDip = false; if (dipRec != null) logShot(dipRec); dipRec = null; }
        if (!wheelOn) { inDip = true; dipRec = null; }                     // spinning up from rest is not a shot
        rpmHist[rpmHistN++ % rpmHist.length] = rpm;
    }

    /** Keeps the ball's row and appends it to shot_log.csv on the hub (never lets a file problem stop the robot). */
    private void logShot(double[] r) {
        shotRecords.add(r); shotsLogged++;
        if (shotRecords.size() > 300) shotRecords.remove(0);
        try {
            File f = AppUtil.getInstance().getSettingsFile("shot_log.csv");
            boolean fresh = !f.exists();
            try (java.io.FileWriter fw = new java.io.FileWriter(f, true)) {
                if (fresh) fw.write("ms,distIn,sideDeg,targetRpm,preRpm,minRpm,batteryV,aimErrDeg,speedInS\n");
                fw.write(String.format(java.util.Locale.US, "%.0f,%.1f,%.1f,%.0f,%.0f,%.0f,%.2f,%.2f,%.1f%n", r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]));
            }
        } catch (Throwable ignored) { }
    }

    void stop() {
        outtake.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
        gate.setPosition(GATE_BLOCK_POS);
        if (limelight != null) limelight.stop();
        solver.shutdownNow();
    }

    static double clamp(double v, double m) { return Math.max(-m, Math.min(m, v)); }

    /** Adds a line to peak_shooter.txt (or replaces the line starting with replaceKey). Keeps everything else. */
    static boolean saveLine(String line, String replaceKey) {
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

    /** Reads a new Limelight frame (if any) into the localizer. turretRate in deg/s. Returns true if a frame was read. */
    private boolean readTags(double turretDeg, double turretRate, boolean odoOk, double now) {
        if (limelight == null) return false;
        // nothing new from the Limelight for a while (unplugged / stalled): start it again
        // (only restart the polling if it stopped; never switch the pipeline from here: that's a web request that can
        // block the loop, and re-switching every few seconds kept the Limelight reloading instead of sending pictures)
        if (!limelight.isRunning() && now - llRestartMs > 2 * LL_STALE_RESTART_MS) {
            llRestartMs = now; llRestarts++;
            try { limelight.start(); } catch (Exception ignored) { }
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
        if (!obs.isEmpty()) anyTagMs = now;                                  // saw at least one HIVE tag
        int ourCl = BiobuzzField.clusterOf(ourFirstTag(loc.sigma(red)));
        for (FieldLocalizer.Obs o : obs) if (BiobuzzField.clusterOf(o.id) == ourCl) { ourTagsMs = now; ourTagFrames++; break; }
        // CAMERA CHECK: where our CELL's tags are in the picture (0 = straight ahead of the camera = the turret)
        double sb = 0; int nb = 0;
        for (FieldLocalizer.Obs o : obs) if (BiobuzzField.clusterOf(o.id) == ourCl) { sb += Math.toDegrees(Math.atan2(o.left, o.fwd)); nb++; }
        if (nb > 0) { camTagsDeg = sb / nb; camTagsMs = now; }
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
            int cl = BiobuzzField.clusterOf(ourFirstTag(sgNow));
            double[] off = loc.clusterOffset(capture, obs, cl, turretAtCapture, pivF, pivL, camF, camYaw);
            if (off != null) {
                // turret angle to the mouth at the moment of the picture (pose error cancels: same pose for both ends)
                double[] pa = loc.poseAt(capture), m0 = BiobuzzField.mouth(red, sgNow);
                double mx = m0[0] + off[0], my = m0[1] + off[1];
                double px = pa[0] + pivF * Math.cos(pa[2]) - pivL * Math.sin(pa[2]), py = pa[1] + pivF * Math.sin(pa[2]) + pivL * Math.cos(pa[2]);
                visTargetDeg = Math.toDegrees(BiobuzzField.wrap(Math.atan2(my - py, mx - px) - pa[2]));
                visHeadOdo = pa[3];
                double d = Math.hypot(mx - px, my - py), ef = d > 1 ? ShotModel.EXIT_FWD_OF_PIVOT_IN / d : 0;
                visGeo = BiobuzzField.shotGeometry(sgNow, mx, my, px + ef * (mx - px), py + ef * (my - py));
                visSigma = sgNow; visMs = now;
            }
            if (off != null && Math.hypot(off[0], off[1]) < MOUTH_MAX_OFF_IN) {
                double[] m = BiobuzzField.mouth(red, sgNow), mo = loc.toOdom(m[0] + off[0], m[1] + off[1], 0);
                if (mouthOdom == null || mouthSigma != sgNow || now - mouthSeenMs > MOUTH_FADE_MS) mouthOdom = new double[]{mo[0], mo[1]};
                else { mouthOdom[0] += MOUTH_FILTER * (mo[0] - mouthOdom[0]); mouthOdom[1] += MOUTH_FILTER * (mo[1] - mouthOdom[1]); }
                mouthSigma = sgNow; mouthSeenMs = now; mouthTags = (int) off[2]; mouthOffIn = Math.hypot(off[0], off[1]);
            }
        }
        return true;
    }

    /** A camera view from before setPose() is in the old odometry coordinates: forget it. */
    void forgetCameraView() { mouthOdom = null; }
}
