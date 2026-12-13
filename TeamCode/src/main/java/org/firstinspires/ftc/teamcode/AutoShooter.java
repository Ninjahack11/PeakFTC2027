package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * The autos' side of TrackingShooter: the SAME tracking, aim, RPM, wheel and feeding as Match TeleOp, driven by the
 * auto's steps instead of the gamepads. Owns the per-loop follower.update() (call update() once per loop, never
 * follower.update() yourself).
 *
 * A volley = TeleOp's "R2 held at a safe spot": stopper opens once the wheel is at speed (and only 37+ in from the
 * cell), every ball is pushed in the hit window. It ends once `balls` shots are seen (wheel dips) or after its time limit.
 */
class AutoShooter {
    static final double VOLLEY_END_AFTER_LAST_MS = 300;
    /** Volley time limit: spin-up give-up + stopper opening + ~0.9 s per ball (a stuck ball can't stall the auto). */
    static double volleyMaxMs(int balls) { return TrackingShooter.SPINUP_GIVEUP_MS + TrackingShooter.GATE_FIRST_MS + 900 * balls; }

    final TrackingShooter sh = new TrackingShooter();
    final TrackingShooter.Cmd cmd = new TrackingShooter.Cmd();
    private final Follower follower;
    final boolean red;

    /** What the auto wants from the shooter between volleys. */
    boolean spinUp = false;                          // wheel at full target RPM (driving to the spot / about to shoot)
    TrackingShooter.Intake intake = TrackingShooter.Intake.HOLD;
    double holdTurretDeg = Double.NaN;               // NaN = track our up CELL; a number = hold that angle (0 = centre)

    private boolean volleyActive = false;
    private int volleyBalls = 0, volleyStart = 0;
    private double volleyMax = 0;
    private final ElapsedTime volleyTimer = new ElapsedTime(), loop = new ElapsedTime();

    AutoShooter(Follower follower, boolean red) { this.follower = follower; this.red = red; }

    /** INIT: hardware (turret must be CENTRED: its encoder is zeroed here) + the robot's known start pose (Pedro). */
    void init(HardwareMap hw, Pose startPedro) {
        sh.init(hw, red, false);
        setStart(startPedro);
    }

    /** The robot is exactly here (Pedro coordinates): odometry and field position both. */
    void setStart(Pose p) {
        follower.setPose(p);
        follower.update();
        sh.loc.odom(now(), follower.pose().x(), follower.pose().y(), follower.pose().heading(), 0);
        sh.loc.setFieldPose(p.x() - BiobuzzField.PEDRO_CENTER, p.y() - BiobuzzField.PEDRO_CENTER, p.heading());
        sh.forgetCameraView();
    }

    /** INIT loop: robot still, the camera already reads the HIVEs (tilt, tag order, camera height). */
    void initLoop() {
        follower.update();
        Pose p = follower.pose();
        sh.senseInit(now(), true, p.x(), p.y(), p.heading());
    }

    void startVolley(int balls) {
        volleyActive = true;
        volleyBalls = balls;
        volleyStart = sh.shots;
        volleyMax = volleyMaxMs(balls);
        volleyTimer.reset();
    }

    void stopVolley() { volleyActive = false; }
    boolean volleyDone() { return !volleyActive; }
    /** Balls seen leaving in the current / last volley. */
    int volleyFired() { return sh.shots - volleyStart; }

    /** Once per loop: follower, where we are, then shot + turret + wheel + stopper + intake. */
    void update() {
        double dt = Math.max(loop.seconds(), 1e-3);
        loop.reset();
        double now = now();
        follower.update();
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        boolean odoOk = !Double.isNaN(p.x()) && !Double.isNaN(p.heading());
        sh.sense(now, dt, odoOk, p.x(), p.y(), p.heading(), Math.toDegrees(v.omega), Math.hypot(v.vx, v.vy));

        cmd.stopped = false;
        cmd.reverse = false;
        cmd.wheelOn = spinUp || volleyActive;
        cmd.shootHeld = spinUp || volleyActive;
        cmd.shooting = volleyActive;
        cmd.intake = intake;
        cmd.aimActive = true;
        cmd.manualTurret = Double.NaN;
        cmd.holdTurretDeg = volleyActive ? Double.NaN : holdTurretDeg;
        cmd.searchAllowed = true;
        // a volley that empties the robot feeds at full power (like TeleOp); one that must stop after N balls (the garden
        // auto's 3, then watch for the TIP) feeds one at a time so the next ball can't follow before it stops
        cmd.fullFeed = volleyBalls >= 4 || volleyBalls == 1;
        sh.act(now, dt, cmd);

        if (volleyActive) {
            boolean allOut = volleyFired() >= volleyBalls && now - sh.lastShotMs > VOLLEY_END_AFTER_LAST_MS;
            if (allOut || volleyTimer.milliseconds() > volleyMax) volleyActive = false;
        }
    }

    void stop() { sh.stop(); }

    /**
     * Where to shoot from: TeleOp's side spot (TrackingShooter.sideSpot). Only if it doesn't fit: the old spot, in front
     * of our up CELL (sigma) at the tested distance (40 in from the ball exit), straight in
     * if the robot fits there, else angled a little (up to 15 deg: a FLOWER sits next to the partner wall's spot), and only
     * then moved in (never under MIN_SHOT_IN). Pedro pose, facing the cell.
     */
    static Pose shootSpot(boolean red, int sigma) {
        double[] sideSpot = TrackingShooter.sideSpot(red, sigma);   // Dec 13: TeleOp's SQUARE spot (48 in, 35 deg, away side)
        if (sideSpot != null) return pedro(sideSpot);
        for (double side : SPOT_SIDES_DEG)
            for (double d = TrackingShooter.FAV_DIST_IN; d >= TrackingShooter.MIN_SHOT_IN; d -= 0.5) {
                double[] f = TrackingShooter.spotFor(red, sigma, d, side);
                if (FieldPlanner.fits(f[0], f[1], f[2])) return pedro(f);
            }
        return pedro(TrackingShooter.spotFor(red, sigma, TrackingShooter.MIN_SHOT_IN, 0));
    }
    static final double[] SPOT_SIDES_DEG = {0, 5, -5, 10, -10, 15, -15};

    static Pose pedro(double[] f) { return new Pose(f[0] + BiobuzzField.PEDRO_CENTER, f[1] + BiobuzzField.PEDRO_CENTER, f[2]); }

    /** Turret angle (deg, + = left) that points the camera at a HIVE's CELL mouth from the current pose. */
    double turretToward(boolean redHive, int sigma) {
        double[] m = BiobuzzField.mouth(redHive, sigma);
        return Math.toDegrees(BiobuzzField.wrap(Math.atan2(m[1] - sh.exY, m[0] - sh.exX) - sh.fp[2]));
    }

    String status() {
        return String.format("%s | STOPPER %s | %.0f / %.0f RPM | %s | shots %d | %s", volleyActive ? "VOLLEY" : spinUp ? "spun up" : "idle",
                sh.gateArmed ? "OPEN" : "closed", sh.rpm, sh.targetRpm, sh.geo == null ? "no shot from here" : String.format("%.0f in, %.0f deg", sh.geo[0], sh.geo[1]),
                sh.shots, volleyActive ? sh.feedNote : sh.aim);
    }

    static double now() { return System.nanoTime() / 1e6; }
}
