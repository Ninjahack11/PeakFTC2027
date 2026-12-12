package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.MainTeleOp.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Shooter + intake + stopper + turret for the autos. Call update() once every loop.
 * Hardware names, directions, stopper positions and shooter gains all come from MainTeleOp,
 * so auto and TeleOp always behave the same. Gains from Shooter Tune are used if it has been run.
 *
 * Volley (one call to startVolley):
 *   SPINUP   stopper CLOSED, wait until the wheel is within the feed window (or SPINUP_TIMEOUT_MS)
 *   OPENING  stopper OPEN, wait STOPPER_OPEN_MS for the servo to move
 *   FEEDING  intake pushes a ball ONLY while the wheel is within FEED_OK_RPM, so every ball leaves at the
 *            right speed. Ends FIRE_END_AFTER_LAST_MS after the last expected ball, or after FEED_MAX_MS.
 *   then     stopper CLOSED, intake back to HOLD
 */
class AutoMechanisms {
    // ---------- Timing ----------
    static final double SPINUP_TIMEOUT_MS = 2000;   // fire anyway if the wheel never settles
    static final double STOPPER_OPEN_MS = 600;      // stopper open time before any ball is pushed (Auto Shooter's GATE_FIRST_MS)
    static final double FEED_MAX_MS = 3000;         // longest a volley can take (a stuck ball can't stall the auto)
    static final double FIRE_END_AFTER_LAST_MS = 250;
    static final double FEED_OK_RPM = 40, FEED_MIN_RPM = 15;   // feed gate: 60% of the shot's hit window, kept in 15..40 RPM
    static final double SPEED_FILTER = 0.3;         // smoothing of the measured RPM for the feed gate (as in Auto Shooter)
    static final double RECOVER_RPM = 80;           // shooting and this far below target -> full power to recover (Auto Shooter)
    static final double FEED_POWER = 1.0;           // intake power while feeding: full, so the LAST ball reaches the wheel
    static final double READY_HOLD_MS = 100;        // wheel must stay in the window this long before the first ball
    // Extra wheel power while a ball is pushed. 0: the simulation showed TeleOp's 0.20 overshoots the wheel and drops
    // accuracy (Red volley 1: 2.0 -> 3.0 of 4 with it off); full-power recovery (RECOVER_RPM) already refills the wheel.
    static final double AUTO_FIRE_BOOST = 0;

    enum IntakeMode { OFF, HOLD, COLLECT }
    enum Volley { IDLE, SPINUP, OPENING, FEEDING }

    private DcMotorEx outtake, intake;
    private DcMotor turret;
    private Servo gate;
    private VoltageSensor battery;

    double targetRpm = 0;
    boolean shooterOn = false;
    IntakeMode intakeMode = IntakeMode.HOLD;
    Volley volley = Volley.IDLE;
    double turretAimDeg = 0;          // + = left, 0 = straight ahead (turret centred at INIT)
    double feedOkRpm = FEED_OK_RPM;   // set per volley from the shot's hit window
    double rpmFilt = 0;

    // shooter gains (power per tick/s), from MainTeleOp or Shooter Tune
    private double gS = 0, gV = kV, gP = kP, gI = kI;
    String gainSource = "TeleOp hand-tuned";

    private double integral = 0;
    private boolean inDip = false;
    int shots = 0, volleyShots = 0, volleyBalls = 0;
    double rpm = 0;
    boolean pushing = false;
    private final ElapsedTime volleyTimer = new ElapsedTime(), readyTimer = new ElapsedTime(), lastShot = new ElapsedTime();

    void init(HardwareMap hw) {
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
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // position at INIT = centre
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        battery = hw.voltageSensor.iterator().next();

        double[] g = FlywheelControl.loadSavedGains();
        if (g != null) {
            double k = 12.0 / NOMINAL_VOLTS;
            gS = g[0] * k; gV = g[1] * k; gP = g[2] * k; gI = g[3] * k;
            gainSource = "Shooter Tune";
        }
    }

    /** Spin up, open the stopper, feed until `balls` shots are seen (or FEED_MAX_MS). */
    void startVolley(int balls) {
        startVolley(balls, Double.NaN);
    }

    /** halfWindowRpm = the shot's hit window (from AutoShot); the feed gate is 60% of it, within 15..40 RPM. */
    void startVolley(int balls, double halfWindowRpm) {
        feedOkRpm = Double.isNaN(halfWindowRpm) ? FEED_OK_RPM : Math.max(FEED_MIN_RPM, Math.min(FEED_OK_RPM, 0.6 * halfWindowRpm));
        shooterOn = true;
        volleyBalls = balls;
        volleyShots = 0;
        volley = Volley.SPINUP;
        volleyTimer.reset();
        readyTimer.reset();
    }

    boolean volleyDone() { return volley == Volley.IDLE; }

    void update(double dt) {
        double tps = targetRpm * GEAR_RATIO * TICKS_PER_REV / 60.0;
        double velocity = outtake.getVelocity();
        double error = tps - velocity;
        rpm = velocity * 60.0 / (TICKS_PER_REV * GEAR_RATIO);
        rpmFilt = shooterOn ? rpmFilt + SPEED_FILTER * (rpm - rpmFilt) : rpm;
        boolean inWindow = shooterOn && Math.abs(targetRpm - rpmFilt) <= feedOkRpm;
        if (!inWindow) readyTimer.reset();

        // ---------- Volley steps ----------
        switch (volley) {
            case SPINUP:
                if (readyTimer.milliseconds() >= READY_HOLD_MS || volleyTimer.milliseconds() > SPINUP_TIMEOUT_MS) {
                    volley = Volley.OPENING;
                    volleyTimer.reset();
                }
                break;
            case OPENING:
                if (volleyTimer.milliseconds() >= STOPPER_OPEN_MS) {
                    volley = Volley.FEEDING;
                    volleyTimer.reset();
                }
                break;
            case FEEDING:
                boolean allOut = volleyShots >= volleyBalls && lastShot.milliseconds() > FIRE_END_AFTER_LAST_MS;
                if (allOut || volleyTimer.milliseconds() > FEED_MAX_MS) volley = Volley.IDLE;
                break;
            default:
                break;
        }
        boolean feeding = volley == Volley.FEEDING;
        pushing = feeding && inWindow;

        // ---------- Stopper ----------
        boolean open = volley == Volley.OPENING || volley == Volley.FEEDING;
        gate.setPosition(open ? GATE_OPEN_POS : GATE_BLOCK_POS);

        // ---------- Intake ----------
        double ip;
        if (feeding) ip = pushing ? FEED_POWER : 0;                 // wait for the wheel between balls
        else if (intakeMode == IntakeMode.COLLECT) ip = INTAKE_POWER;
        else if (intakeMode == IntakeMode.HOLD) ip = INTAKE_IDLE_POWER;  // keeps balls from rolling out
        else ip = 0;
        intake.setPower(ip);

        // ---------- Shooter PIDF (same law as MainTeleOp) ----------
        double power = 0;
        if (shooterOn && targetRpm > 0) {
            double scale = NOMINAL_VOLTS / Math.max(battery.getVoltage(), MIN_VOLTS);
            if (error > BOOST_TPS || (feeding && targetRpm - rpm > RECOVER_RPM)) { power = 1.0; integral = 0; }
            else if (error < -OVERSPEED_TPS) { power = 0; integral = 0; }
            else {
                if (!feeding) integral += error * dt;                 // frozen during a volley
                if (gI > 0) { double m = I_MAX_POWER / gI; integral = Math.max(-m, Math.min(m, integral)); }
                double boost = pushing ? AUTO_FIRE_BOOST : 0;
                power = Math.max(0, Math.min(1, (gS + gV * tps + gP * error + gI * integral + boost) * scale));
            }
        } else integral = 0;
        outtake.setPower(power);

        // ---------- Shot counter: each ball makes the wheel dip ----------
        if (shooterOn && !inDip && error > SHOT_DIP_TPS) {
            inDip = true; shots++; lastShot.reset();
            if (volley == Volley.OPENING || feeding) volleyShots++;   // a ball can slip out while the stopper opens
        }
        if (inDip && error < SHOT_DIP_TPS / 2) inDip = false;

        // ---------- Turret: hold the aim angle ----------
        double dir = TURRET_POSITIVE_IS_LEFT ? 1 : -1;
        double turretDeg = dir * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        double lim = TURRET_LIMIT_DEG - TURRET_LIMIT_MARGIN_DEG;
        double err = Math.max(-lim, Math.min(lim, turretAimDeg)) - turretDeg;
        double cmd = Math.abs(err) < TURRET_DEADBAND_DEG ? 0 : Math.max(-TURRET_MAX_POWER, Math.min(TURRET_MAX_POWER, TURRET_KP * err));
        turret.setPower(dir * cmd);
    }

    void stopAll() {
        outtake.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
        gate.setPosition(GATE_BLOCK_POS);
    }
}
