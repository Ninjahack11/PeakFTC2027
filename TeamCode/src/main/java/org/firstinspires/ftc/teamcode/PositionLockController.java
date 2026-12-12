package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;


/**
 * Copied from the Quickstart (control/PositionLockController.java).
 * Automatic Pedro position-hold controller for resisting defensive pushing.
 *
 * <p>This class does not look for wheel rotation. Wheel motion can be caused by belt flex, wheel
 * slip, or the hold controller itself. Pinpoint's measured pose and Pedro's measured velocity are
 * better evidence of whether the robot has moved. Once a pose is captured, Pedro continuously
 * compares the current Pinpoint pose to that target and commands the mecanum drivetrain back toward
 * it.
 *
 * <h2>Always-armed driver-priority rule</h2>
 * <p>Any translation or rotation command above the configured override thresholds immediately calls
 * {@link Follower#manual(DrivePowers)}. That switches Pedro out of hold mode in the same OpMode loop;
 * the driver never has to press a toggle button. When all drive inputs are released, the controller
 * automatically settles and holds the new position again.
 *
 * <h2>State sequence</h2>
 * <ul>
 *   <li>{@link State#MANUAL}: the driver is commanding the robot.</li>
 *   <li>{@link State#COASTING}: sticks were released; command zero and wait until Pinpoint confirms
 *       the robot has actually stopped.</li>
 *   <li>{@link State#HOLDING}: capture the stopped pose and let {@link Follower#hold(Pose)} resist
 *       displacement continuously.</li>
 * </ul>
 */
public final class PositionLockController {
    // From the Quickstart's RobotConfig (team values; verify on the finished drivetrain).
    static final double POSITION_LOCK_TRANSLATION_OVERRIDE = 0.05, POSITION_LOCK_ROTATION_OVERRIDE = 0.05;
    static final long POSITION_LOCK_STOP_CONFIRM_TIME_MS = 150;
    static final double POSITION_LOCK_MAX_SETTLE_LINEAR_SPEED = 0.5, POSITION_LOCK_MAX_SETTLE_ANGULAR_SPEED = 0.05;

    public enum State {
        MANUAL,
        COASTING,
        HOLDING
    }

    // Position Lock is always armed. MANUAL is the initial state so driver input works immediately.
    private State state = State.MANUAL;
    // Zero means the robot is moving. A nonzero value marks when a continuous stopped interval
    // began; any renewed motion resets it so a rolling pose can never become the hold target.
    private long stoppedSinceNanos;
    private Pose holdTarget;

    /**
     * Chooses manual, settling, or hold control for this OpMode loop.
     *
     * @param follower shared Pedro follower that owns localization and drivetrain control
     * @param manualPowers already field-transformed robot-relative drive request
     * @param translationInputMagnitude raw driver translation magnitude after dead-zone processing
     * @param rotationInputMagnitude absolute driver rotation request after dead-zone processing
     * @param nowNanos monotonic loop timestamp from {@link System#nanoTime()}
     */
    public void update(
            Follower follower,
            DrivePowers manualPowers,
            double translationInputMagnitude,
            double rotationInputMagnitude,
            long nowNanos) {

        boolean driverWantsControl =
                translationInputMagnitude >= POSITION_LOCK_TRANSLATION_OVERRIDE
                        || rotationInputMagnitude >= POSITION_LOCK_ROTATION_OVERRIDE;

        if (driverWantsControl) {
            // Driver input has absolute priority. follower.manual() cancels Pedro hold mode now.
            state = State.MANUAL;
            holdTarget = null;
            follower.manual(manualPowers);
            return;
        }

        if (state == State.MANUAL) {
            // Do not capture a target here. Belt tension, wheel inertia, and momentum can continue
            // moving the robot after the sticks reach center. Let that motion finish first.
            holdTarget = null;
            stoppedSinceNanos = 0L;
            state = State.COASTING;
            follower.manual(new DrivePowers(0.0, 0.0, 0.0));
            return;
        }

        if (state == State.COASTING) {
            follower.manual(new DrivePowers(0.0, 0.0, 0.0));

            Velocity velocity = follower.velocity();
            double linearSpeed = Math.hypot(velocity.vx, velocity.vy);
            double angularSpeed = Math.abs(velocity.omega);
            boolean nearlyStopped =
                    linearSpeed <= POSITION_LOCK_MAX_SETTLE_LINEAR_SPEED
                            && angularSpeed <= POSITION_LOCK_MAX_SETTLE_ANGULAR_SPEED;

            if (!nearlyStopped) {
                // Motion resumed, so the continuous stop-confirmation interval must start over.
                stoppedSinceNanos = 0L;
                return;
            }

            if (stoppedSinceNanos == 0L) {
                stoppedSinceNanos = nowNanos;
                return;
            }

            long stoppedMs = (nowNanos - stoppedSinceNanos) / 1_000_000L;
            if (stoppedMs >= POSITION_LOCK_STOP_CONFIRM_TIME_MS) {
                // Capture NOW, after the robot has stopped—not where the driver released the sticks.
                // Passing false selects the same unscaled hold behavior used by Pedro's Hold Test.
                holdTarget = follower.pose();
                follower.hold(holdTarget, false);
                state = State.HOLDING;
            }
            return;
        }

        // HOLDING needs no repeated hold() call. follower.update(), called by TeleOp every loop,
        // continually recalculates the correction toward the saved pose.
    }

    public State getState() {
        return state;
    }

    public Pose getHoldTarget() {
        return holdTarget;
    }
}
