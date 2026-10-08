
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayDeque;

// ============================================================
// INTAKE TRACKER
//
// Tracks up to four sensor positions.
//
// Blue  = NECTAR
// Yellow = POLLEN
// Uncertain color = UNKNOWN
//
// TODO: Finalize the mechanical layout before competition.
// ============================================================

public class IntakeTracker {

    // --------------------------------------------------------
    // GAME PIECE TYPES
    // --------------------------------------------------------

    public enum Type {
        EMPTY,
        NECTAR,
        POLLEN,
        UNKNOWN
    }

    // --------------------------------------------------------
    // CONFIGURATION PLACEHOLDERS
    // --------------------------------------------------------

    public static final int SENSOR_COUNT = 4;

    // TODO: Change this after deciding which sensor is at
    // the intake entrance. Index 0 corresponds to slot1.
    public static int ENTRY_SENSOR_INDEX = 0;

    // Distance thresholds in millimeters.
    public static double PRESENT_MM = 45.0;
    public static double CLEAR_MM = 60.0;

    // Starting RGB classification thresholds.
    // These MUST be tested with your actual game pieces.
    public static double BLUE_RATIO = 1.3;
    public static double YELLOW_RATIO = 1.3;

    // --------------------------------------------------------
    // HARDWARE
    // --------------------------------------------------------

    private final ColorSensor[] colors;
    private final DistanceSensor[] distances;

    // Current state of each sensor position.
    private final Type[] slots;

    // --------------------------------------------------------
    // COUNTERS AND LOGGING
    // --------------------------------------------------------

    private final ElapsedTime clock = new ElapsedTime();

    private final ArrayDeque<String> log = new ArrayDeque<>();

    // Lifetime totals recorded at the configured entry sensor.
    private int totalNectarIn = 0;
    private int totalPollenIn = 0;

    // Placeholder until connected to actual outtake logic.
    private int shotCount = 0;

    // --------------------------------------------------------
    // CONSTRUCTOR
    // --------------------------------------------------------

    public IntakeTracker(
            ColorSensor[] colors,
            DistanceSensor[] distances
    ) {
        if (colors.length != SENSOR_COUNT
                || distances.length != SENSOR_COUNT) {
            throw new IllegalArgumentException(
                    "IntakeTracker requires exactly four color "
                            + "sensors and four distance sensors."
            );
        }

        this.colors = colors;
        this.distances = distances;

        slots = new Type[SENSOR_COUNT];

        for (int i = 0; i < SENSOR_COUNT; i++) {
            slots[i] = Type.EMPTY;
        }
    }

    // --------------------------------------------------------
    // UPDATE SENSOR STATES
    // Call this repeatedly inside the active OpMode loop.
    // --------------------------------------------------------

    public void update() {

        for (int i = 0; i < SENSOR_COUNT; i++) {

            double distance = distances[i].getDistance(
                    DistanceUnit.MM
            );

            // Ignore invalid distance readings.
            if (Double.isNaN(distance)
                    || Double.isInfinite(distance)) {
                continue;
            }

            // A previously empty position now has an object.
            if (slots[i] == Type.EMPTY
                    && distance < PRESENT_MM) {

                int red = colors[i].red();
                int green = colors[i].green();
                int blue = colors[i].blue();

                Type detectedType = classifyColor(
                        red,
                        green,
                        blue
                );

                slots[i] = detectedType;

                // Count lifetime intake events only at the
                // configured entry sensor.
                //
                // TODO: This assumes each ball passes the
                // entry sensor once. Confirm this assumption
                // after the mechanical layout is finalized.
                if (i == ENTRY_SENSOR_INDEX) {

                    if (detectedType == Type.NECTAR) {
                        totalNectarIn++;

                    } else if (detectedType == Type.POLLEN) {
                        totalPollenIn++;
                    }
                }

                addLog(
                        "S" + (i + 1)
                                + " IN " + detectedType
                                + " (R" + red
                                + " G" + green
                                + " B" + blue + ")"
                );
            }

            // A previously occupied position is now clear.
            else if (slots[i] != Type.EMPTY
                    && distance > CLEAR_MM) {

                addLog(
                        "S" + (i + 1)
                                + " OUT " + slots[i]
                );

                slots[i] = Type.EMPTY;
            }
        }
    }

    // --------------------------------------------------------
    // COLOR CLASSIFICATION
    // --------------------------------------------------------

    private Type classifyColor(
            int red,
            int green,
            int blue
    ) {

        // Blue game piece: Nectar.
        if (blue > red * BLUE_RATIO
                && blue > green) {

            return Type.NECTAR;
        }

        // Yellow game piece: Pollen.
        if (red > blue * YELLOW_RATIO
                && green > blue * YELLOW_RATIO) {

            return Type.POLLEN;
        }

        // The color reading did not match either rule.
        return Type.UNKNOWN;
    }

    // --------------------------------------------------------
    // CURRENT INTAKE COUNTS
    // These count occupied sensor positions, not necessarily
    // unique physical balls.
    // --------------------------------------------------------

    public int nectarInIntake() {
        return count(Type.NECTAR);
    }

    public int pollenInIntake() {
        return count(Type.POLLEN);
    }

    public int unknownInIntake() {
        return count(Type.UNKNOWN);
    }

    public int totalInIntake() {
        return nectarInIntake()
                + pollenInIntake()
                + unknownInIntake();
    }

    private int count(Type type) {

        int count = 0;

        for (Type slot : slots) {
            if (slot == type) {
                count++;
            }
        }

        return count;
    }

    // --------------------------------------------------------
    // LIFETIME TOTALS
    // --------------------------------------------------------

    public int getTotalNectarIn() {
        return totalNectarIn;
    }

    public int getTotalPollenIn() {
        return totalPollenIn;
    }

    // --------------------------------------------------------
    // OUTTAKE TRACKING
    // --------------------------------------------------------

    /**
     * Placeholder for integration with the actual outtake.
     *
     * TODO: Call this once when the robot confirms a shot.
     * Do not call it repeatedly during the same firing event.
     */
    public void recordShot() {

        shotCount++;

        addLog("SHOT #" + shotCount);
    }

    public int getShotCount() {
        return shotCount;
    }

    // --------------------------------------------------------
    // EVENT LOG
    // --------------------------------------------------------

    private void addLog(String message) {

        log.addFirst(
                String.format(
                        "%.1fs %s",
                        clock.seconds(),
                        message
                )
        );

        // Keep the six most recent events.
        while (log.size() > 6) {
            log.removeLast();
        }
    }

    // --------------------------------------------------------
    // TELEMETRY
    // --------------------------------------------------------

    public void telemetry(
            org.firstinspires.ftc.robotcore.external.Telemetry telemetry
    ) {

        telemetry.addLine("===== INTAKE TRACKER =====");

        telemetry.addData(
                "Nectar positions",
                nectarInIntake()
        );

        telemetry.addData(
                "Pollen positions",
                pollenInIntake()
        );

        telemetry.addData(
                "Unknown positions",
                unknownInIntake()
        );

        telemetry.addData(
                "Occupied positions",
                totalInIntake() + "/" + SENSOR_COUNT
        );

        telemetry.addLine("--- LIFETIME TOTALS ---");

        telemetry.addData(
                "Nectar intake events",
                totalNectarIn
        );

        telemetry.addData(
                "Pollen intake events",
                totalPollenIn
        );

        telemetry.addData(
                "Shots recorded",
                shotCount
        );

        telemetry.addLine("--- SENSOR STATES ---");

        for (int i = 0; i < SENSOR_COUNT; i++) {

            telemetry.addData(
                    "Slot " + (i + 1),
                    slots[i]
            );
        }

        telemetry.addLine("--- RECENT EVENTS ---");

        for (String entry : log) {
            telemetry.addLine(entry);
        }
    }

    // --------------------------------------------------------
    // TEST OPMODE
    // --------------------------------------------------------

    @TeleOp(
            name = "IntakeTracker Test",
            group = "Test"
    )
    public static class IntakeTrackerTest
            extends LinearOpMode {

        @Override
        public void runOpMode() {

            // TODO: Verify these hardware configuration names.
            ColorSensor[] colors = {
                    hardwareMap.get(
                            ColorSensor.class, "slot1"
                    ),
                    hardwareMap.get(
                            ColorSensor.class, "slot2"
                    ),
                    hardwareMap.get(
                            ColorSensor.class, "slot3"
                    ),
                    hardwareMap.get(
                            ColorSensor.class, "slot4"
                    )
            };

            DistanceSensor[] distances = {
                    hardwareMap.get(
                            DistanceSensor.class, "slot1"
                    ),
                    hardwareMap.get(
                            DistanceSensor.class, "slot2"
                    ),
                    hardwareMap.get(
                            DistanceSensor.class, "slot3"
                    ),
                    hardwareMap.get(
                            DistanceSensor.class, "slot4"
                    )
            };

            IntakeTracker tracker = new IntakeTracker(
                    colors,
                    distances
            );

            boolean xPrev = false;

            telemetry.addLine("IntakeTracker initialized.");
            telemetry.addLine("Press PLAY to begin testing.");
            telemetry.update();

            waitForStart();

            while (opModeIsActive()) {

                tracker.update();

                // Temporary shot-counting test.
                // One increment per new X-button press.
                boolean xNow = gamepad1.x;

                if (xNow && !xPrev) {
                    tracker.recordShot();
                }

                xPrev = xNow;

                tracker.telemetry(telemetry);
                telemetry.update();
            }
        }
    }
}
