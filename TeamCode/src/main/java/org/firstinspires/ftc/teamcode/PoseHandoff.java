package org.firstinspires.ftc.teamcode;

/**
 * The auto's last field position, handed to the Match TeleOp (same app, so a static survives between OpModes).
 * Field frame of BiobuzzField: inches from the field centre, heading CCW from +x (Pedro minus PEDRO_CENTER).
 * The robot may not move between AUTO and TELEOP (G403), so the TeleOp can start from exactly here.
 */
final class PoseHandoff {
    private PoseHandoff() {}

    private static volatile double x, y, h;
    private static volatile boolean red;
    private static volatile long savedMs = 0;
    static final long MAX_AGE_MS = 60000;      // older than this = a different match / a restarted robot

    /** Call every loop of an auto with the Pedro pose (inches, radians). */
    static void savePedro(boolean redAlliance, double pedroX, double pedroY, double heading) {
        x = pedroX - BiobuzzField.PEDRO_CENTER; y = pedroY - BiobuzzField.PEDRO_CENTER; h = heading; red = redAlliance;
        savedMs = System.currentTimeMillis();
    }

    /** true if a fresh auto pose for this alliance is waiting (doesn't use it up). */
    static boolean available(boolean redAlliance) {
        return savedMs != 0 && System.currentTimeMillis() - savedMs <= MAX_AGE_MS && red == redAlliance;
    }

    /** {x, y, heading} if a fresh auto pose for this alliance exists, else null. */
    static double[] take(boolean redAlliance) {
        if (savedMs == 0 || System.currentTimeMillis() - savedMs > MAX_AGE_MS || red != redAlliance) return null;
        savedMs = 0;                            // use once
        return new double[]{x, y, h};
    }
}
