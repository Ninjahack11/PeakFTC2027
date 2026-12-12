package org.firstinspires.ftc.teamcode;

/**
 * BIOBUZZ field geometry, in INCHES, in the FIELD frame:
 *   origin = field centre on the tiles, +x toward the BLUE alliance wall, +y away from the audience, +z up,
 *   heading = counter-clockwise from +x.   (Pedro Pathing coordinates: pedroX = x + PEDRO_CENTER, same for y.)
 *
 * Sources: the SDK 12 BIOBUZZ tag library (AprilTagGameDatabase.getBioBuzzTagLibrary(): each 4-tag cluster sits
 * 7.19 in inside the CELL lip on the CELL floor, tags at -6.5, -2.75, 2.75, 6.5 in across) and the measured HIVE
 * geometry (LILRINO71/biobuzz-shot-sim data/field.json: arm pivot 43.95 in up, arm tilted 30 deg, red HIVE at
 * x = -12.75, blue at +12.75; match start: RED's audience CELL up, BLUE's far CELL up).
 *
 * The tags are stuck to the CELL floors, so they MOVE when a HIVE tips: every position here depends on the HIVE's
 * state. A HIVE's state ("sigma") is the side (-1 audience, +1 far) of its UP cell.
 */
final class BiobuzzField {
    private BiobuzzField() {}

    /** Field centre in Pedro / visualizer coordinates: the autos' paths were drawn on its 141.5 in field. */
    static final double PEDRO_CENTER = 141.5 / 2;
    static final double PIVOT_Z = 43.95, SA = 0.5, CA = Math.sqrt(3) / 2;
    static final double HIVE_X_RED = -12.75, HIVE_X_BLUE = 12.75;
    static final double A_OUT = 21.46, B0 = -1.3625;
    static final double TAG_A = A_OUT - 7.19;          // tags: 7.19 in inside the lip, along the floor
    static final double TAG_B = B0 - 0.06;             // on the floor (cluster plane z -5.62 from the mouth centre)
    static final double[] TAG_W = {-6.5, -2.75, 2.75, 6.5};
    static final double MOUTH_U = 16.49, MOUTH_Z = 58.31;   // up-CELL mouth centre
    static final int RED_START_SIGMA = -1, BLUE_START_SIGMA = +1;
    /** Height between a raised cluster (~49.9 in) and a lowered one (~35.6 in). */
    static final double UP_DOWN_SPLIT_Z = (tagZ(true) + tagZ(false)) / 2;

    /** First tag id of each cluster and which HIVE / side it is on. */
    static boolean isRedHive(int id) { return id >= 30 && id <= 37; }
    static boolean isTag(int id) { return id >= 30 && id <= 45; }
    /** -1 = the audience-side CELL, +1 = the far-side CELL. */
    static int sideOf(int id) { return (id >= 34 && id <= 41) ? -1 : +1; }
    static int clusterOf(int id) { return (id - 30) / 4; }           // 0: 30-33, 1: 34-37, 2: 38-41, 3: 42-45
    static int memberOf(int id) { return (id - 30) % 4; }
    static double hiveX(boolean red) { return red ? HIVE_X_RED : HIVE_X_BLUE; }

    static double tagZ(boolean cellUp) {
        double a = cellUp ? TAG_A : -TAG_A;
        return PIVOT_Z + a * SA + TAG_B * CA;
    }

    /**
     * Field position {x, y, z} of a tag, given its HIVE's state (sigma) and the left/right order of the tags
     * (wSign = +1 or -1; the robot works it out, see FieldLocalizer).
     */
    static double[] tagPos(int id, int sigma, int wSign) {
        int side = sideOf(id);
        boolean up = side == sigma;
        double a = up ? TAG_A : -TAG_A;
        double u = a * CA - TAG_B * SA;              // along the HIVE's sigma direction
        double w = wSign * TAG_W[memberOf(id)];
        // Tags of a CELL facing -y read across in the opposite world-x direction to a CELL facing +y (the field
        // is 180-degree symmetric), so w is measured in the CELL's own frame and mirrored for +y CELLs.
        double x = hiveX(isRedHive(id)) + (side < 0 ? w : -w);
        return new double[]{x, sigma * u, PIVOT_Z + a * SA + TAG_B * CA};
    }

    /** Mouth centre {x, y, z} of the UP cell of a HIVE in state sigma, and its outward direction is (0, sigma). */
    static double[] mouth(boolean redHive, int sigma) {
        return new double[]{hiveX(redHive), sigma * MOUTH_U, MOUTH_Z};
    }

    /**
     * Distance and signed side angle from a shooter exit at (x, y) to the UP cell of a HIVE, in CellShot's terms:
     * {distance in, side deg}. Side + = the robot is to the CELL's left as you look out of it... measured in the
     * frame where the CELL faces -y (CellShot's frame). Returns null if the robot is behind the CELL's face.
     */
    static double[] shotGeometry(boolean redHive, int sigma, double x, double y) {
        double[] m = mouth(redHive, sigma);
        return shotGeometry(sigma, m[0], m[1], x, y);
    }

    /** Same, to an up-CELL mouth centre at field (mx, my): where the camera sees it, which can differ a little. */
    static double[] shotGeometry(int sigma, double mx, double my, double x, double y) {
        // rotate the world so the CELL faces -y: identity for sigma = -1, 180 deg for sigma = +1
        double rx = (x - mx) * -sigma, ry = (y - my) * -sigma;
        if (ry >= -3) return null;                          // beside or behind the mouth
        return new double[]{Math.hypot(rx, ry), Math.toDegrees(Math.atan2(rx, -ry))};
    }

    static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}
