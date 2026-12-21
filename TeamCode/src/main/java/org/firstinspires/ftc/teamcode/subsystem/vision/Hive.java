package org.firstinspires.ftc.teamcode.subsystem.vision;

import org.firstinspires.ftc.teamcode.util.Alliance;

public final class Hive {
    private Hive() {}

    public enum Cell {
        AUDIENCE, FAR;

        public Cell other() { return this == AUDIENCE ? FAR : AUDIENCE; }
    }

    public static final double REST = Math.toRadians(30); // + = audience CELL up
    public static final double RED_X = 59.26, BLUE_X = 84.76, CENTER_Y = 72; // in
    public static final double PIVOT_Z = 43.95; // in
    public static final double ARM = 14.02; // in, pivot to tag row
    public static final double DROP = 1.5; // in, pivot to tag face
    public static final double HALF_TAG = 1.625; // in
    public static final int TAGS = 4;
    private static final double[] SPACING = {-6.5, -2.75, 2.75, 6.5}; // in

    private static final double WHITE = 0.35; // in, border the decoder needs
    private static final double RIB_HEIGHT = 1.47; // in, above the tag face
    private static final double INNER_RIB = 11.44, OUTER_RIB = 19.45; // in from pivot

    public static final double[] RIBS = {9.44, 11.44, 19.45, 21.46}; // in from pivot, both faces of each rib
    public static final double[][] RIB_SHAPE = { // in: across, below the pivot
            {-10.5, 0.47}, {-9.47, 1.8}, {0, 2.97}, {9.47, 1.8}, {10.5, 0.47}, {10.3, -6.55}, {0, -13.07}, {-10.3, -6.55}};

    public static int firstId(Alliance alliance, Cell cell) {
        if (alliance == Alliance.RED) return cell == Cell.FAR ? 30 : 34;
        return cell == Cell.AUDIENCE ? 38 : 42;
    }

    public static Cell cellOf(Alliance alliance, int id) {
        for (Cell cell : Cell.values()) {
            int first = firstId(alliance, cell);
            if (id >= first && id < first + TAGS) return cell;
        }
        return null;
    }

    public static double pivotX(Alliance alliance) { return alliance == Alliance.RED ? RED_X : BLUE_X; }

    public static double angleOf(Cell up) { return up == Cell.AUDIENCE ? REST : -REST; }

    public static Cell startUp(Alliance alliance) { return alliance == Alliance.RED ? Cell.AUDIENCE : Cell.FAR; }

    public static void corner(Alliance alliance, Cell cell, int index, int corner, double cos, double sin, double[] out) {
        double right = corner == 1 || corner == 2 ? HALF_TAG : -HALF_TAG;
        double up = corner >= 2 ? HALF_TAG : -HALF_TAG;
        int side = cell == Cell.AUDIENCE ? 1 : -1;
        point(alliance, side * (ARM + up), side * (SPACING[index] + right), DROP, cos, sin, out);
    }

    public static void point(Alliance alliance, double along, double across, double below, double cos, double sin, double[] out) {
        out[0] = pivotX(alliance) + across;
        out[1] = CENTER_Y - (along * cos + below * sin);
        out[2] = PIVOT_Z + along * sin - below * cos;
    }

    public static boolean ribsClear(Cell cell, double cameraY, double cameraZ, double cos, double sin) {
        int side = cell == Cell.AUDIENCE ? 1 : -1;
        double toAudience = CENTER_Y - cameraY;
        double up = cameraZ - PIVOT_Z;
        double along = side * (toAudience * cos + up * sin) - ARM;
        double below = toAudience * sin - up * cos - DROP;
        if (below <= 0) return false;
        double lean = along / below * RIB_HEIGHT;
        return ARM - HALF_TAG - WHITE + lean > INNER_RIB && ARM + HALF_TAG + WHITE + lean < OUTER_RIB;
    }
}
