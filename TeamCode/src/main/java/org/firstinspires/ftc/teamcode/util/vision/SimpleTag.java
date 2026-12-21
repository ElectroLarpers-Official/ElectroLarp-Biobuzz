package org.firstinspires.ftc.teamcode.util.vision;

public class SimpleTag {
    public final int id;
    public final double[] corners; // px: x0, y0 ... x3, y3
    public final double x, y, side; // px

    public SimpleTag(int id, double[] corners) {
        this.id = id;
        this.corners = corners;
        double sumX = 0, sumY = 0, longest = 0;
        for (int i = 0; i < 4; i++) {
            int j = (i + 1) % 4;
            sumX += corners[2 * i];
            sumY += corners[2 * i + 1];
            longest = Math.max(longest, Math.hypot(corners[2 * j] - corners[2 * i], corners[2 * j + 1] - corners[2 * i + 1]));
        }
        x = sumX / 4;
        y = sumY / 4;
        side = longest;
    }
}
