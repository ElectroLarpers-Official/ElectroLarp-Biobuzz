package org.firstinspires.ftc.teamcode.subsystem.vision.math;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.subsystem.model.CameraModel;
import org.firstinspires.ftc.teamcode.subsystem.vision.Arducam;
import org.firstinspires.ftc.teamcode.subsystem.vision.Hive;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
public class HiveView {
    public static double READABLE_PX = 18; // short side of a tag
    public static double EDGE_PX = 8;
    public static double AREA_MARGIN = 60; // px

    private final CameraModel camera;
    private final double[] point = new double[3];
    private final double[] corners = new double[8];

    public HiveView(CameraModel camera) {
        this.camera = camera;
    }

    public int readable(Alliance alliance, Hive.Cell up, double[] p) {
        camera.set(p);
        double cos = Math.cos(Hive.angleOf(up));
        double sin = Math.sin(Hive.angleOf(up));
        int count = 0;
        for (Hive.Cell cell : Hive.Cell.values()) {
            if (!Hive.ribsClear(cell, camera.lensY, Arducam.HEIGHT, cos, sin)) continue;
            for (int i = 0; i < Hive.TAGS; i++) {
                if (tag(alliance, cell, i, cos, sin) && inside(EDGE_PX) && shortSide() >= READABLE_PX) count++;
            }
        }
        return count;
    }

    public double[] area(Alliance alliance, double[] p) {
        camera.set(p);
        double left = Arducam.WIDTH, top = Arducam.HEIGHT_PX, right = 0, bottom = 0;
        boolean any = false;
        for (int s = -2; s <= 2; s++) {
            double cos = Math.cos(Hive.REST * s / 2);
            double sin = Math.sin(Hive.REST * s / 2);
            for (Hive.Cell cell : Hive.Cell.values()) {
                for (int i = 0; i < Hive.TAGS; i++) {
                    if (!tag(alliance, cell, i, cos, sin) || !inside(-AREA_MARGIN)) continue;
                    any = true;
                    for (int c = 0; c < 8; c += 2) {
                        left = Math.min(left, corners[c]);
                        right = Math.max(right, corners[c]);
                        top = Math.min(top, corners[c + 1]);
                        bottom = Math.max(bottom, corners[c + 1]);
                    }
                }
            }
        }
        if (!any) return null;
        left = Math.max(0, left - AREA_MARGIN);
        top = Math.max(0, top - AREA_MARGIN);
        right = Math.min(Arducam.WIDTH, right + AREA_MARGIN);
        bottom = Math.min(Arducam.HEIGHT_PX, bottom + AREA_MARGIN);
        return right - left < 32 || bottom - top < 32 ? null : new double[]{left, top, right - left, bottom - top};
    }

    private boolean tag(Alliance alliance, Hive.Cell cell, int index, double cos, double sin) {
        boolean front = true;
        for (int c = 0; c < 4; c++) {
            Hive.corner(alliance, cell, index, c, cos, sin, point);
            front &= camera.project(point, corners, 2 * c);
        }
        return front;
    }

    private boolean inside(double margin) {
        for (int c = 0; c < 8; c += 2) {
            if (corners[c] < margin || corners[c] > Arducam.WIDTH - margin) return false;
            if (corners[c + 1] < margin || corners[c + 1] > Arducam.HEIGHT_PX - margin) return false;
        }
        return true;
    }

    private double shortSide() {
        double area = 0, longest = 1e-6;
        for (int c = 0; c < 4; c++) {
            int j = (c + 1) % 4;
            area += corners[2 * j] * corners[2 * c + 1] - corners[2 * c] * corners[2 * j + 1];
            longest = Math.max(longest, Math.hypot(corners[2 * j] - corners[2 * c], corners[2 * j + 1] - corners[2 * c + 1]));
        }
        return area / 2 / longest;
    }
}
