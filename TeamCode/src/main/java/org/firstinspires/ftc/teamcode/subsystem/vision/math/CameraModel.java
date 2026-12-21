package org.firstinspires.ftc.teamcode.subsystem.vision.math;

import org.firstinspires.ftc.teamcode.subsystem.vision.Arducam;

public class CameraModel {
    public static final int X = 0, Y = 1, HEADING = 2, ANGLE = 3, LOG_FOCAL = 4, BEND_ADD = 5, TILT_ADD = 6, SIZE = 7;

    public boolean flipped = false;

    public double lensX, lensY;
    private double cosHeading, sinHeading, cosTilt, sinTilt, cosRoll, sinRoll, focal, bend;

    public void set(double[] p) {
        cosHeading = Math.cos(p[HEADING]);
        sinHeading = Math.sin(p[HEADING]);
        double tilt = Math.toRadians(Arducam.TILT) + p[TILT_ADD];
        cosTilt = Math.cos(tilt);
        sinTilt = Math.sin(tilt);
        double roll = Math.toRadians(Arducam.ROLL) + (flipped ? Math.PI : 0);
        cosRoll = Math.cos(roll);
        sinRoll = Math.sin(roll);
        focal = Arducam.FOCAL * Math.exp(p[LOG_FOCAL]);
        bend = Arducam.BEND + p[BEND_ADD];
        lensX = p[X] + Arducam.FORWARD * cosHeading - Arducam.LEFT * sinHeading;
        lensY = p[Y] + Arducam.FORWARD * sinHeading + Arducam.LEFT * cosHeading;
    }

    public boolean project(double[] point, double[] out, int at) {
        double dx = point[0] - lensX;
        double dy = point[1] - lensY;
        double up = point[2] - Arducam.HEIGHT;
        double forward = dx * cosHeading + dy * sinHeading;
        double right = dy * cosHeading - dx * sinHeading;
        double depth = up * sinTilt - forward * cosTilt;
        double down = -(up * cosTilt + forward * sinTilt);

        double off = Math.hypot(right, down);
        double angle = Math.atan2(off, depth);
        double scale = off < 1e-9 ? 0 : focal * angle * (1 + bend * angle * angle) / off;
        double x = right * scale;
        double y = down * scale;
        out[at] = Arducam.WIDTH / 2.0 + x * cosRoll + y * sinRoll;
        out[at + 1] = Arducam.HEIGHT_PX / 2.0 - x * sinRoll + y * cosRoll;
        return angle < 1.5;
    }

    public void ray(double px, double py, double[] out) {
        double a = px - Arducam.WIDTH / 2.0;
        double b = py - Arducam.HEIGHT_PX / 2.0;
        double x = a * cosRoll - b * sinRoll;
        double y = a * sinRoll + b * cosRoll;
        double radius = Math.hypot(x, y);
        double angle = radius / focal;
        for (int i = 0; i < 6; i++) angle = radius / focal / (1 + bend * angle * angle);
        double s = radius < 1e-9 ? 0 : Math.sin(angle) / radius;
        double depth = Math.cos(angle);
        double down = y * s;
        out[0] = -depth * cosTilt - down * sinTilt;
        out[1] = x * s;
        out[2] = depth * sinTilt - down * cosTilt;
    }
}
