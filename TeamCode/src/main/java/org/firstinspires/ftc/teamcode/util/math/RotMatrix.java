package org.firstinspires.ftc.teamcode.util.math;

import com.pedropathing.math.Matrix;

public final class RotMatrix {
    private RotMatrix() {}

    public static Matrix rotMatrix(double angle) {
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        double[][] vals = new double[][] {
                {cos, -sin},
                {-sin, cos}
        };
        return new Matrix(vals);
    }
}
