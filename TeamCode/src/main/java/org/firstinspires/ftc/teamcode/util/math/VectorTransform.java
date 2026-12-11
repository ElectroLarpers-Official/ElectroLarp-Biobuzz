package org.firstinspires.ftc.teamcode.util.math;

import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

public final class VectorTransform {
    private VectorTransform() {}

    public static Vector2D transform(Vector2D v, Matrix matrix) {
        double[] col = {v.x(), v.y()};
        double[] multiply = new double[2];
        for (int i = 0; i < 2; i++) {
            double dpSum = 0;
            for (int k = 0; k < 2; k++) {
                double a = matrix.get(i, k);
                if (!(a == 0 || col[k] == 0)) {
                    dpSum += a * col[k];
                }
            }
            multiply[i] = dpSum;
        }
        return Vector2D.polar(multiply[0], multiply[1]);
    }
}
