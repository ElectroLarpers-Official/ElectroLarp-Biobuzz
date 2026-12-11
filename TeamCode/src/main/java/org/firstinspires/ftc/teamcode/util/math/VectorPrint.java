package org.firstinspires.ftc.teamcode.util.math;

import com.pedropathing.math.Vector2D;

public final class VectorPrint {
    private VectorPrint() {}

    public static String print(Vector2D v) {
        return "x: " + v.x() + " y: " + v.y();
    }
}
