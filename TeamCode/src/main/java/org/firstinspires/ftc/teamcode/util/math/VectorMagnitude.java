package org.firstinspires.ftc.teamcode.util.math;

import com.pedropathing.math.Vector2D;

public final class VectorMagnitude {
    private VectorMagnitude() {}

    public static double magnitude(Vector2D v) {
        return Math.sqrt(v.x() * v.x() + v.y() * v.y());
    }
}
