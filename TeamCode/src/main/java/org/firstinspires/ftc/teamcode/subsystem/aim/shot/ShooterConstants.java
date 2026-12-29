package org.firstinspires.ftc.teamcode.subsystem.aim.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class ShooterConstants {
    public static double HIVE_RED_TOP_X = 59.25, HIVE_RED_TOP_Y = 86.5;
    public static double HIVE_RED_BOTTOM_X = 59.25, HIVE_RED_BOTTOM_Y = 57.5;
    public static double HIVE_BLUE_TOP_X = 84.75, HIVE_BLUE_TOP_Y = 86.5;
    public static double HIVE_BLUE_BOTTOM_X = 84.75, HIVE_BLUE_BOTTOM_Y = 57.5;

    public static boolean USE_MAP_AIM_POINTS = true;
    public static double MAP_RED_TOP_X = 57.67, MAP_RED_TOP_Y = 88;
    public static double MAP_RED_BOTTOM_X = 57.67, MAP_RED_BOTTOM_Y = 56;
    public static double MAP_BLUE_TOP_X = 83.83, MAP_BLUE_TOP_Y = 88;
    public static double MAP_BLUE_BOTTOM_X = 83.83, MAP_BLUE_BOTTOM_Y = 56;

    public static Pose hiveAimPoint(boolean red, boolean far) {
        if (USE_MAP_AIM_POINTS) {
            if (red) return far ? new Pose(MAP_RED_TOP_X, MAP_RED_TOP_Y) : new Pose(MAP_RED_BOTTOM_X, MAP_RED_BOTTOM_Y);
            return far ? new Pose(MAP_BLUE_TOP_X, MAP_BLUE_TOP_Y) : new Pose(MAP_BLUE_BOTTOM_X, MAP_BLUE_BOTTOM_Y);
        }
        if (red) return far ? new Pose(HIVE_RED_TOP_X, HIVE_RED_TOP_Y) : new Pose(HIVE_RED_BOTTOM_X, HIVE_RED_BOTTOM_Y);
        return far ? new Pose(HIVE_BLUE_TOP_X, HIVE_BLUE_TOP_Y) : new Pose(HIVE_BLUE_BOTTOM_X, HIVE_BLUE_BOTTOM_Y);
    }

    public static double hiveAimX(boolean red, boolean far) {
        if (USE_MAP_AIM_POINTS) return red ? (far ? MAP_RED_TOP_X : MAP_RED_BOTTOM_X) : (far ? MAP_BLUE_TOP_X : MAP_BLUE_BOTTOM_X);
        return red ? (far ? HIVE_RED_TOP_X : HIVE_RED_BOTTOM_X) : (far ? HIVE_BLUE_TOP_X : HIVE_BLUE_BOTTOM_X);
    }
    public static double hiveAimY(boolean red, boolean far) {
        if (USE_MAP_AIM_POINTS) return red ? (far ? MAP_RED_TOP_Y : MAP_RED_BOTTOM_Y) : (far ? MAP_BLUE_TOP_Y : MAP_BLUE_BOTTOM_Y);
        return red ? (far ? HIVE_RED_TOP_Y : HIVE_RED_BOTTOM_Y) : (far ? HIVE_BLUE_TOP_Y : HIVE_BLUE_BOTTOM_Y);
    }

    public static double HIVE_SIDE_SPLIT_Y = 72.0;
    public static double HIVE_SIDE_HYSTERESIS = 3.0;

    public static boolean UNDER_HIVE_HOLD = true;
    public static double UNDER_HIVE_X_MIN = 47.27, UNDER_HIVE_X_MAX = 96.73;
    public static double UNDER_HIVE_Y_MIN = 46.7, UNDER_HIVE_Y_MAX = 97.3;
    public static double UNDER_HIVE_RPM = 3300;
    public static double UNDER_HIVE_LAUNCH_DEG = 72;
    // TeleOp only: under the HIVE the turret stays at the angle it was aimed at on the way in. The aim point is
    // inside the box, so tracking it there swung the turret through up to half a turn as the robot went past.
    public static boolean UNDER_HIVE_TURRET_HOLD = true;
    // TeleOp only, since 2026-12-21, and it wins over the hold above: under the HIVE the turret moves, unhurried,
    // to the angle it will need at the spot where the robot is heading out, so it does not snap round on the way
    // out. It aims to be there after UNDER_HIVE_EXIT_ARRIVE_SHARE of the time left under the HIVE. Slower than
    // UNDER_HIVE_EXIT_MIN_SPEED_IN_S the way out is unknown: it keeps the last one and takes
    // UNDER_HIVE_EXIT_STILL_SEC over any change. false = the hold above.
    public static boolean UNDER_HIVE_TURRET_EXIT_AIM = true;
    public static double UNDER_HIVE_EXIT_MIN_SPEED_IN_S = 8;
    public static double UNDER_HIVE_EXIT_ARRIVE_SHARE = 0.7;
    public static double UNDER_HIVE_EXIT_MIN_SLEW_DEG_S = 30;
    public static double UNDER_HIVE_EXIT_STILL_SEC = 0.4;

    public static boolean underHive(double x, double y) {
        return UNDER_HIVE_HOLD && x >= UNDER_HIVE_X_MIN && x <= UNDER_HIVE_X_MAX
                && y >= UNDER_HIVE_Y_MIN && y <= UNDER_HIVE_Y_MAX;
    }

    public static double PASS_THROUGH_POINT_RADIUS = 0;

}
