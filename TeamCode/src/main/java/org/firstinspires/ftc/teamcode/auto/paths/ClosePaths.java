package org.firstinspires.ftc.teamcode.auto.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import org.electrolightsftc.pulse.lumen.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import org.electrolightsftc.pulse.electropathing.*;
import static org.electrolightsftc.pulse.electropathing.PiecewiseCustom.*;
import static org.electrolightsftc.pulse.electropathing.AutoPathRuntime.*;
import static org.electrolightsftc.pulse.electropathing.PulseRuntime.follower;
import static org.electrolightsftc.pulse.electropathing.PulseFollower.*;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterConstants;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
public final class ClosePaths {
    private ClosePaths() {}

    /** Moves both flower shots (the end of approachFlower and the last shot, the end of moveBackForShooting: they
     *  are the same point) along the flower curve toward point3 until the shot point's y has moved this far, inches
     *  (red side: y goes up). Negative = back toward the flower. 0 = the spot as far from the goal as preloadEnd.
     *  Read when the paths are built, so set it before INIT. */
    public static double FLOWER_SHOT_Y_SHIFT_IN = 5.0;

    private static final double MIRROR_LINE = 70.75;

    public static PoseFactory poses(Alliance a) {
        PoseFactory factory = PoseFactory.degrees();
        return a == Alliance.BLUE ? factory.mirrorX(MIRROR_LINE).mirrorY(MIRROR_LINE): factory;
    }

    public static Pose startPose(Alliance a) {
        return new Poses(a).start;
    }

    //Real Code:

    public static Path preload(Alliance a) {
        Poses waypoints = new Poses(a);
        return line(waypoints.start, waypoints.preloadEnd).constant(waypoints.preloadEnd);
    }

    public static Path prepLoading(Alliance a) {
        Poses waypoints = new Poses(a);
        return line(waypoints.preloadEnd, waypoints.prepLoadingEnd)
                .linear(waypoints.preloadEnd, waypoints.prepLoadingEnd);
    }

    public static Path intakeLoading(Alliance a){
        Poses waypoints = new Poses(a);
        return curve(waypoints.prepLoadingEnd, waypoints.path1Control1, waypoints.pollenEndingPose)
                .heading(Interpolator.piecewise()
                        .until(0.232, Interpolator.constant(waypoints.path1Segment1Heading))
                        .until(1, Interpolator.constant(waypoints.path1Segment2Heading)));
    }

    public static Path goNearFlower(Alliance a, Command openFlower) {
        Poses waypoints = new Poses(a);
        return follower().pathBuilder()
                .addPath(curve(waypoints.pollenEndingPose, waypoints.cpFlower, waypoints.endPointFlower)
                        .heading(Interpolator.piecewise()
                                .until(0.169, Interpolator.linear(waypoints.point2Segment1Start, waypoints.point2Segment1End))
                                .until(1, Interpolator.tangent)))
                .addPoseCallback(waypoints.flowerTrigger, openFlower, 1.0)
                .build();
    }

    public static Path approachFlower(Alliance a) {
        return flowerLeg(a, true);
    }

    public static Path finishFlower(Alliance a) {
        return flowerLeg(a, false);
    }

    public static Path moveBackForShooting(Alliance a) {
        Poses waypoints = new Poses(a);
        return line(waypoints.point3.toVector2D(), flowerShotPoint(waypoints))
                .constant(waypoints.point3);
    }


    // Where both flower shots happen: the point on the endPointFlower -> point3 curve
    // that is as far from the goal as preloadEnd is.
    private static Vector2D flowerShotPoint(Poses waypoints) {
        Path original = flowerCurve(waypoints);
        return original.curve.get(flowerShotT(waypoints, original));
    }

    private static Path flowerCurve(Poses waypoints) {
        return curve(waypoints.endPointFlower.toVector2D(),
                waypoints.point3Control1.toVector2D(),
                waypoints.point3.toVector2D());
    }

    // Binary search over the back half of the curve, where distance to the goal only grows.
    private static double flowerShotT(Poses waypoints, Path original) {
        double target = distanceToGoal(waypoints.red, waypoints.preloadEnd.toVector2D());
        double lo = 0.5, hi = 1.0;
        for (int i = 0; i < 40; i++) {
            double mid = (lo + hi) / 2;
            if (distanceToGoal(waypoints.red, original.curve.get(mid)) < target) lo = mid;
            else hi = mid;
        }
        double t = (lo + hi) / 2;
        double shift = FLOWER_SHOT_Y_SHIFT_IN;
        if (shift == 0.0 || Double.isNaN(shift)) return t;
        // y changes one way only along the curve, so search toward that end (never all the way: both legs need length).
        double y0 = original.curve.get(t).y();
        double end = shift > 0 ? 0.97 : 0.03;
        if (Math.abs(original.curve.get(end).y() - y0) <= Math.abs(shift)) return end;
        double near = t, far = end;
        for (int i = 0; i < 40; i++) {
            double mid = (near + far) / 2;
            if (Math.abs(original.curve.get(mid).y() - y0) < Math.abs(shift)) near = mid;
            else far = mid;
        }
        return (near + far) / 2;
    }

    // Same goal pick as ShooterCalc.goal(): far cell when y >= HIVE_SIDE_SPLIT_Y.
    private static double distanceToGoal(boolean red, Vector2D p) {
        boolean far = p.y() >= ShooterConstants.HIVE_SIDE_SPLIT_Y;
        return Math.hypot(ShooterConstants.hiveAimX(red, far) - p.x(),
                ShooterConstants.hiveAimY(red, far) - p.y());
    }


    private static Path flowerLeg(Alliance a, boolean approach) {
        Poses waypoints = new Poses(a);
        Vector2D start = waypoints.endPointFlower.toVector2D();
        Vector2D control = waypoints.point3Control1.toVector2D();
        Vector2D end = waypoints.point3.toVector2D();
        Path original = flowerCurve(waypoints);
        double t = flowerShotT(waypoints, original);
        Vector2D leftControl = start.times(1.0 - t).plus(control.times(t));
        Vector2D rightControl = control.times(1.0 - t).plus(end.times(t));
        Vector2D shotPoint = original.curve.get(t);
        Path leg = approach ? curve(start, leftControl, shotPoint) : curve(shotPoint, rightControl, end);
        return leg.constant(waypoints.point3);
    }

    public static Path park(Alliance a) {
        Poses waypoints = new Poses(a);
        return curve(flowerShotPoint(waypoints), waypoints.parkCP.toVector2D(), waypoints.point4.toVector2D())
                .constant(waypoints.parkCP.heading());
    }

    /*public static Path path1(Alliance a) {
        Poses waypoints = new Poses(a);

        return curve(waypoints.start, waypoints.path1Control1, waypoints.path1Control2, waypoints.path1Control3, waypoints.path1)
                .heading(Interpolator.piecewise()
                        .until(0.61, Interpolator.tangent)
                        .until(1, Interpolator.constant(waypoints.path1End)));
    }

    public static Path path2(Alliance a) {
        Poses   waypoints = new Poses(a);
        return line(waypoints.path1, waypoints.point2)
                .heading(Interpolator.piecewise()
                        .until(0.387, Interpolator.linear(waypoints.point2Start, waypoints.point2Mid))
                        .until(1, Interpolator.constant(waypoints.point2)));
    }

    public static Path path3(Alliance a) {
        Poses waypoints = new Poses(a);
        return line(waypoints.point2, waypoints.point3).constant(waypoints.point3);
    }

    public static Path path4(Alliance a) {
        Poses waypoints = new Poses(a);
        return line(waypoints.point3, waypoints.point4).constant(waypoints.point4);
    }

    public static Path path5(Alliance a) {
        Poses waypoints = new Poses(a);
        return line(waypoints.point4, waypoints.point5).constant(waypoints.point5);
    }

    public static Path path6(Alliance a) {
        Poses waypoints = new Poses(a);
        return line(waypoints.point5, waypoints.point6).constant(waypoints.point6);
    }
    //pose callback incase others were curious
    /*public static Path posecallbacktest(Alliance a, Command onReach) {
        Poses waypoints = new Poses(a);
        return withCallbacks(
                line(waypoints.start, waypoints.poseCallbackTestEnd).constant(waypoints.poseCallbackTestEnd),
                poseCallback(waypoints.poseCallbackTestTrigger, onReach, 2)
        );
    }*/
    /*public static Path posecallbacktest2(Alliance a, Command onReach) {
        Poses waypoints = new Poses(a);
        return Piece
    }*/
    /*
    public static Path posecallbacktest2(Alliance a, Command onReach) {
        Poses waypoints = new Poses(a);
        return withCallbacks(
                follower().pathBuilder().piecewiseCustom(waypoints.start)


                        .curveTo(waypoints.path1, waypoints.path1Control1, waypoints.path1Control2, waypoints.path1Control3)
                        .heading(Interpolator.piecewise()
                                .until(0.61, Interpolator.tangent)
                                .until(1, Interpolator.constant(waypoints.path1End.heading())))


                        .lineTo(waypoints.point2)
                        .heading(Interpolator.piecewise()
                                .until(0.387, Interpolator.linear(waypoints.point2Start.heading(),
                                        waypoints.point2Mid.heading()))
                                .until(1, Interpolator.constant(waypoints.point2.heading())))


                        .lineTo(waypoints.point3)
                        .constant(waypoints.point3.heading())

                        .done()
                        .toPath(),
                poseCallback(waypoints.poseCallbackTestTrigger, onReach, 2)
        );
    }
    /*
     */
    private static final class Poses {
        final boolean red;

        final Pose preloadEnd;
        final Pose prepLoadingEnd;
        final Pose start;
        final Pose pollenEndingPose;
        final Pose path1Control1;
        final Pose path1Segment1Heading;
        final Pose path1Segment2Heading;
        final Pose endPointFlower;
        final Pose cpFlower;
        final Pose flowerTrigger;
        final Pose point2Segment1Start;
        final Pose point2Segment1End;
        final Pose point3;
        final Pose point3Control1;
        final Pose point4;

        final Pose parkCP;

        Poses(Alliance a) {
            red = a == Alliance.RED;
            PoseFactory poseFactory = poses(a);


            preloadEnd = poseFactory.of(55, 26, 90);
            prepLoadingEnd = poseFactory.of(37.668, 7.794, 180);

            start = poseFactory.of(51.056, 6.558, 90);
            pollenEndingPose = poseFactory.of(10, 7.8, -157);
            path1Control1 = poseFactory.of(25.475, 11.001, 0);
            path1Segment1Heading = poseFactory.of(9.863, 8.4, 180);
            path1Segment2Heading = poseFactory.of(9.863, 8.4, 192);
            endPointFlower = poseFactory.of(31.544, 98, 78.96);
            cpFlower = poseFactory.of(26.669, 63.558, 0);
            flowerTrigger = poseFactory.of(32.633, 94.595, 78);
            point2Segment1Start = poseFactory.of(34.544, 104.06, 180);
            point2Segment1End = poseFactory.of(34.544, 104.06, 90);
            point3 = poseFactory.of(44, 127.5, 90);
            point3Control1 = poseFactory.of(46, 104.104, 0);
            point4 = poseFactory.of(7.917, 122.961, 90);
            parkCP = poseFactory.of(48.119,104.606,90);



        }
    }
}
