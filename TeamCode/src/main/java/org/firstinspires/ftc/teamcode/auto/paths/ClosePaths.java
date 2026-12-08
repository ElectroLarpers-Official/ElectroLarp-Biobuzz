package org.firstinspires.ftc.teamcode.auto.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static org.electrolightsftc.pulse.electropathing.PulseRuntime.follower;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import org.electrolightsftc.pulse.lumen.Command;
import org.firstinspires.ftc.teamcode.util.Alliance;

public final class ClosePaths {
    private ClosePaths() {}

    private static final double MIRROR_LINE = 70.75;

    public static PoseFactory poses(Alliance a) {
        PoseFactory factory = PoseFactory.degrees();
        return a == Alliance.BLUE ? factory.mirrorX(MIRROR_LINE).mirrorY(MIRROR_LINE) : factory;
    }

    public static Pose startPose(Alliance a) {
        return new Poses(a).start;
    }

    public static Path preload(Alliance a) {
        Poses p = new Poses(a);
        return line(p.start, p.preloadEnd).constant(p.preloadEnd);
    }

    public static Path prepLoading(Alliance a) {
        Poses p = new Poses(a);
        return line(p.preloadEnd, p.prepLoadingEnd).linear(p.preloadEnd, p.prepLoadingEnd);
    }

    public static Path intakeLoading(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.prepLoadingEnd, p.path1Control1, p.pollenEndingPose)
                .heading(Interpolator.piecewise()
                        .until(0.232, Interpolator.constant(p.path1Segment1Heading))
                        .until(1, Interpolator.constant(p.path1Segment2Heading)));
    }

    public static Path goNearFlower(Alliance a, Command openFlower) {
        Poses p = new Poses(a);
        return follower().pathBuilder()
                .addPath(curve(p.pollenEndingPose, p.cpFlower, p.endPointFlower)
                        .heading(Interpolator.piecewise()
                                .until(0.169, Interpolator.linear(p.point2Segment1Start, p.point2Segment1End))
                                .until(1, Interpolator.tangent)))
                .addPoseCallback(p.flowerTrigger, openFlower, 1.0)
                .build();
    }

    public static Path approachFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.endPointFlower, p.flowerApproachCP, p.flowerShot).constant(p.point3);
    }

    public static Path finishFlower(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.flowerShot, p.flowerFinishCP, p.point3).constant(p.point3);
    }

    public static Path moveBackForShooting(Alliance a) {
        Poses p = new Poses(a);
        return line(p.point3, p.flowerShot).constant(p.point3);
    }

    public static Path park(Alliance a) {
        Poses p = new Poses(a);
        return curve(p.flowerShot, p.parkCP, p.point4).constant(p.parkCP.heading());
    }

    /*public static Path posecallbacktest(Alliance a, Command onReach) {
        Poses waypoints = new Poses(a);
        return withCallbacks(
                line(waypoints.start, waypoints.poseCallbackTestEnd).constant(waypoints.poseCallbackTestEnd),
                poseCallback(waypoints.poseCallbackTestTrigger, onReach, 2)
        );
    }*/
    /*public static Path posecallbacktest2(Alliance a, Command onReach) {
        Poses waypoints = new Poses(a);
        return withCallbacks(
                follower().pathBuilder().piecewiseCustom(waypoints.start)

                        .curveTo(waypoints.path1, waypoints.path1Control1, waypoints.path1Control2, waypoints.path1Control3)
                        .heading(Interpolator.piecewise()
                                .until(0.6096, Interpolator.tangent)
                                .until(1, Interpolator.constant(waypoints.path1End.heading())))

                        .lineTo(waypoints.point2)
                        .heading(Interpolator.piecewise()
                                .until(0.3865, Interpolator.linear(waypoints.point2Start.heading(),
                                        waypoints.point2Mid.heading()))
                                .until(1, Interpolator.constant(waypoints.point2.heading())))

                        .lineTo(waypoints.point3)
                        .constant(waypoints.point3.heading())

                        .done()
                        .toPath(),
                poseCallback(waypoints.poseCallbackTestTrigger, onReach, 2)
        );
    }*/

    private static final class Poses {
        final Pose start;
        final Pose preloadEnd;
        final Pose prepLoadingEnd;
        final Pose path1Control1;
        final Pose path1Segment1Heading;
        final Pose path1Segment2Heading;
        final Pose pollenEndingPose;
        final Pose cpFlower;
        final Pose flowerTrigger;
        final Pose point2Segment1Start;
        final Pose point2Segment1End;
        final Pose endPointFlower;
        final Pose flowerApproachCP;
        final Pose flowerShot;
        final Pose flowerFinishCP;
        final Pose point3;
        final Pose parkCP;
        final Pose point4;

        Poses(Alliance a) {
            PoseFactory f = poses(a);
            boolean red = a == Alliance.RED;

            start                = f.of(51.056, 6.558, 90);
            preloadEnd           = f.of(55, 26, 90);
            prepLoadingEnd       = f.of(37.668, 7.794, 180);

            path1Control1        = f.of(25.475, 11.001, 0);
            path1Segment1Heading = f.of(9.863, 8.4, 180);
            path1Segment2Heading = f.of(9.863, 8.4, 192);
            pollenEndingPose     = f.of(10, 7.8, -157);

            cpFlower             = f.of(26.669, 63.558, 0);
            flowerTrigger        = f.of(32.633, 94.595, 78);
            point2Segment1Start  = f.of(34.544, 104.06, 180);
            point2Segment1End    = f.of(34.544, 104.06, 90);
            endPointFlower       = f.of(31.544, 98, 78.96);

            flowerApproachCP     = red ? f.of(43.406, 103.009, 0)  : f.of(41.018, 102.0, 0);
            flowerShot           = red ? f.of(44.188, 119.661, 90) : f.of(43.424, 113.427, 90);
            flowerFinishCP       = red ? f.of(44.359, 123.302, 0)  : f.of(44.689, 119.436, 0);
            point3               = f.of(44, 127.5, 90);

            parkCP               = f.of(48.119, 104.606, 90);
            point4               = f.of(7.917, 122.961, 90);
        }
    }
}
