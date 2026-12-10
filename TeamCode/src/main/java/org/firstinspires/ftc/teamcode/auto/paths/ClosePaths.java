package org.firstinspires.ftc.teamcode.auto.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static org.electrolightsftc.pulse.electropathing.PulseRuntime.follower;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import org.electrolightsftc.pulse.electropathing.smart.SmartOptions;
import org.electrolightsftc.pulse.electropathing.smart.SmartPaths;
import org.electrolightsftc.pulse.lumen.Command;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
public final class ClosePaths {
    private ClosePaths() {}

    /** Smart legs: stuck this close to the end counts as arrived, inches. Preload: the turret still tracks
     *  the HIVE then, so shooting a little short is fine. */
    public static double PRELOAD_ARRIVE_IN = 8.0;
    /** Intake: the end presses the audience wall, so stopping a few inches short is normal. */
    public static double INTAKE_ARRIVE_IN = 6.0;
    /** goNearFlower: stuck this close to approachFlowerEndpoint, go straight on to approachFlower (it joins from here). */
    public static double FLOWER_RUN_ARRIVE_IN = 16.0;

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
        return SmartPaths.smart(line(p.start, p.preloadEnd).constant(p.preloadEnd),
                SmartOptions.planB(preloadB(p)).arriveWithin(PRELOAD_ARRIVE_IN).name("preload"));
    }

    public static Path prepLoading(Alliance a) {
        Poses p = new Poses(a);
        return SmartPaths.smart(line(p.preloadEnd, p.prepLoadingEnd).linear(p.preloadEnd, p.prepLoadingEnd),
                SmartOptions.planB(prepLoadingB(p)).name("prepLoading"));
    }

    public static Path intakeLoading(Alliance a) {
        Poses p = new Poses(a);
        return SmartPaths.smart(curve(p.prepLoadingEnd, p.path1Control1, p.pollenEndingPose)
                .heading(Interpolator.piecewise()
                        .until(0.232, Interpolator.constant(p.path1Segment1Heading))
                        .until(1, Interpolator.constant(p.path1Segment2Heading))),
                SmartOptions.planB(intakeLoadingB(p)).arriveWithin(INTAKE_ARRIVE_IN).name("intakeLoading"));
    }

    public static Path goNearFlower(Alliance a, Command openFlower) {
        Poses p = new Poses(a);
        return follower().pathBuilder()
                .addPath(curve(p.pollenEndingPose, p.cpFlower, p.approachFlowerEndpoint)
                        .heading(Interpolator.piecewise()
                                .until(0.169, Interpolator.linear(p.point2Segment1Start, p.point2Segment1End))
                                .until(1, Interpolator.tangent)))
                .addPoseCallback(p.flowerTrigger, openFlower, 2.5)
                .smart(SmartOptions.planB(goNearFlowerB(p)).arriveWithin(FLOWER_RUN_ARRIVE_IN)
                        .name("goNearFlower"))
                .build();
    }

    /**
     * goNearFlower for a route agreed with the partner before the match (Close's INIT toggles).
     * skipCorner: start from preloadEnd (no corner Pollen) and take the inner lane. laneB: from the corner,
     * take the inner lane by the HIVE instead of the wall-side lane. Call only with at least one true.
     * No pose callback: Close puts the flower down right before this leg. No plan B (it already is one);
     * a stuck run backs up, retries once, then approachFlower carries on from where it stopped.
     */
    public static Path goNearFlower(Alliance a, boolean skipCorner, boolean laneB) {
        Poses p = new Poses(a);
        Path toLane = skipCorner
                ? curve(p.preloadEnd, p.skipCornerControl, p.laneBStart)
                        .constant(p.preloadEnd)
                : curve(p.pollenEndingPose, p.laneBEntryControl, p.laneBStart)
                        .linear(p.point2Segment1Start, p.point2Segment1End);
        return SmartPaths.smart(path(toLane, laneB(p)),
                SmartOptions.defaults().arriveWithin(FLOWER_RUN_ARRIVE_IN).name(skipCorner ? "skipCorner" : "laneB"));
    }

    public static Path approachFlower(Alliance a) {
        Poses p = new Poses(a);
        return SmartPaths.smart(curve(p.approachFlowerEndpoint, p.flowerApproachCP, p.flowerShot).constant(p.flowerEndPoint),
                SmartOptions.planB(approachFlowerB(p)).name("approachFlower"));
    }

    public static Path finishFlower(Alliance a) {
        Poses p = new Poses(a);
        return SmartPaths.smart(curve(p.flowerShot, p.flowerFinishCP, p.flowerEndPoint).constant(p.flowerEndPoint),
                SmartOptions.planB(finishFlowerB(p)).name("finishFlower"));
    }

    public static Path moveBackForShooting(Alliance a) {
        Poses p = new Poses(a);
        return SmartPaths.smart(line(p.flowerEndPoint, p.flowerShot).constant(p.flowerEndPoint),
                SmartOptions.planB(moveBackB(p)).name("moveBackForShooting"));
    }

    public static Path park(Alliance a) {
        Poses p = new Poses(a);
        return SmartPaths.smart(curve(p.flowerShot, p.parkCP, p.point4).constant(p.parkCP.heading()),
                SmartOptions.planB(parkB(p)).name("park"));
    }

    // ---- Plan B paths -------------------------------------------------------------------------------
    // A plan B runs only when its leg stays stuck after one back-up-and-retry. The robot drives a straight
    // line from where it is to the plan B's first point, then follows it. So each plan B starts at a detour
    // point beside the blocked lane, in open floor: away from the walls and the park zone (where partner
    // bots sit), never past x = 58 (red) so the robot body stays on our side of the 70.75 line, and at
    // least ~2.5 in off the HIVE. Checked with the robot footprint from fullBioBotLimelightTest2.step
    // (14.7 in wide with the intake pivots, 12.9 in front / 9.2 in rear of centre). The poses go through
    // poses(a), so blue mirrors them the same way as plan A.

    /** Preload blocked straight ahead: shoot from beside it, toward the middle. The turret still tracks the
     *  HIVE (fixed angle starts after the intake) and the solver sets RPM from the pose: 32.5 in from the aim
     *  point, the same as preloadEnd. */
    private static Path preloadB(Poses p) {
        return SmartPaths.smart(line(p.preloadBStart, p.preloadBEnd).constant(p.preloadBEnd),
                SmartOptions.defaults().arriveWithin(PRELOAD_ARRIVE_IN).name("preload-B"));
    }

    /** Diagonal to the Pollen blocked: come down to prepLoadingEnd from straight above instead. */
    private static Path prepLoadingB(Poses p) {
        return SmartPaths.smart(line(p.prepLoadingBStart, p.prepLoadingEnd).constant(p.prepLoadingEnd),
                SmartOptions.defaults().name("prepLoading-B"));
    }

    /** Sweep along the wall blocked: drop into the corner Pollen diagonally from open floor, same end pose. */
    private static Path intakeLoadingB(Poses p) {
        return SmartPaths.smart(curve(p.intakeBStart, p.intakeBControl, p.pollenEndingPose)
                        .linear(p.intakeBStart, p.path1Segment2Heading),
                SmartOptions.defaults().arriveWithin(INTAKE_ARRIVE_IN).name("intakeLoading-B"));
    }

    /** Wall-side lane blocked (partner at the red FLOWER or on the wall): the inner lane by the HIVE, 24 in
     *  off the red FLOWER and 19 in off every wall, ending at approachFlowerEndpoint. */
    private static Path goNearFlowerB(Poses p) {
        return SmartPaths.smart(laneB(p),
                SmartOptions.defaults().arriveWithin(FLOWER_RUN_ARRIVE_IN).name("goNearFlower-B"));
    }

    private static Path laneB(Poses p) {
        return curve(p.laneBStart, p.laneBControl, p.approachFlowerEndpoint).tangent();
    }

    /** The two flower shots use a fixed turret angle, so these plan Bs end on the exact shot point
     *  (flowerShot) and heading (flowerEndPoint's), coming in from the HIVE side instead of from the park-zone side. */
    private static Path approachFlowerB(Poses p) {
        return SmartPaths.smart(line(p.approachBStart, p.flowerShot).constant(p.flowerEndPoint),
                SmartOptions.defaults().name("approachFlower-B"));
    }

    private static Path finishFlowerB(Poses p) {
        return SmartPaths.smart(line(p.finishBStart, p.flowerEndPoint).constant(p.flowerEndPoint),
                SmartOptions.defaults().name("finishFlower-B"));
    }

    private static Path moveBackB(Poses p) {
        return SmartPaths.smart(line(p.moveBackBStart, p.flowerShot).constant(p.flowerEndPoint),
                SmartOptions.defaults().name("moveBackForShooting-B"));
    }

    /** Top of the park zone taken: park in its lower half, coming in from open floor. */
    private static Path parkB(Poses p) {
        return SmartPaths.smart(line(p.parkBStart, p.parkBEnd).constant(p.parkBEnd),
                SmartOptions.defaults().name("park-B"));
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
        final Pose approachFlowerEndpoint;
        final Pose flowerApproachCP;
        final Pose flowerShot;
        final Pose flowerFinishCP;
        final Pose flowerEndPoint;
        final Pose parkCP;
        final Pose point4;

        // Plan B and agreed-route waypoints (red; see the plan B section above).
        final Pose preloadBStart;
        final Pose preloadBEnd;
        final Pose prepLoadingBStart;
        final Pose intakeBStart;
        final Pose intakeBControl;
        final Pose laneBStart;
        final Pose laneBControl;
        final Pose laneBEntryControl;
        final Pose skipCornerControl;
        final Pose approachBStart;
        final Pose finishBStart;
        final Pose moveBackBStart;
        final Pose parkBStart;
        final Pose parkBEnd;

        Poses(Alliance a) {
            PoseFactory f = poses(a);

            start = f.of(51.056, 6.558, 90);
            preloadEnd = f.of(55, 26, 90);
            prepLoadingEnd = f.of(37.668, 7.794, 180);

            path1Control1 = f.of(25.475, 11.001, 0);
            path1Segment1Heading = f.of(9.863, 8.4, 180);
            path1Segment2Heading = f.of(9.863, 8.4, 192);
            pollenEndingPose = f.of(9, 7.8, -157);

            cpFlower = f.of(26.669, 63.558, 0);
            flowerTrigger = f.of(32.633, 94.595, 78);
            point2Segment1Start = f.of(34.544, 104.06, 180);
            point2Segment1End = f.of(34.544, 104.06, 90);
            approachFlowerEndpoint = f.of(31.544, 104, 78.96);

            flowerApproachCP = f.of(41.224, 104.089, 0);
            flowerShot = f.of(43.526, 114.591, 90);
            flowerFinishCP = f.of(44.661, 119.771, 0);
            flowerEndPoint = f.of(44, 127.5, 90);

            parkCP = f.of(48.119, 104.606, 90);
            point4 = f.of(7.917, 122.961, 90);

            preloadBStart = f.of(59, 12, 90);
            preloadBEnd = f.of(58, 25, 90);
            prepLoadingBStart = f.of(40, 26, 180);
            intakeBStart = f.of(28, 24, 222);
            intakeBControl = f.of(16, 13, 0);
            laneBStart = f.of(38, 54, 90);
            laneBControl = f.of(39, 80, 0);
            laneBEntryControl = f.of(30, 14, 0);
            skipCornerControl = f.of(36, 30, 0);
            approachBStart = f.of(48, 106, 90);
            finishBStart = f.of(54, 120, 90);
            moveBackBStart = f.of(54, 124, 90);
            parkBStart = f.of(30, 106, 90);
            parkBEnd = f.of(8.5, 104, 90);
        }
    }
}
